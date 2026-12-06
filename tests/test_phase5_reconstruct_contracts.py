#!/usr/bin/env python3
"""Contract tests for `scripts/phase5_reconstruct.py`.

The reconstruction tool exists so that the transformed geometry, the changes of wheel authority, the
loss and recovery of visual evidence, and the disarm decision can be read back from telemetry rather
than argued about. That makes its *refusals* the load-bearing behaviour: a tool that reconstructs a
flight from a truncated log, or that orders samples a splice put out of order, produces a story that
is wrong in exactly the way a reader cannot detect.

So most of what is pinned here is a refusal, and each one is pinned against the shape of telemetry
that would otherwise have gone through: a missing topic, an unknown protocol version, a timestamp
that went backwards, a cycle sequence that repeated, an armed session that changed underneath the
rollout, a disarm attributed to a Phase 5 stop that nothing authorized, and an operator capture that
disagrees with the log about the same flight.

The tool is exercised through `reconstruct()` directly, which takes topic -> records, so none of
these need a ULog. The ULog loader is covered separately for the one thing that can be checked
without a log: that unreadable input raises rather than returning an empty reconstruction.
"""

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.phase5_reconstruct import (  # noqa: E402
    REFUSAL_DISARM_UNACCOUNTED,
    REFUSAL_MISSING_TOPIC,
    REFUSAL_NON_MONOTONE_TIMESTAMP,
    REFUSAL_OPERATOR_DISAGREEMENT,
    REFUSAL_SEQUENCE_REGRESSION,
    REFUSAL_SESSION_CHANGE,
    REFUSAL_UNKNOWN_PROTOCOL,
    LogUnreadable,
    load_ulog,
    reconstruct,
)


def rollout_rows(count, overrides=None):
    overrides = overrides or {}
    rows = []
    for index in range(count):
        row = {
            "timestamp": 1000 + index * 1000,
            "cycle_sequence": index + 1,
            "protocol_version": 1,
            "armed_session_id": 7,
            "px4_boot_nonce": 9,
            "owner": 0,
            "reason": 6,
            "reason_token": "not_landed",
            "authoritative": False,
            "frame_purpose": 0,
            "wheel_neutral": False,
            "neutral_reset_issued": False,
            "reset_pending": False,
            "reset_cycles": 0,
            "vision_quality": 0,
            "vision_sample_us": 0,
            "vision_sample_age_us": 0,
            "evidence_fresh": False,
            "evidence_valid": False,
            "evidence_session_matches": False,
            "landed": True,
            "landed_transitions": 1,
            "landed_transition_us": 1000,
            "speed_valid": True,
            "ground_speed_m_s": 0.0,
            "speed_age_us": 1000,
            "stop_dwell_elapsed_us": 0,
            "stop_dwell_bound_us": 2_000_000,
            "disarm_ready": False,
            "defer_disarm": False,
            "stop_evidence_alarm": False,
            "cleanup_suspended": False,
            "cleanup_fault": False,
        }
        row.update(overrides.get(index, {}))
        rows.append(row)
    return rows


def decision_rows(count, overrides=None):
    overrides = overrides or {}
    rows = []
    for index in range(count):
        row = {
            "timestamp": 1000 + index * 1000,
            "protocol_version": 1,
            "state": 0,
            "state_token": "not_accepted",
            "clear_reason": 0,
            "clear_reason_token": "none",
            "accepted": False,
            "suppress_landing_disarm": False,
            "disarm_authorized": False,
            "alarm": False,
            "transaction_refused": False,
            "transaction_id": 0,
            "armed_generation": 0,
            "armed_session_id": 7,
            "px4_boot_nonce": 9,
            "disarm_executed": False,
            "disarm_timestamp": 0,
            "disarm_reason": 0,
            "disarm_reason_token": "",
            "disarm_transition": 0,
        }
        row.update(overrides.get(index, {}))
        rows.append(row)
    return rows


def target_row(**overrides):
    row = {
        "timestamp": 1000,
        "protocol_version": 2,
        # Synthetic geometry belongs to the same fixture flight as rollout and Commander.
        "armed_session_id": 7,
        "px4_boot_nonce": 9,
        "valid": True,
        "reason": 0,
        "reason_token": "",
        "mission_id": 42,
        "loiter_index": 1,
        "land_index": 2,
        "uploaded_loiter_latitude_deg": 47.0,
        "uploaded_loiter_longitude_deg": 8.0,
        "uploaded_land_latitude_deg": 47.01,
        "uploaded_land_longitude_deg": 8.01,
        "effective_loiter_latitude_deg": 47.0001,
        "effective_loiter_longitude_deg": 8.0001,
        "effective_tangent_latitude_deg": 47.005,
        "effective_tangent_longitude_deg": 8.005,
        "effective_land_latitude_deg": 47.02,
        "effective_land_longitude_deg": 8.02,
        "loiter_moved": True,
        "land_moved": True,
        "approach_bearing_deg": 90.0,
        "runway_heading_error_deg": 1.5,
        "rollout_available_m": 120.0,
    }
    row.update(overrides)
    return row


def nominal(rollout=None, decisions=None, **extra):
    datasets = {
        "phase5_rollout_status": rollout if rollout is not None else rollout_rows(4),
        "phase5_disarm_decision": decisions if decisions is not None else decision_rows(4),
        # A complete reconstruction now requires a geometry witness as well as the rollout
        # and disarm witnesses. Explicit empty/missing geometry is tested by identity regression.
        "phase5_landing_target": [target_row()],
    }
    datasets.update(extra)
    return datasets


def codes(result):
    return sorted(refusal.code for refusal in result.refusals)


class Phase5ReconstructNominalTest(unittest.TestCase):
    def test_a_complete_log_reconstructs_and_reports_every_section(self):
        result = reconstruct(nominal())
        self.assertTrue(result.reconstructed, codes(result))
        self.assertEqual([], result.refusals)
        self.assertEqual(4, result.identity["cycles"])
        self.assertEqual(7, result.identity["armed_session_id"])
        for section in ("geometry", "stop", "disarm"):
            with self.subTest(section=section):
                self.assertTrue(getattr(result, section))

    def test_ownership_is_reported_as_changes_and_not_as_a_level(self):
        """A level cannot say who owned the wheel; only the change can."""
        rows = rollout_rows(5, {
            2: {"owner": 1, "authoritative": True, "reason": 7, "reason_token": "vision_active"},
            3: {"owner": 1, "authoritative": True, "reason": 7, "reason_token": "vision_active"},
            4: {"owner": 2, "authoritative": False, "reason": 12,
                "reason_token": "cleanup_owed", "neutral_reset_issued": True,
                "reset_pending": True},
        })
        result = reconstruct(nominal(rollout=rows))
        self.assertTrue(result.reconstructed, codes(result))
        owner_changes = [row for row in result.ownership if row["field"] == "owner"]
        self.assertEqual(2, len(owner_changes))
        self.assertEqual(("native", "vision"), (owner_changes[0]["before"], owner_changes[0]["after"]))
        self.assertEqual(("vision", "neutral_reset"),
                         (owner_changes[1]["before"], owner_changes[1]["after"]))
        self.assertEqual("cleanup_owed", owner_changes[1]["reason_token"])
        self.assertTrue(owner_changes[1]["neutral_reset_issued"])
        self.assertIsNotNone(owner_changes[0]["cycle_sequence"])

    def test_evidence_changes_carry_the_age_the_quality_was_judged_at(self):
        rows = rollout_rows(3, {
            1: {"vision_quality": 1, "vision_sample_us": 1500, "vision_sample_age_us": 500,
                "evidence_valid": True, "evidence_fresh": True,
                "evidence_session_matches": True},
            2: {"vision_quality": 2, "vision_sample_us": 1500, "vision_sample_age_us": 1500,
                "evidence_valid": False, "evidence_fresh": False,
                "evidence_session_matches": False, "reason": 9,
                "reason_token": "evidence_expired"},
        })
        result = reconstruct(nominal(rollout=rows))
        self.assertTrue(result.reconstructed, codes(result))
        transitions = [(row["before"], row["after"]) for row in result.evidence]
        self.assertEqual([("none", "live"), ("live", "expired")], transitions)
        self.assertEqual(1500, result.evidence[1]["vision_sample_us"])
        self.assertEqual(1500, result.evidence[1]["vision_sample_age_us"])
        self.assertEqual("evidence_expired", result.evidence[1]["reason_token"])

    def test_the_disarm_separates_the_request_the_approval_and_the_act(self):
        """`disarm_ready` is a request, `disarm_authorized` is Commander's answer, execution is a fact."""
        rows = rollout_rows(5, {3: {"landed": True, "speed_valid": True, "disarm_ready": True}})
        decisions = decision_rows(5, {
            3: {"state": 5, "state_token": "stop_ready", "accepted": True,
                "suppress_landing_disarm": True, "disarm_authorized": True, "transaction_id": 77},
            4: {"state": 6, "state_token": "cleared", "clear_reason": 1,
                "clear_reason_token": "disarm", "accepted": False, "disarm_authorized": False,
                "transaction_id": 77, "disarm_executed": True, "disarm_timestamp": 5000,
                "disarm_reason": 6, "disarm_reason_token": "landing", "disarm_transition": 1},
        })
        result = reconstruct(nominal(rollout=rows, decisions=decisions))
        self.assertTrue(result.reconstructed, codes(result))
        self.assertTrue(result.disarm["requested_by_rollout"])
        self.assertTrue(result.disarm["executed_ever"])
        self.assertTrue(result.disarm["executed"][0]["is_phase5_stop"])
        self.assertEqual("landing", result.disarm["executed"][0]["reason_token"])
        self.assertEqual("disarm", result.disarm["final"]["clear_reason_token"])
        self.assertEqual(5000, result.disarm["executed"][0]["timestamp"])
        self.assertEqual(1, len(result.disarm["authorized_edges"]))

    def test_the_uploaded_and_effective_geometry_stay_apart_and_the_tangent_has_no_uploaded_side(self):
        """T is derived; there is no uploaded T to put beside it, and the effective one is never
        reported as the uploaded one."""
        result = reconstruct(nominal(phase5_landing_target=[target_row()]))
        self.assertTrue(result.reconstructed, codes(result))
        revision = result.geometry["revisions"][0]
        self.assertEqual([47.0, 8.0], revision["uploaded"]["loiter"])
        self.assertEqual([47.01, 8.01], revision["uploaded"]["land"])
        self.assertIsNone(revision["uploaded"]["tangent"])
        self.assertEqual([47.005, 8.005], revision["effective"]["tangent"])
        self.assertEqual([47.02, 8.02], revision["effective"]["land"])
        self.assertTrue(revision["loiter_moved"])
        self.assertTrue(revision["land_moved"])


class Phase5ReconstructRefusalTest(unittest.TestCase):
    def test_a_log_missing_a_required_topic_is_refused_rather_than_partly_read(self):
        datasets = nominal()
        del datasets["phase5_disarm_decision"]
        result = reconstruct(datasets)
        self.assertFalse(result.reconstructed)
        self.assertIn(REFUSAL_MISSING_TOPIC, codes(result))

    def test_an_unknown_protocol_version_is_refused(self):
        rows = rollout_rows(4, {0: {"protocol_version": 2}})
        result = reconstruct(nominal(rollout=rows))
        self.assertFalse(result.reconstructed)
        self.assertIn(REFUSAL_UNKNOWN_PROTOCOL, codes(result))

    def test_a_timestamp_that_goes_backwards_is_refused_rather_than_sorted(self):
        rows = rollout_rows(4, {2: {"timestamp": 0}})
        result = reconstruct(nominal(rollout=rows))
        self.assertFalse(result.reconstructed)
        self.assertIn(REFUSAL_NON_MONOTONE_TIMESTAMP, codes(result))

    def test_a_cycle_sequence_that_repeats_is_refused(self):
        rows = rollout_rows(4, {2: {"cycle_sequence": 2}})
        result = reconstruct(nominal(rollout=rows))
        self.assertFalse(result.reconstructed)
        self.assertIn(REFUSAL_SEQUENCE_REGRESSION, codes(result))

    def test_two_armed_sessions_in_one_log_are_refused(self):
        rows = rollout_rows(4, {2: {"armed_session_id": 8}})
        result = reconstruct(nominal(rollout=rows))
        self.assertFalse(result.reconstructed)
        self.assertIn(REFUSAL_SESSION_CHANGE, codes(result))

    def test_a_phase_five_disarm_nothing_authorized_is_refused(self):
        """`disarm_transition` exists to keep a Phase 5 stop apart from an ordinary landing disarm."""
        decisions = decision_rows(4, {
            2: {"disarm_executed": True, "disarm_timestamp": 3000, "disarm_reason": 6,
                "disarm_reason_token": "landing", "disarm_transition": 1},
        })
        result = reconstruct(nominal(decisions=decisions))
        self.assertFalse(result.reconstructed)
        self.assertIn(REFUSAL_DISARM_UNACCOUNTED, codes(result))

    def test_an_ordinary_landing_disarm_needs_no_phase_five_authorization(self):
        """The refusal above must not fire on the native path, or it would refuse every non-Phase-5
        landing -- which is the case `disarm_transition == TRANSITION_NATIVE` exists to name."""
        decisions = decision_rows(4, {
            2: {"disarm_executed": True, "disarm_timestamp": 3000, "disarm_reason": 6,
                "disarm_reason_token": "landing", "disarm_transition": 2},
        })
        result = reconstruct(nominal(decisions=decisions))
        self.assertTrue(result.reconstructed, codes(result))
        self.assertTrue(result.disarm["executed_ever"])
        self.assertFalse(result.disarm["executed"][0]["is_phase5_stop"])

    def test_an_operator_capture_that_disagrees_with_the_log_is_refused(self):
        operator = {"PHASE5_OPERATOR_ROLLOUT": {"owner": 1}}
        result = reconstruct(nominal(), operator)
        self.assertFalse(result.reconstructed)
        self.assertIn(REFUSAL_OPERATOR_DISAGREEMENT, codes(result))

    def test_an_operator_capture_that_agrees_is_not_a_refusal(self):
        operator = {"PHASE5_OPERATOR_ROLLOUT": {"owner": 0, "reason": 6, "authoritative": 0,
                                                "landed": 1, "speed_valid": 1,
                                                "disarm_ready": 0, "defer_disarm": 0,
                                                "reset_pending": 0, "neutral_reset_issued": 0}}
        result = reconstruct(nominal(), operator)
        self.assertTrue(result.reconstructed, codes(result))

    def test_a_refusal_withdraws_the_derived_sections(self):
        """Half a reconstruction is more dangerous than none: the reader cannot tell which half
        survived the check that failed."""
        decisions = decision_rows(4, {
            2: {"disarm_executed": True, "disarm_timestamp": 3000, "disarm_transition": 1},
        })
        result = reconstruct(nominal(phase5_landing_target=[target_row()], decisions=decisions))
        self.assertFalse(result.reconstructed)
        self.assertEqual({}, result.geometry)
        self.assertEqual([], result.ownership)
        self.assertEqual([], result.evidence)
        self.assertEqual({}, result.stop)
        self.assertEqual({}, result.disarm)

    def test_an_absent_optional_topic_is_reported_and_not_refused(self):
        result = reconstruct(nominal())
        self.assertTrue(result.reconstructed, codes(result))
        self.assertEqual(["phase5_landing_fault", "phase5_landing_evidence_status"],
                         result.absent_optional)


class Phase5ReconstructLoadingTest(unittest.TestCase):
    def test_a_missing_log_raises_rather_than_returning_an_empty_reconstruction(self):
        with self.assertRaises(LogUnreadable):
            load_ulog(ROOT / "does" / "not" / "exist.ulg")

    def test_a_file_that_is_not_a_log_raises(self):
        import tempfile

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "not-a-log.ulg"
            path.write_bytes(b"this is not a ULog\x00\x01\x02")
            with self.assertRaises(LogUnreadable):
                load_ulog(path)

    def test_the_cli_reports_an_unreadable_log_as_a_refusal_and_exits_nonzero(self):
        import contextlib
        import io

        from scripts.phase5_reconstruct import main

        stdout = io.StringIO()
        with contextlib.redirect_stdout(stdout):
            status = main([str(ROOT / "does" / "not" / "exist.ulg")])
        self.assertEqual(1, status)
        self.assertIn('"reconstructed": false', stdout.getvalue())
        self.assertIn("no_log", stdout.getvalue())


if __name__ == "__main__":
    unittest.main()

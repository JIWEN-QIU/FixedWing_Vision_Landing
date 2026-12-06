#!/usr/bin/env python3
"""Exhaustive pure tests of the Phase 5 handoff gate decision module.

No ROS runtime, no roscore, no simulator: the module under test is deliberately
pure, and these tests exercise every named reason and every way the gate must
fail closed.
"""

import json
from pathlib import Path
import sys
import unittest


SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPTS))

from phase5_heading_gate import (  # noqa: E402
    GateConfig,
    GateReason,
    Phase5HeadingGate,
    reason_text,
    reason_token,
)


MAX_AGE = 0.5
NONCE = 4242


def status_json(nonce=NONCE, eligible=True, **extra):
    payload = {"px4_boot_nonce": nonce, "px4_handoff_eligible": eligible}
    payload.update(extra)
    return json.dumps(payload, sort_keys=True)


def px4_status_json(nonce=NONCE, age=0.0, **extra):
    """A Phase 5 bridge status, as ``status_observation()`` publishes it.

    ``age`` is the value the bridge's own status timer publishes: the age the
    Phase 5 transport measured when it parsed a real PX4 frame.  Nothing on the
    Phase 3 side can move it.
    """

    payload = {"px4_boot_nonce": nonce, "px4_status_age_sec": age}
    payload.update(extra)
    return json.dumps(payload, sort_keys=True)


def fresh_gate(max_age=MAX_AGE, px4_max_age=MAX_AGE):
    return Phase5HeadingGate(GateConfig(handoff_status_max_age_sec=max_age,
                                        px4_status_max_age_sec=px4_max_age))


def open_gate(max_age=MAX_AGE, received_at=100.0, nonce=NONCE, px4_max_age=MAX_AGE):
    """A gate opened by both channels, observed at the same instant."""

    gate = fresh_gate(max_age, px4_max_age)
    gate.observe_status(status_json(nonce=nonce, eligible=True), received_at)
    gate.observe_px4_status(px4_status_json(nonce=nonce), received_at)
    decision = gate.evaluate(received_at + 0.01)
    assert decision.open, decision.reason
    return gate, received_at


class GateClosedBeforeHandoffTest(unittest.TestCase):
    def test_closed_before_any_observation(self):
        gate = fresh_gate()
        decision = gate.evaluate(0.0)
        self.assertFalse(decision.open)
        self.assertEqual(GateReason.STATUS_MISSING, decision.reason)
        self.assertIsNone(decision.status_age_sec)
        self.assertFalse(decision.handoff_observed)
        self.assertIsNone(gate.handoff_observed_at)
        self.assertFalse(gate.open)
        self.assertEqual(GateReason.STATUS_MISSING, gate.reason)

    def test_never_opens_on_adversarial_input(self):
        payloads = [
            "",
            "   ",
            "{",
            "{not json",
            "not json at all",
            "null",
            "true",
            "3",
            "3.5",
            '"string"',
            "[1, 2]",
            "[]",
            "{}",
            status_json(eligible=False),
            status_json(eligible=None),
            status_json(eligible=1),
            status_json(eligible="true"),
            status_json(eligible=0),
            json.dumps({"px4_handoff_eligible": True}),
            json.dumps({"px4_boot_nonce": None, "px4_handoff_eligible": True}),
            json.dumps({"px4_boot_nonce": 0, "px4_handoff_eligible": True}),
            json.dumps({"px4_boot_nonce": -1, "px4_handoff_eligible": True}),
            json.dumps({"px4_boot_nonce": True, "px4_handoff_eligible": True}),
            json.dumps({"px4_boot_nonce": "7", "px4_handoff_eligible": True}),
            json.dumps({"px4_boot_nonce": 1.5, "px4_handoff_eligible": True}),
            json.dumps({"px4_boot_nonce": 2 ** 64, "px4_handoff_eligible": True}),
            json.dumps({"px4_boot_nonce": -7, "px4_handoff_eligible": True}),
            # Only the two documented keys are consulted: eligibility is False
            # whenever PX4 status is absent, so a self-contradictory payload
            # cannot arise from the real bridge, and freshness is enforced on
            # the local receipt time regardless of what the payload claims.
        ]
        for payload in payloads:
            with self.subTest(payload=payload):
                gate = fresh_gate()
                gate.observe_status(payload, 10.0)
                self.assertFalse(gate.evaluate(10.01).open)

    def test_non_string_payload_is_unparseable_not_missing(self):
        gate = fresh_gate()
        gate.observe_status(None, 10.0)
        decision = gate.evaluate(10.01)
        self.assertFalse(decision.open)
        self.assertEqual(GateReason.STATUS_UNPARSEABLE, decision.reason)
        self.assertIsNotNone(decision.status_age_sec)

        gate.observe_status(5, 10.0)
        self.assertEqual(GateReason.STATUS_UNPARSEABLE, gate.evaluate(10.01).reason)


class GateOpensOnFreshHandoffTest(unittest.TestCase):
    def test_opens_on_fresh_eligible_status(self):
        gate = fresh_gate()
        gate.observe_status(status_json(), 10.0)
        gate.observe_px4_status(px4_status_json(), 10.0)
        decision = gate.evaluate(10.1)
        self.assertTrue(decision.open)
        self.assertEqual(GateReason.OPEN, decision.reason)
        self.assertTrue(decision.handoff_observed)
        self.assertEqual(NONCE, decision.latched_boot_nonce)
        self.assertAlmostEqual(0.1, decision.status_age_sec, places=9)
        self.assertAlmostEqual(0.1, decision.px4_status_age_sec, places=9)

    def test_opens_with_extra_status_fields_present(self):
        gate = fresh_gate()
        gate.observe_status(
            status_json(px4_status_present=True, px4_state=3, bridge_reason="ok",
                        sender_session_id=7, px4_acknowledgment=1),
            10.0,
        )
        gate.observe_px4_status(
            px4_status_json(px4_status_present=True, px4_armed_session_id=5,
                            px4_landing_eligible=False, px4_state=2,
                            bridge_reason="ok", request_tx_enabled=True),
            10.0,
        )
        self.assertTrue(gate.evaluate(10.1).open)

    def test_boundary_age_is_still_fresh(self):
        gate = fresh_gate()
        gate.observe_status(status_json(), 10.0)
        gate.observe_px4_status(px4_status_json(), 10.0)
        self.assertTrue(gate.evaluate(10.0 + MAX_AGE).open)

    def test_handoff_observation_time_is_first_confirmation(self):
        gate, received_at = open_gate()
        first = gate.handoff_observed_at
        self.assertAlmostEqual(received_at + 0.01, first, places=9)
        self.assertTrue(gate.evaluate(received_at + 0.2).open)
        self.assertEqual(first, gate.handoff_observed_at)
        self.assertAlmostEqual(0.2, gate.status_age_sec(received_at + 0.2), places=9)


class GateClosedOnEligibilityTest(unittest.TestCase):
    def test_closed_when_not_eligible(self):
        for value in (False, None, 0, 1, "true", "True", "yes", [], {}):
            with self.subTest(eligible=value):
                gate = fresh_gate()
                gate.observe_status(status_json(eligible=value), 10.0)
                decision = gate.evaluate(10.05)
                self.assertFalse(decision.open)
                self.assertEqual(GateReason.HANDOFF_NOT_ELIGIBLE, decision.reason)
                self.assertFalse(decision.handoff_observed)

    def test_closed_when_eligible_key_missing(self):
        gate = fresh_gate()
        gate.observe_status(json.dumps({"px4_boot_nonce": NONCE}), 10.0)
        decision = gate.evaluate(10.05)
        self.assertFalse(decision.open)
        self.assertEqual(GateReason.HANDOFF_NOT_ELIGIBLE, decision.reason)

    def test_open_gate_closes_when_eligibility_clears(self):
        gate, received_at = open_gate()
        gate.observe_status(status_json(eligible=False), received_at + 0.05)
        decision = gate.evaluate(received_at + 0.06)
        self.assertFalse(decision.open)
        self.assertEqual(GateReason.HANDOFF_NOT_ELIGIBLE, decision.reason)


class GateClosedOnParseFailureTest(unittest.TestCase):
    def test_malformed_json(self):
        gate = fresh_gate()
        gate.observe_status("{not json", 10.0)
        decision = gate.evaluate(10.01)
        self.assertFalse(decision.open)
        self.assertEqual(GateReason.STATUS_UNPARSEABLE, decision.reason)

    def test_non_dict_json(self):
        for payload in ("null", "3", "true", '"text"', "[1, 2]"):
            with self.subTest(payload=payload):
                gate = fresh_gate()
                gate.observe_status(payload, 10.0)
                decision = gate.evaluate(10.01)
                self.assertFalse(decision.open)
                self.assertEqual(GateReason.STATUS_NOT_OBJECT, decision.reason)

    def test_missing_boot_nonce_key(self):
        gate = fresh_gate()
        gate.observe_status(json.dumps({"px4_handoff_eligible": True}), 10.0)
        decision = gate.evaluate(10.01)
        self.assertFalse(decision.open)
        self.assertEqual(GateReason.BOOT_NONCE_MISSING, decision.reason)

    def test_invalid_boot_nonce_value(self):
        gate = fresh_gate()
        gate.observe_status(json.dumps({"px4_boot_nonce": "seven",
                                        "px4_handoff_eligible": True}), 10.0)
        decision = gate.evaluate(10.01)
        self.assertFalse(decision.open)
        self.assertEqual(GateReason.BOOT_NONCE_INVALID, decision.reason)

    def test_garbage_replaces_previous_good_observation(self):
        gate, received_at = open_gate()
        gate.observe_status("{not json", received_at + 0.05)
        decision = gate.evaluate(received_at + 0.06)
        self.assertFalse(decision.open)
        self.assertEqual(GateReason.STATUS_UNPARSEABLE, decision.reason)


class GateClosedOnStalenessTest(unittest.TestCase):
    def test_closed_beyond_the_bound(self):
        gate = fresh_gate()
        gate.observe_status(status_json(), 10.0)
        decision = gate.evaluate(10.0 + MAX_AGE + 0.001)
        self.assertFalse(decision.open)
        self.assertEqual(GateReason.STATUS_STALE, decision.reason)
        self.assertGreater(decision.status_age_sec, MAX_AGE)

    def test_open_gate_closes_when_status_goes_stale(self):
        gate, received_at = open_gate()
        self.assertTrue(gate.open)
        decision = gate.evaluate(received_at + 5.0)
        self.assertFalse(decision.open)
        self.assertEqual(GateReason.STATUS_STALE, decision.reason)
        self.assertTrue(decision.handoff_observed)

    def test_fresh_observation_reopens_after_staleness(self):
        gate, received_at = open_gate()
        self.assertFalse(gate.evaluate(received_at + 5.0).open)
        gate.observe_status(status_json(), received_at + 6.0)
        gate.observe_px4_status(px4_status_json(), received_at + 6.0)
        self.assertTrue(gate.evaluate(received_at + 6.05).open)

    def test_non_finite_evaluation_time_is_not_fresh(self):
        gate = fresh_gate()
        gate.observe_status(status_json(), 10.0)
        for now in (float("nan"), float("inf"), float("-inf")):
            with self.subTest(now=now):
                decision = gate.evaluate(now)
                self.assertFalse(decision.open)
                self.assertEqual(GateReason.STATUS_STALE, decision.reason)

    def test_observation_with_non_finite_receipt_time_is_not_fresh(self):
        gate = fresh_gate()
        gate.observe_status(status_json(), float("nan"))
        decision = gate.evaluate(10.0)
        self.assertFalse(decision.open)
        self.assertEqual(GateReason.STATUS_STALE, decision.reason)


class GateBootNonceTest(unittest.TestCase):
    def test_boot_nonce_change_closes_and_requires_new_observation(self):
        gate, received_at = open_gate()
        new_nonce = NONCE + 1
        gate.observe_status(status_json(nonce=new_nonce, eligible=True), received_at + 0.05)

        decision = gate.evaluate(received_at + 0.06)
        self.assertFalse(decision.open)
        self.assertEqual(GateReason.BOOT_NONCE_CHANGED, decision.reason)
        self.assertFalse(decision.handoff_observed)
        self.assertIsNone(gate.handoff_observed_at)
        self.assertEqual(new_nonce, decision.latched_boot_nonce)

        # The observation that revealed the change is not itself a new boot's
        # observation: the gate stays closed until one arrives.
        self.assertFalse(gate.evaluate(received_at + 0.07).open)
        self.assertEqual(GateReason.BOOT_NONCE_CHANGED, gate.evaluate(received_at + 0.08).reason)

        # The new boot has to show up on both channels: the Phase 3 handoff and
        # the live PX4 status.  A Phase 3 observation alone leaves the gate
        # closed, because it is the Phase 3 topic that can be replayed.
        gate.observe_status(status_json(nonce=new_nonce, eligible=True), received_at + 0.09)
        self.assertEqual(GateReason.PX4_BOOT_NONCE_MISMATCH,
                         gate.evaluate(received_at + 0.10).reason)

        gate.observe_px4_status(px4_status_json(nonce=new_nonce), received_at + 0.09)
        reopened = gate.evaluate(received_at + 0.11)
        self.assertTrue(reopened.open)
        self.assertEqual(new_nonce, reopened.latched_boot_nonce)

    def test_boot_nonce_change_to_ineligible_does_not_open(self):
        gate, received_at = open_gate()
        gate.observe_status(status_json(nonce=NONCE + 9, eligible=False), received_at + 0.05)
        self.assertFalse(gate.evaluate(received_at + 0.06).open)
        gate.observe_status(status_json(nonce=NONCE + 9, eligible=False), received_at + 0.07)
        decision = gate.evaluate(received_at + 0.08)
        self.assertFalse(decision.open)
        self.assertEqual(GateReason.HANDOFF_NOT_ELIGIBLE, decision.reason)

    def test_stale_observation_still_reports_nonce_change(self):
        gate, received_at = open_gate()
        gate.observe_status(status_json(nonce=NONCE + 2, eligible=True), received_at + 5.0)
        decision = gate.evaluate(received_at + 5.1)
        self.assertFalse(decision.open)
        self.assertEqual(GateReason.BOOT_NONCE_CHANGED, decision.reason)


class GateResetTest(unittest.TestCase):
    def test_reset_closes_immediately(self):
        gate, _received_at = open_gate()
        self.assertTrue(gate.open)
        gate.reset()
        self.assertFalse(gate.open)
        self.assertEqual(GateReason.RESET, gate.reason)
        self.assertFalse(gate.handoff_observed)
        self.assertIsNone(gate.handoff_observed_at)

    def test_reset_discards_the_observation_entirely(self):
        gate, _received_at = open_gate()
        gate.reset()
        self.assertEqual(GateReason.STATUS_MISSING, gate.evaluate(100.02).reason)

    def test_stale_eligible_after_reset_does_not_reopen(self):
        gate, _received_at = open_gate()
        gate.reset()
        gate.observe_status(status_json(eligible=True), 200.0)
        decision = gate.evaluate(200.0 + MAX_AGE + 0.001)
        self.assertFalse(decision.open)
        self.assertEqual(GateReason.STATUS_STALE, decision.reason)
        self.assertFalse(decision.handoff_observed)

    def test_reset_then_fresh_eligible_observation_reopens(self):
        gate, _received_at = open_gate()
        gate.reset()
        gate.observe_status(status_json(eligible=True), 300.0)
        gate.observe_px4_status(px4_status_json(), 300.0)
        decision = gate.evaluate(300.01)
        self.assertTrue(decision.open)
        self.assertAlmostEqual(300.01, gate.handoff_observed_at, places=9)

    def test_reset_drops_the_phase5_corroboration_too(self):
        gate, _received_at = open_gate()
        gate.reset()
        gate.observe_status(status_json(eligible=True), 300.0)
        # The Phase 3 half alone is not enough after a reset: the operator's
        # escape hatch has to make the Phase 5 side prove itself again.
        self.assertEqual(GateReason.PX4_STATUS_MISSING, gate.evaluate(300.01).reason)


class GateConfigurationTest(unittest.TestCase):
    def test_invalid_configuration_fails_closed(self):
        for max_age in (float("nan"), float("inf"), float("-inf"), -0.1, True, "0.5", None):
            with self.subTest(max_age=max_age):
                gate = Phase5HeadingGate(GateConfig(handoff_status_max_age_sec=max_age))
                gate.observe_status(status_json(), 10.0)
                decision = gate.evaluate(10.0)
                self.assertFalse(decision.open)
                self.assertEqual(GateReason.CONFIGURATION_INVALID, decision.reason)

    def test_invalid_px4_bound_fails_closed(self):
        for px4_max_age in (float("nan"), float("inf"), float("-inf"), -0.1, True, "0.5", None):
            with self.subTest(px4_max_age=px4_max_age):
                gate = Phase5HeadingGate(GateConfig(handoff_status_max_age_sec=0.5,
                                                    px4_status_max_age_sec=px4_max_age))
                gate.observe_status(status_json(), 10.0)
                gate.observe_px4_status(px4_status_json(), 10.0)
                decision = gate.evaluate(10.0)
                self.assertFalse(decision.open)
                self.assertEqual(GateReason.CONFIGURATION_INVALID, decision.reason)

    def test_default_config_is_the_documented_bound(self):
        self.assertEqual(0.5, GateConfig().handoff_status_max_age_sec)
        self.assertEqual(0.5, GateConfig().px4_status_max_age_sec)


class GateReasonVocabularyTest(unittest.TestCase):
    def test_every_reason_has_a_non_empty_distinct_token_and_text(self):
        tokens = []
        texts = []
        for reason in GateReason:
            token = reason_token(reason)
            text = reason_text(reason)
            self.assertIsInstance(token, str)
            self.assertIsInstance(text, str)
            self.assertTrue(token.strip(), f"{reason} has an empty token")
            self.assertTrue(text.strip(), f"{reason} has an empty text")
            tokens.append(token)
            texts.append(text)
        self.assertEqual(len(tokens), len(set(tokens)), "tokens must be distinct")
        self.assertEqual(len(texts), len(set(texts)), "texts must be distinct")

    def test_reason_helpers_reject_non_reasons(self):
        for value in ("open", None, 1, GateReason):
            with self.subTest(value=value):
                with self.assertRaises(TypeError):
                    reason_token(value)
                with self.assertRaises(TypeError):
                    reason_text(value)

    def test_open_reason_is_reportable(self):
        gate, _received_at = open_gate()
        self.assertTrue(gate.open)
        self.assertEqual("handoff_observed", reason_token(gate.reason))


class GateMutationTest(unittest.TestCase):
    """The open decision must genuinely depend on freshness, eligibility and nonce."""

    def _baseline(self):
        gate = fresh_gate()
        gate.observe_status(status_json(nonce=NONCE, eligible=True), 100.0)
        gate.observe_px4_status(px4_status_json(nonce=NONCE), 100.0)
        return gate

    def test_baseline_is_open(self):
        self.assertTrue(self._baseline().evaluate(100.05).open)

    def test_corroboration_is_load_bearing(self):
        """Only the Phase 5 channel goes quiet; the Phase 3 channel stays ideal.

        The Phase 3 bridge keeps re-publishing, exactly as it does in flight, so
        the Phase 3 age never exceeds its bound.  The gate must close anyway,
        because what stopped is PX4.
        """

        gate = self._baseline()
        self.assertTrue(gate.evaluate(100.05).open)
        for step in range(1, 8):
            gate.observe_status(status_json(nonce=NONCE, eligible=True), 100.0 + 0.1 * step)

        decision = gate.evaluate(100.71)
        self.assertLessEqual(decision.status_age_sec, MAX_AGE,
                             "the Phase 3 observation is fresh by construction")
        self.assertFalse(decision.open)
        self.assertEqual(GateReason.PX4_STATUS_STALE, decision.reason)

        # A live PX4 status again, and the same Phase 3 stream is acceptable.
        gate.observe_px4_status(px4_status_json(nonce=NONCE), 100.72)
        self.assertTrue(gate.evaluate(100.73).open)

        # The PX4 boot identity is load bearing on its own, with everything
        # else still fresh.
        gate.observe_px4_status(px4_status_json(nonce=NONCE + 1), 100.74)
        mismatch = gate.evaluate(100.75)
        self.assertFalse(mismatch.open)
        self.assertEqual(GateReason.PX4_BOOT_NONCE_MISMATCH, mismatch.reason)

    def test_freshness_is_load_bearing(self):
        gate = self._baseline()
        self.assertTrue(gate.evaluate(100.05).open)
        # Perturb freshness only: same payload, same nonce, later evaluation.
        decision = gate.evaluate(100.0 + MAX_AGE + 0.0001)
        self.assertFalse(decision.open)
        self.assertEqual(GateReason.STATUS_STALE, decision.reason)
        # Back inside the bound the same observation is acceptable again.
        self.assertTrue(gate.evaluate(100.2).open)

    def test_eligibility_is_load_bearing(self):
        gate = fresh_gate()
        gate.observe_status(status_json(nonce=NONCE, eligible=False), 100.0)
        gate.observe_px4_status(px4_status_json(nonce=NONCE), 100.0)
        decision = gate.evaluate(100.05)
        self.assertFalse(decision.open)
        self.assertEqual(GateReason.HANDOFF_NOT_ELIGIBLE, decision.reason)
        # Perturb eligibility only: same nonce, same receipt time, fresh.
        gate.observe_status(status_json(nonce=NONCE, eligible=True), 100.0)
        self.assertTrue(gate.evaluate(100.05).open)

    def test_boot_nonce_is_load_bearing(self):
        gate = self._baseline()
        self.assertTrue(gate.evaluate(100.05).open)
        # Perturb the nonce only: fresh, eligible, different boot identity.
        gate.observe_status(status_json(nonce=NONCE + 1, eligible=True), 100.05)
        decision = gate.evaluate(100.06)
        self.assertFalse(decision.open)
        self.assertEqual(GateReason.BOOT_NONCE_CHANGED, decision.reason)

    def test_no_configuration_can_open_without_handoff(self):
        for max_age in (0.0, 0.5, 10.0, 1e9):
            with self.subTest(max_age=max_age):
                gate = Phase5HeadingGate(GateConfig(handoff_status_max_age_sec=max_age))
                gate.observe_status(status_json(eligible=False), 100.0)
                self.assertFalse(gate.evaluate(100.0).open)
                gate.reset()
                self.assertFalse(gate.evaluate(100.0).open)
                gate.observe_status("{}", 100.0)
                self.assertFalse(gate.evaluate(100.0).open)


class GatePhase5CorroborationTest(unittest.TestCase):
    """The Phase 3 handoff alone is not evidence that PX4 still exists.

    The Phase 3 bridge caches the last PX4 status and re-publishes it on a
    0.1 s timer.  After the handoff every field it publishes is frozen, so the
    same bytes arrive forever.  Crediting the local receipt time of those bytes
    would let a handoff from a boot that has since died - or rebooted - be
    replayed back into a fresh observation.  These are the cases that fail if
    the gate goes back to trusting the Phase 3 channel by itself.
    """

    def test_a_phase3_handoff_alone_never_opens(self):
        gate = fresh_gate()
        gate.observe_status(status_json(eligible=True), 10.0)
        decision = gate.evaluate(10.01)
        self.assertFalse(decision.open)
        self.assertEqual(GateReason.PX4_STATUS_MISSING, decision.reason)
        self.assertIsNone(decision.px4_status_age_sec)

    def test_no_px4_status_knob_can_open_a_phase3_only_gate(self):
        for px4_max_age in (0.0, 0.5, 10.0, 1e9):
            with self.subTest(px4_max_age=px4_max_age):
                gate = Phase5HeadingGate(GateConfig(handoff_status_max_age_sec=1e9,
                                                    px4_status_max_age_sec=px4_max_age))
                for step in range(20):
                    gate.observe_status(status_json(eligible=True), 100.0 + 0.1 * step)
                self.assertFalse(gate.evaluate(101.9).open)

    def test_replaying_a_frozen_handoff_cannot_reopen_the_gate(self):
        """The reviewed attack, verbatim: after PX4 goes quiet, re-deliver the
        old-but-eligible bytes forever and see whether the gate re-opens.

        The Phase 3 publication loop is the only thing that runs here, exactly
        as `ground_alignment_bridge.py` does it after `_handoff_complete`: every
        0.1 s the same frozen payload, carrying a fresh local receipt time.
        """

        gate = fresh_gate()
        frozen = status_json(nonce=NONCE, eligible=True)
        gate.observe_status(frozen, 0.0)
        gate.observe_px4_status(px4_status_json(nonce=NONCE), 0.0)
        self.assertTrue(gate.evaluate(0.01).open, "PX4 is alive here; opening is legitimate")

        gate.observe_status(frozen, 0.59)
        closed = gate.evaluate(0.6)
        self.assertFalse(closed.open)
        self.assertEqual(GateReason.PX4_STATUS_STALE, closed.reason)

        for step in range(36000):  # one hour of 0.1 s re-publications
            now = 0.61 + 0.1 * step
            gate.observe_status(frozen, now)
            if step % 1000 == 0:
                decision = gate.evaluate(now)
                self.assertFalse(decision.open, f"the replay re-opened the gate at step {step}")
                self.assertEqual(GateReason.PX4_STATUS_STALE, decision.reason)
                self.assertLessEqual(decision.status_age_sec, MAX_AGE,
                                     "the Phase 3 channel was fresh throughout")

        final = gate.evaluate(0.61 + 0.1 * 35999)
        self.assertFalse(final.open, "an hour of replayed handoff evidence re-opened the gate")
        self.assertEqual(GateReason.PX4_STATUS_STALE, final.reason)
        self.assertLessEqual(final.status_age_sec, MAX_AGE)

    def test_a_replayed_handoff_after_reset_does_not_reopen(self):
        """The operator escape hatch must not be defeated by a re-delivery."""

        gate, _received_at = open_gate()
        gate.reset()
        gate.observe_status(status_json(eligible=True), 300.0)
        decision = gate.evaluate(300.01)
        self.assertFalse(decision.open)
        self.assertEqual(GateReason.PX4_STATUS_MISSING, decision.reason)

    def test_a_dead_px4_link_closes_an_open_gate(self):
        gate, received_at = open_gate()
        self.assertTrue(gate.open)
        for step in range(1, 7):
            gate.observe_status(status_json(eligible=True), received_at + 0.1 * step)
        decision = gate.evaluate(received_at + 0.61)
        self.assertFalse(decision.open)
        self.assertEqual(GateReason.PX4_STATUS_STALE, decision.reason)
        self.assertTrue(decision.handoff_observed,
                        "losing PX4 does not unlearn the handoff; it withholds it")

    def test_a_px4_boot_change_closes_the_gate(self):
        gate, received_at = open_gate()
        gate.observe_px4_status(px4_status_json(nonce=NONCE + 1), received_at + 0.1)
        decision = gate.evaluate(received_at + 0.11)
        self.assertFalse(decision.open)
        self.assertEqual(GateReason.PX4_BOOT_NONCE_MISMATCH, decision.reason)

    def test_a_bridge_that_has_never_seen_px4_is_missing_not_stale(self):
        gate = fresh_gate()
        gate.observe_status(status_json(eligible=True), 10.0)
        gate.observe_px4_status(
            json.dumps({"px4_boot_nonce": None, "px4_status_age_sec": None,
                        "px4_status_present": False}, sort_keys=True),
            10.0,
        )
        decision = gate.evaluate(10.01)
        self.assertFalse(decision.open)
        self.assertEqual(GateReason.PX4_STATUS_MISSING, decision.reason)

    def test_unusable_px4_observations_never_open(self):
        cases = {
            "unparseable": ("{not json", GateReason.PX4_STATUS_INVALID),
            "not an object": ("[1, 2]", GateReason.PX4_STATUS_INVALID),
            "string age": (json.dumps({"px4_boot_nonce": NONCE,
                                       "px4_status_age_sec": "0.1"}), GateReason.PX4_STATUS_INVALID),
            "negative age": (json.dumps({"px4_boot_nonce": NONCE,
                                         "px4_status_age_sec": -1.0}), GateReason.PX4_STATUS_INVALID),
            "zero nonce": (json.dumps({"px4_boot_nonce": 0,
                                       "px4_status_age_sec": 0.0}), GateReason.PX4_STATUS_MISSING),
            "bool nonce": (json.dumps({"px4_boot_nonce": True,
                                       "px4_status_age_sec": 0.0}), GateReason.PX4_STATUS_INVALID),
            "no nonce": (json.dumps({"px4_status_age_sec": 0.0}), GateReason.PX4_STATUS_MISSING),
            "no age": (json.dumps({"px4_boot_nonce": NONCE}), GateReason.PX4_STATUS_MISSING),
        }
        for name, (payload, expected) in cases.items():
            with self.subTest(case=name):
                gate = fresh_gate()
                gate.observe_status(status_json(eligible=True), 10.0)
                gate.observe_px4_status(payload, 10.0)
                decision = gate.evaluate(10.01)
                self.assertFalse(decision.open)
                self.assertEqual(expected, decision.reason)

    def test_a_non_finite_px4_receipt_time_is_not_fresh(self):
        gate = fresh_gate()
        gate.observe_status(status_json(eligible=True), 10.0)
        gate.observe_px4_status(px4_status_json(), float("nan"))
        decision = gate.evaluate(10.01)
        self.assertFalse(decision.open)
        self.assertEqual(GateReason.PX4_STATUS_INVALID, decision.reason)

    def test_the_px4_observation_replaces_the_previous_one(self):
        gate, received_at = open_gate()
        gate.observe_px4_status("", received_at + 0.1)
        decision = gate.evaluate(received_at + 0.11)
        self.assertFalse(decision.open)
        self.assertEqual(GateReason.PX4_STATUS_INVALID, decision.reason)

    def test_the_px4_bound_is_the_only_thing_that_changes(self):
        """A wider Phase 5 bound admits an older PX4 status and nothing else.

        The Phase 3 bound is held far wider than every case here, so the only
        thing that can close the gate is the Phase 5 age.
        """

        for bound in (0.5, 5.0, 60.0):
            with self.subTest(bound=bound):
                gate = fresh_gate(max_age=1e9, px4_max_age=bound)
                gate.observe_status(status_json(eligible=True), 0.0)
                gate.observe_px4_status(px4_status_json(), 0.0)
                stale = gate.evaluate(bound + 0.001)
                self.assertFalse(stale.open)
                self.assertEqual(GateReason.PX4_STATUS_STALE, stale.reason)
                self.assertTrue(gate.evaluate(bound).open)


class GatePurityTest(unittest.TestCase):
    def test_module_has_no_ros_dependency(self):
        source = (SCRIPTS / "phase5_heading_gate.py").read_text()
        self.assertNotIn("rospy", source)
        self.assertNotIn("import ros", source)
        self.assertNotIn("std_msgs", source)
        self.assertNotIn("mavlink", source)


if __name__ == "__main__":
    unittest.main()

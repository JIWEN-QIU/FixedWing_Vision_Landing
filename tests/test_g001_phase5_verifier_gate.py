"""Deterministic tests for the G001 fixed Phase 5 verification gate.

Required by the G001 acceptance criteria: prove that `scripts/verify_phase5.py` classifies
precisely the three reviewed Phase 3 baseline failure signatures, rejects an extra or changed
failure, and still fails closed while Phase 5-specific automated tests are absent.

These tests deliberately do NOT execute the repository test suites. They drive the verifier's
pure parsing/classification/decision functions over synthetic byte streams, which makes them
fast, deterministic, and independent of the live PX4 checkout state.

Naming note: this file is intentionally NOT called `test_phase5*.py`. The verifier treats
Phase 5-specific feature tests as its coverage requirement, and the verifier's own self-test
must never be able to satisfy that requirement.
"""

from __future__ import annotations

import hashlib
import json
import os
import subprocess
import sys
import contextlib
import io
import tempfile
import unittest
import unittest.mock
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[1]
VERIFIER = REPO_ROOT / "scripts" / "verify_phase5.py"
sys.path.insert(0, str(REPO_ROOT / "scripts"))

import verify_phase5 as gate  # noqa: E402


RULE = "-" * 70
SEPARATOR = "=" * 70
SOURCE = "test/phase3_ground_alignment_state_test.py"


def _block(test_id: str, line_number: int, assertion_line: str, message: str) -> str:
    return (
        f"FAIL: {test_id} (__main__.GroundAlignmentStateTest)\n"
        f"{RULE}\n"
        "Traceback (most recent call last):\n"
        f'  File "{SOURCE}", line {line_number}, in {test_id}\n'
        f"    {assertion_line}\n"
        f"{message}\n"
    )


def _contact_block(depth: str = "0.005") -> str:
    collision = (
        "\"<collision name='front_wheel_collision'>\\n"
        "  <max_contacts>1</max_contacts>\\n"
        f"  <min_depth>{depth}</min_depth>\\n"
        "\""
    )
    return _block(
        "test_front_contact_plane_matches_the_measured_rear_contact_depth",
        120,
        "self.assertIn('<max_contacts>8</max_contacts>', front_collision)",
        f"AssertionError: '<max_contacts>8</max_contacts>' not found in {collision}",
    )


def _front_steer_block(scaling: str = "-0.75") -> str:
    channel = f"\"<channel name='front_steer'><input_scaling>{scaling}</input_scaling></channel>\""
    return _block(
        "test_front_steer_mapping_preserves_the_verified_phase3_sign",
        115,
        "self.assertIn('<input_scaling>0.60</input_scaling>', front_steer)",
        f"AssertionError: '<input_scaling>0.60</input_scaling>' not found in {channel}",
    )


def _passive_trace_block(token: str = "frontWheelLink") -> str:
    return _block(
        "test_phase4_passive_trace_is_built_and_sdf_is_synchronized",
        109,
        "self.assertIn(token, sdf)",
        f"AssertionError: '{token}' not found in '<?xml version=\"1.0\"?><sdf>...</sdf>'",
    )


def baseline_stderr(
    *,
    extra_failures: int = 0,
    ran: int = 27,
    failures: int = 3,
    errors: int = 0,
    skips: int = 0,
    contact_block: str | None = None,
    front_steer_block: str | None = None,
    passive_trace_block: str | None = None,
) -> bytes:
    """Build a synthetic unittest stderr stream shaped exactly like the reviewed baseline."""
    blocks = [
        contact_block if contact_block is not None else _contact_block(),
        front_steer_block if front_steer_block is not None else _front_steer_block(),
        passive_trace_block if passive_trace_block is not None else _passive_trace_block(),
    ]
    for index in range(extra_failures):
        blocks.append(
            _block(
                f"test_unreviewed_failure_{index}",
                200 + index,
                "self.assertTrue(False)",
                "AssertionError: False is not true",
            )
        )

    parts = [".", "F" * failures]
    for block in blocks:
        parts.append(SEPARATOR)
        parts.append(block)
    parts.append(RULE)
    parts.append(f"Ran {ran} tests in 0.007s")
    parts.append("")
    suffix = []
    if failures:
        suffix.append(f"failures={failures}")
    if errors:
        suffix.append(f"errors={errors}")
    if skips:
        suffix.append(f"skipped={skips}")
    if suffix:
        parts.append(f"FAILED ({', '.join(suffix)})")
    else:
        parts.append("OK")
    parts.append("")
    return "\n".join(parts).encode("utf-8")


def classify(stderr: bytes, *, exit_code: int = 1, fingerprint_ok: bool = True):
    return gate.classify_phase3_baseline_suite(
        stderr_bytes=stderr, exit_code=exit_code, fingerprint_matches=fingerprint_ok
    )


def reasons_text(verdict) -> str:
    return " | ".join(str(reason) for reason in verdict["reasons"])


class ReviewedBaselineClassificationTest(unittest.TestCase):
    """The gate must classify exactly the three reviewed signatures and nothing else."""

    def test_malformed_error_block_is_rejected_even_when_counts_still_agree(self):
        # A block header that `split_failure_blocks` cannot parse used to be invisible: it is not
        # one of the reviewed ids, carries no reviewed signature, and leaves the summary counts
        # untouched. It is nonetheless a second failure, so the header count must be reconciled
        # against the summary rather than trusting the counts alone.
        stderr = baseline_stderr().replace(b"Ran 27 tests", b"ERROR: something\n\nRan 27 tests")
        verdict = classify(stderr)
        self.assertEqual(gate.CLASSIFICATION_REJECTED, verdict["classification"], reasons_text(verdict))
        self.assertIn("baseline_block_count_mismatch", reasons_text(verdict))

    def test_extra_wellformed_failure_block_is_rejected(self):
        stderr = baseline_stderr().replace(
            b"Ran 27 tests",
            b"FAIL: test_someone_added_this (test_x.T)\n\nRan 28 tests",
        )
        verdict = classify(stderr)
        self.assertEqual(gate.CLASSIFICATION_REJECTED, verdict["classification"], reasons_text(verdict))

    def test_equal_count_failure_substitution_is_rejected(self):
        # Same count, same line numbers, same assertion text -- only the failing test's identity
        # moved to a test nobody reviewed. Counts and signatures must both be pinned for this to
        # be caught, since the totals are untouched.
        stderr = baseline_stderr().replace(
            b"test_front_steer_mapping_preserves_the_verified_phase3_sign",
            b"test_some_other_unreviewed_test",
        )
        verdict = classify(stderr)
        self.assertEqual(gate.CLASSIFICATION_REJECTED, verdict["classification"], reasons_text(verdict))

    def test_header_counter_matches_real_unittest_shape(self):
        # The cross-check is only safe if an untouched stream reconciles exactly.
        self.assertEqual((3, 0), gate.count_block_headers(baseline_stderr().decode("utf-8")))

    def test_reviewed_baseline_is_classified_as_waived(self):
        verdict = classify(baseline_stderr())
        self.assertEqual(gate.CLASSIFICATION_WAIVED, verdict["classification"], reasons_text(verdict))
        self.assertEqual(
            [
                "test_front_contact_plane_matches_the_measured_rear_contact_depth",
                "test_front_steer_mapping_preserves_the_verified_phase3_sign",
                "test_phase4_passive_trace_is_built_and_sdf_is_synchronized",
            ],
            verdict["waived_ids"],
        )
        self.assertEqual(27, verdict["parsed"]["ran"])
        self.assertEqual(3, verdict["parsed"]["failures"])

    def test_extra_failure_is_rejected(self):
        verdict = classify(baseline_stderr(extra_failures=1, failures=4))
        self.assertEqual(gate.CLASSIFICATION_REJECTED, verdict["classification"])
        self.assertEqual([], verdict["waived_ids"])
        text = reasons_text(verdict)
        self.assertIn("baseline_counts_drift", text)
        self.assertIn("baseline_failure_set_drift", text)

    def test_changed_contact_depth_evidence_is_rejected(self):
        """A "fix" to the SDF that changes the observed depth must not stay waived."""
        verdict = classify(baseline_stderr(contact_block=_contact_block(depth="0.001")))
        self.assertEqual(gate.CLASSIFICATION_REJECTED, verdict["classification"])
        self.assertIn("baseline_signature_drift", reasons_text(verdict))

    def test_changed_front_steer_scaling_evidence_is_rejected(self):
        verdict = classify(baseline_stderr(front_steer_block=_front_steer_block(scaling="0.50")))
        self.assertEqual(gate.CLASSIFICATION_REJECTED, verdict["classification"])
        self.assertIn("baseline_signature_drift", reasons_text(verdict))

    def test_different_missing_sdf_token_is_rejected(self):
        """The third waiver covers the exact token `frontWheelLink`, not any missing symbol."""
        verdict = classify(baseline_stderr(passive_trace_block=_passive_trace_block(token="leftRearWheelLink")))
        self.assertEqual(gate.CLASSIFICATION_REJECTED, verdict["classification"])
        self.assertIn("baseline_signature_drift", reasons_text(verdict))

    def test_same_test_id_failing_at_a_different_line_is_rejected(self):
        drifted = _block(
            "test_front_steer_mapping_preserves_the_verified_phase3_sign",
            999,
            "self.assertIn('<input_scaling>0.60</input_scaling>', front_steer)",
            "AssertionError: '<input_scaling>0.60</input_scaling>' not found in "
            "\"<channel name='front_steer'><input_scaling>-0.75</input_scaling></channel>\"",
        )
        verdict = classify(baseline_stderr(front_steer_block=drifted))
        self.assertEqual(gate.CLASSIFICATION_REJECTED, verdict["classification"])
        self.assertIn("baseline_signature_drift", reasons_text(verdict))

    def test_higher_test_count_is_rejected(self):
        verdict = classify(baseline_stderr(ran=28))
        self.assertEqual(gate.CLASSIFICATION_REJECTED, verdict["classification"])
        self.assertIn("baseline_counts_drift", reasons_text(verdict))

    def test_appearing_error_is_rejected(self):
        verdict = classify(baseline_stderr(errors=1))
        self.assertEqual(gate.CLASSIFICATION_REJECTED, verdict["classification"])
        self.assertIn("unexpected_errors", reasons_text(verdict))

    def test_appearing_skip_is_rejected(self):
        verdict = classify(baseline_stderr(skips=1))
        self.assertEqual(gate.CLASSIFICATION_REJECTED, verdict["classification"])
        self.assertIn("unexpected_skips", reasons_text(verdict))

    def test_clean_run_is_rejected_as_drift(self):
        """The reviewed baseline is 27/3/0/0. If the failures disappear the exception no longer
        applies, so the gate must not silently start reporting the suite as passed."""
        verdict = classify(baseline_stderr(failures=0), exit_code=0)
        self.assertEqual(gate.CLASSIFICATION_REJECTED, verdict["classification"])
        self.assertIn("baseline_counts_drift", reasons_text(verdict))

    def test_fingerprint_change_is_rejected(self):
        verdict = classify(baseline_stderr(), fingerprint_ok=False)
        self.assertEqual(gate.CLASSIFICATION_REJECTED, verdict["classification"])
        self.assertIn("continuing_waiver_fingerprint_changed", reasons_text(verdict))

    def test_truncated_output_is_rejected(self):
        truncated = baseline_stderr().split(b"Ran 27 tests")[0]
        verdict = classify(truncated)
        self.assertEqual(gate.CLASSIFICATION_REJECTED, verdict["classification"])
        self.assertIn("output_incomplete_or_truncated", reasons_text(verdict))

    def test_empty_output_is_rejected(self):
        verdict = classify(b"")
        self.assertEqual(gate.CLASSIFICATION_REJECTED, verdict["classification"])
        self.assertIn("output_incomplete_or_truncated", reasons_text(verdict))

    def test_raw_zero_exit_is_rejected_even_when_baseline_matches(self):
        """The addendum requires the raw runner exit to stay nonzero. A zero exit means the
        baseline moved, so the entrypoint must not be accepted."""
        stderr = baseline_stderr()
        raw = gate.parse_unittest_output(stderr)
        verdict = gate.evaluate_entrypoint(
            {
                "name": "px4_phase3_ground_alignment_state",
                "exit_code": 0,
                "execution_error": None,
                "baseline_waiver_eligible": True,
            },
            stdout=b"",
            stderr=stderr,
            fingerprint_ok=True,
        )
        self.assertFalse(verdict["acceptable"])
        self.assertIn("raw_exit_code_drift", reasons_text(verdict))
        self.assertIsNotNone(raw)
        self.assertTrue(raw.failures)


class ZeroTestFalseAcceptTest(unittest.TestCase):
    """A suite that collected zero tests must never count as a passing suite.

    This guards the sharpest false-accept hazard in the repository: several documented commands
    (e.g. `unittest discover scripts/tests` from PX4-Autopilot, where that directory does not
    exist) exit 0 having run nothing.
    """

    EMPTY_SUITE = b"----------------------------------------------------------------------\nRan 0 tests in 0.000s\n\nOK\n"

    def test_zero_test_suite_is_rejected(self):
        verdict = gate.evaluate_entrypoint(
            {"name": "phantom_suite", "exit_code": 0, "execution_error": None},
            stdout=b"",
            stderr=self.EMPTY_SUITE,
            fingerprint_ok=True,
        )
        self.assertFalse(verdict["acceptable"])
        self.assertIn("no_tests_collected", reasons_text(verdict))
        self.assertEqual(0, verdict["parsed"]["ran"])

    def test_genuinely_passing_suite_is_accepted(self):
        verdict = gate.evaluate_entrypoint(
            {"name": "real_suite", "exit_code": 0, "execution_error": None},
            stdout=b"",
            stderr=b"----------------------------------------------------------------------\nRan 4 tests in 0.001s\n\nOK\n",
            fingerprint_ok=True,
        )
        self.assertTrue(verdict["acceptable"])
        self.assertEqual("passed", verdict["classification"])

    def test_non_baseline_entrypoints_tolerate_growth_in_test_count(self):
        """Adding genuine tests to an existing suite must not spuriously reject it."""
        verdict = gate.evaluate_entrypoint(
            {"name": "grown_suite", "exit_code": 0, "execution_error": None},
            stdout=b"",
            stderr=b"----------------------------------------------------------------------\nRan 4000 tests in 9.9s\n\nOK\n",
            fingerprint_ok=True,
        )
        self.assertTrue(verdict["acceptable"])


class OutcomeContradictionTest(unittest.TestCase):
    """The summary line's outcome must agree with the counts carried on that same line.

    `unittest` prints `OK` only when nothing failed and `FAILED (...)` only when something did, so
    a stream that says one while counting the other is malformed, truncated or edited. Both
    directions were real false accepts before this check: a Phase 3 stream ending in
    `OK (failures=3)` was still classified as the reviewed baseline, and an ordinary suite whose
    last line is a bare `FAILED` was accepted as *passing*.
    """

    RULE_LINE = b"----------------------------------------------------------------------\n"

    @classmethod
    def _suite(cls, tail: bytes, ran: int = 4) -> bytes:
        return cls.RULE_LINE + b"Ran %d tests in 0.001s\n\n" % ran + tail

    def _verdict(self, tail: bytes):
        return gate.evaluate_entrypoint(
            {"name": "some_suite", "exit_code": 0, "execution_error": None},
            stdout=b"",
            stderr=self._suite(tail),
            fingerprint_ok=True,
            minimum_tests=1,
        )

    def test_baseline_stream_claiming_ok_while_counting_failures_is_rejected(self):
        verdict = classify(baseline_stderr().replace(b"FAILED (failures=3)", b"OK (failures=3)"))
        self.assertEqual(gate.CLASSIFICATION_REJECTED, verdict["classification"], reasons_text(verdict))
        self.assertIn("unittest_outcome_contradiction", reasons_text(verdict))

    def test_untampered_baseline_is_still_waived(self):
        verdict = classify(baseline_stderr())
        self.assertEqual(gate.CLASSIFICATION_WAIVED, verdict["classification"], reasons_text(verdict))

    def test_ordinary_suite_reporting_failed_with_no_counts_is_rejected(self):
        # The dangerous direction: a failing run read as a green one.
        for tail in (b"FAILED\n", b"FAILED (failures=0)\n", b"FAILED (errors=0)\n"):
            verdict = self._verdict(tail)
            self.assertFalse(verdict["acceptable"], tail)
            self.assertIn("unittest_outcome_contradiction", reasons_text(verdict), tail)

    def test_ordinary_suite_claiming_ok_while_counting_failures_is_rejected(self):
        for tail in (b"OK (failures=1)\n", b"OK (errors=1)\n"):
            verdict = self._verdict(tail)
            self.assertFalse(verdict["acceptable"], tail)
            self.assertIn("unittest_outcome_contradiction", reasons_text(verdict), tail)

    def test_consistent_outcomes_are_not_reported_as_contradictions(self):
        # A legitimate failing suite must be rejected for the real reason, not for a contradiction
        # this check invented; and a legitimate pass must stay a pass.
        passing = self._verdict(b"OK\n")
        self.assertTrue(passing["acceptable"], reasons_text(passing))
        for tail in (b"FAILED (failures=1)\n", b"FAILED (errors=2)\n", b"FAILED (failures=1, errors=1)\n"):
            verdict = self._verdict(tail)
            self.assertFalse(verdict["acceptable"], tail)
            self.assertNotIn("unittest_outcome_contradiction", reasons_text(verdict), tail)

    def test_helper_is_silent_on_consistent_summaries(self):
        ok = gate.parse_unittest_output(self._suite(b"OK\n"))
        self.assertIsNone(gate.unittest_outcome_contradiction(ok))
        failed = gate.parse_unittest_output(self._suite(b"FAILED (failures=1)\n"))
        self.assertIsNone(gate.unittest_outcome_contradiction(failed))
        bogus = gate.parse_unittest_output(self._suite(b"FAILED\n"))
        self.assertIsNotNone(gate.unittest_outcome_contradiction(bogus))


class ReviewedCountFloorTest(unittest.TestCase):
    """A suite that silently collapses to a handful of tests must not pass.

    Observed while probing this gate: a module that terminates the process during discovery left
    `repo_tests` reporting `Ran 1 test ... OK` and exiting 0, and nothing rejected it. The stream
    was internally consistent and the exit code was the success code, so only a count floor sees
    it. These tests pin the floor behaviour and the table that supplies it.
    """

    FLOOR_TABLE = {
        "px4_phase3_ground_alignment_state": 27,
        "px4_phase3_ground_alignment_protocol": 4,
        "ros_runway_state_estimator": 18,
        "ros_fixedwing_visual_guidance": 20,
        "ros_px4_interface": 27,
        "ros_runway_vision": 7,
        "ros_bringup": 14,
        "repo_tests": 155,
        "repo_scripts_tests": 187,
    }

    @staticmethod
    def _suite(ran: int) -> bytes:
        return (
            b"----------------------------------------------------------------------\n"
            b"Ran %d tests in 0.001s\n\nOK\n" % ran
        )

    def test_table_matches_the_reviewed_floors(self):
        self.assertEqual(self.FLOOR_TABLE, gate.REVIEWED_MINIMUM_TESTS)

    def test_table_covers_every_fixed_entrypoint_and_nothing_stale(self):
        """A fixed entrypoint with no floor would silently fall back to 1."""
        self.assertEqual(
            {entrypoint.name for entrypoint in gate.build_entrypoints()},
            set(gate.REVIEWED_MINIMUM_TESTS),
        )

    def test_collapsed_suite_below_its_floor_is_rejected(self):
        verdict = gate.evaluate_entrypoint(
            {"name": "repo_tests", "exit_code": 0, "execution_error": None},
            stdout=b"",
            stderr=self._suite(1),
            fingerprint_ok=True,
            minimum_tests=132,
        )
        self.assertFalse(verdict["acceptable"])
        self.assertIn("no_tests_collected", reasons_text(verdict))
        self.assertEqual(1, verdict["parsed"]["ran"])

    def test_suite_exactly_at_its_floor_is_accepted(self):
        verdict = gate.evaluate_entrypoint(
            {"name": "repo_tests", "exit_code": 0, "execution_error": None},
            stdout=b"",
            stderr=self._suite(132),
            fingerprint_ok=True,
            minimum_tests=132,
        )
        self.assertTrue(verdict["acceptable"])

    def test_growth_above_the_floor_is_accepted(self):
        verdict = gate.evaluate_entrypoint(
            {"name": "repo_tests", "exit_code": 0, "execution_error": None},
            stdout=b"",
            stderr=self._suite(500),
            fingerprint_ok=True,
            minimum_tests=132,
        )
        self.assertTrue(verdict["acceptable"])

    def test_build_report_supplies_the_reviewed_floor_not_the_default(self):
        """The floor must come from the table; a default of 1 is the bug being fixed."""
        seen = {}

        def fake_run(entrypoint, *, environment, timeout):
            seen[entrypoint.name] = True
            return (
                {
                    "name": entrypoint.name,
                    "cwd": str(entrypoint.cwd),
                    "argv": list(entrypoint.argv),
                    "exit_code": 0,
                    "execution_error": None,
                },
                b"",
                self._suite(1),
            )

        entrypoints = tuple(
            entrypoint
            for entrypoint in gate.build_entrypoints()
            if entrypoint.name == "repo_tests"
        )
        self.assertEqual(1, len(entrypoints))
        with tempfile.TemporaryDirectory() as tmp:
            with unittest.mock.patch.object(gate, "run_entrypoint", side_effect=fake_run):
                with unittest.mock.patch.object(gate, "discover_phase5_tests", return_value=[]):
                    report = gate.build_report(
                        entrypoints=entrypoints,
                        environment=os.environ.copy(),
                        evidence_dir=Path(tmp),
                        timeout=60,
                        fingerprint=gate.compute_waiver_fingerprint(),
                        fingerprint_ok=True,
                        now_utc="2026-01-01T00:00:00Z",
                    )
        record = report["entrypoints"][0]
        self.assertTrue(seen.get("repo_tests"))
        self.assertEqual(gate.REVIEWED_MINIMUM_TESTS["repo_tests"], record["minimum_tests"])
        # One test collected is below the reviewed floor, so this run must not be accepted.
        self.assertFalse(record["verdict"]["acceptable"])
        self.assertIn("no_tests_collected", reasons_text(record["verdict"]))

    def test_floor_table_cannot_be_quietly_emptied(self):
        """A cleared table would restore the collapse-to-one pass this fixes."""
        self.assertTrue(gate.REVIEWED_MINIMUM_TESTS)
        self.assertTrue(all(value >= 1 for value in gate.REVIEWED_MINIMUM_TESTS.values()))


class ExitCodeMappingTest(unittest.TestCase):
    """`main` must translate a rejection into a nonzero process exit.

    This is the property the addendum names directly: the verifier must exit nonzero while
    Phase 5-specific tests are absent. The report is supplied here rather than executed, because
    running the real gate from inside the suite it runs would recurse (see ReentrancyGuardTest).
    The real end-to-end exit code is additionally recorded in the evidence bundle.
    """

    def _report(self, accepted: bool):
        reasons = [] if accepted else [gate.PHASE5_ABSENT_REASON_PREFIX + " no modules"]
        return {
            "schema": "phase5_verification_report/v1",
            "aggregate_acceptance": {"accepted": accepted, "reasons": reasons},
        }

    def _run_main(self, accepted: bool, evidence_dir: str) -> int:
        # The guard short-circuits `main` before the report is built, and this suite runs as a
        # child of the gate, so the marker is normally present here. Drop it: this class proves
        # the report-to-exit-code mapping, and ReentrancyGuardTest owns the guard's behaviour.
        with unittest.mock.patch.dict(os.environ):
            os.environ.pop(gate.PHASE5_VERIFY_ENV_MARKER, None)
            # main() prints the report; keep the suite's own output clean.
            with contextlib.redirect_stdout(io.StringIO()):
                with unittest.mock.patch.object(gate, "build_report", return_value=self._report(accepted)):
                    return gate.main(["--evidence-dir", evidence_dir])

    def test_rejected_report_exits_nonzero(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.assertEqual(1, self._run_main(False, tmp))

    def test_accepted_report_exits_zero(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.assertEqual(0, self._run_main(True, tmp))

    def test_marker_present_short_circuits_before_any_report_is_built(self):
        # The guard must refuse *before* building a report, otherwise a nested run would execute
        # the whole suite tree and recurse. Assert the ordering, not just the exit code.
        with tempfile.TemporaryDirectory() as tmp:
            with unittest.mock.patch.dict(os.environ, {gate.PHASE5_VERIFY_ENV_MARKER: "1"}):
                with unittest.mock.patch.object(gate, "build_report") as builder:
                    with contextlib.redirect_stdout(io.StringIO()):
                        code = gate.main(["--evidence-dir", tmp])
                    self.assertEqual(1, code)
                    builder.assert_not_called()

    def test_marker_presence_alone_disables_the_guard(self):
        # Truthiness would let an empty-valued marker silently re-enable recursion.
        with tempfile.TemporaryDirectory() as tmp:
            with unittest.mock.patch.dict(os.environ, {gate.PHASE5_VERIFY_ENV_MARKER: ""}):
                with contextlib.redirect_stdout(io.StringIO()):
                    self.assertEqual(1, gate.main(["--evidence-dir", tmp]))

    def test_refusal_overwrites_a_stale_accepted_report(self):
        # A refusal that exits nonzero while yesterday's accepted report stays on disk would let
        # a reader see an acceptance this run explicitly declined to make.
        with tempfile.TemporaryDirectory() as tmp:
            (Path(tmp) / "report.json").write_text(
                json.dumps({"aggregate_acceptance": {"accepted": True, "reasons": []}}), encoding="utf-8"
            )
            with unittest.mock.patch.dict(os.environ, {gate.PHASE5_VERIFY_ENV_MARKER: "1"}):
                with contextlib.redirect_stdout(io.StringIO()):
                    self.assertEqual(1, gate.main(["--evidence-dir", tmp]))
            written = json.loads((Path(tmp) / "report.json").read_text(encoding="utf-8"))
            self.assertFalse(written["aggregate_acceptance"]["accepted"])
            self.assertIn("reentrant_invocation_refused", " ".join(written["aggregate_acceptance"]["reasons"]))

    def test_this_suite_behaves_identically_when_nested_under_the_gate(self):
        # Regression guard for a real defect: this suite runs both standalone and as a child of
        # the gate, and a test that only passed in one mode made the gate fail on itself. Run a
        # single test id (not the whole module, which would recurse) under the marker.
        completed = subprocess.run(
            [
                sys.executable,
                "-m",
                "unittest",
                "tests.test_g001_phase5_verifier_gate.ExitCodeMappingTest.test_accepted_report_exits_zero",
            ],
            cwd=str(REPO_ROOT),
            capture_output=True,
            text=True,
            env={**os.environ, gate.PHASE5_VERIFY_ENV_MARKER: "1"},
            timeout=300,
        )
        self.assertEqual(0, completed.returncode, completed.stderr[-2000:])

    def test_main_writes_the_report_to_the_evidence_directory(self):
        with tempfile.TemporaryDirectory() as tmp:
            self._run_main(False, tmp)
            written = json.loads((Path(tmp) / "report.json").read_text(encoding="utf-8"))
            self.assertFalse(written["aggregate_acceptance"]["accepted"])
            self.assertTrue(
                any(r.startswith(gate.PHASE5_ABSENT_REASON_PREFIX) for r in written["aggregate_acceptance"]["reasons"])
            )


class ParserTest(unittest.TestCase):
    def test_parser_reads_counts_ids_and_outcome(self):
        summary = gate.parse_unittest_output(baseline_stderr())
        self.assertIsNotNone(summary)
        self.assertEqual((27, 3, 0, 0), (summary.ran, summary.failures, summary.errors, summary.skips))
        self.assertEqual("FAILED", summary.outcome)
        self.assertEqual(3, len(summary.failing_ids))
        self.assertEqual((), summary.error_ids)

    def test_parser_returns_none_without_summary_line(self):
        self.assertIsNone(gate.parse_unittest_output(b"Ran 3 tests in 0.1s\n"))

    def test_parser_flags_unexpected_summary_keys(self):
        stderr = baseline_stderr().replace(
            b"FAILED (failures=3)", b"FAILED (failures=3, unexpected successes=1)"
        )
        summary = gate.parse_unittest_output(stderr)
        self.assertIsNotNone(summary)
        self.assertTrue(summary.unexpected_keys)

    def test_failure_blocks_are_split_per_test(self):
        blocks = gate.split_failure_blocks(baseline_stderr().decode("utf-8"))
        self.assertEqual(
            {
                "test_front_contact_plane_matches_the_measured_rear_contact_depth",
                "test_front_steer_mapping_preserves_the_verified_phase3_sign",
                "test_phase4_passive_trace_is_built_and_sdf_is_synchronized",
            },
            set(blocks),
        )


class FailClosedAggregateTest(unittest.TestCase):
    """The gate must fail closed when Phase 5-specific tests are absent."""

    def _passing_record(self, name: str):
        return {
            "name": name,
            "verdict": {"acceptable": True, "classification": "passed", "reasons": []},
        }

    def test_absent_phase5_coverage_forces_rejection(self):
        reasons = gate.aggregate_reasons(
            entrypoint_records=[self._passing_record("repo_tests")],
            phase5_modules=[],
            phase5_runs=[],
            fingerprint_ok=True,
        )
        self.assertTrue(any(reason.startswith("phase5_tests_absent") for reason in reasons), reasons)

    def test_present_and_passing_phase5_coverage_is_accepted(self):
        module = {"path": "/tmp/test_phase5_x.py", "directory": "/tmp", "pattern": "test_phase5*.py"}
        reasons = gate.aggregate_reasons(
            entrypoint_records=[self._passing_record("repo_tests")],
            phase5_modules=[module],
            phase5_runs=[self._passing_record("phase5_00_tmp")],
            fingerprint_ok=True,
        )
        self.assertEqual([], reasons)

    def test_failing_phase5_run_forces_rejection(self):
        module = {"path": "/tmp/test_phase5_x.py", "directory": "/tmp", "pattern": "test_phase5*.py"}
        reasons = gate.aggregate_reasons(
            entrypoint_records=[self._passing_record("repo_tests")],
            phase5_modules=[module],
            phase5_runs=[
                {
                    "name": "phase5_00_tmp",
                    "verdict": {
                        "acceptable": False,
                        "classification": gate.CLASSIFICATION_REJECTED,
                        "reasons": ["nonzero_exit: boom"],
                    },
                }
            ],
            fingerprint_ok=True,
        )
        self.assertEqual(1, len(reasons))
        self.assertIn("phase5_00_tmp", reasons[0])

    def test_rejected_entrypoint_forces_rejection(self):
        records = [
            {
                "name": "repo_tests",
                "verdict": {
                    "acceptable": False,
                    "classification": gate.CLASSIFICATION_REJECTED,
                    "reasons": ["nonzero_exit: repo_tests exited 1"],
                },
            }
        ]
        module = {"path": "/tmp/test_phase5_x.py", "directory": "/tmp", "pattern": "test_phase5*.py"}
        reasons = gate.aggregate_reasons(
            entrypoint_records=records,
            phase5_modules=[module],
            phase5_runs=[self._passing_record("phase5_00_tmp")],
            fingerprint_ok=True,
        )
        self.assertEqual(1, len(reasons))
        self.assertIn("repo_tests", reasons[0])

    def test_fingerprint_change_forces_rejection(self):
        module = {"path": "/tmp/test_phase5_x.py", "directory": "/tmp", "pattern": "test_phase5*.py"}
        reasons = gate.aggregate_reasons(
            entrypoint_records=[self._passing_record("repo_tests")],
            phase5_modules=[module],
            phase5_runs=[self._passing_record("phase5_00_tmp")],
            fingerprint_ok=False,
        )
        self.assertIn("continuing_waiver_fingerprint_changed", reasons)


class Phase5DiscoveryTest(unittest.TestCase):
    def _fixture(self, root: Path) -> None:
        (root / "tests").mkdir(parents=True)
        (root / "PX4-Autopilot" / "test" / "__pycache__").mkdir(parents=True)
        (root / "ros_ws" / "src" / "runway_vision" / "tests").mkdir(parents=True)

    def test_discovery_finds_phase5_named_tests(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self._fixture(root)
            (root / "tests" / "test_phase5_landing_geometry.py").write_text("")
            found = gate.discover_phase5_tests(root)
            self.assertEqual(1, len(found))
            self.assertEqual("phase5_named_test_module", found[0]["rule"])

    def test_discovery_finds_suffix_style_phase5_test_names(self):
        """An earlier attempt at this work named its Phase 5 test
        `phase5_landing_vision_guidance_state_test.py`. That convention must be recognised too,
        otherwise a later goal recreating it would leave the gate failing closed forever."""
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self._fixture(root)
            (root / "PX4-Autopilot" / "test" / "phase5_landing_vision_guidance_state_test.py").write_text("")
            found = gate.discover_phase5_tests(root)
            self.assertEqual(1, len(found))
            self.assertEqual("phase5_named_test_module", found[0]["rule"])

    def test_discovery_finds_tests_inside_a_phase5_directory(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self._fixture(root)
            target = root / "tests" / "phase5"
            target.mkdir()
            (target / "test_geometry.py").write_text("")
            found = gate.discover_phase5_tests(root)
            self.assertEqual(1, len(found))
            self.assertEqual("inside_phase5_directory", found[0]["rule"])

    def test_discovery_ignores_phase3_tests_that_merely_mention_landing(self):
        """Existing Phase 3 files contain 'landing'. Matching them would let the gate claim
        Phase 5 coverage that does not exist, which acceptance criterion 2 forbids."""
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self._fixture(root)
            vision_tests = root / "ros_ws" / "src" / "runway_vision" / "tests"
            (vision_tests / "test_phase3_landing_pause_contract.py").write_text("")
            (root / "tests" / "test_phase3_sitl_wiring.py").write_text("")
            (vision_tests / "landing_helpers.py").write_text("")
            self.assertEqual([], gate.discover_phase5_tests(root))

    def test_discovery_ignores_stale_bytecode(self):
        """A leftover `__pycache__/phase5_*.pyc` from an abandoned attempt must never count as
        Phase 5 coverage."""
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self._fixture(root)
            (root / "PX4-Autopilot" / "test" / "__pycache__" / "phase5_landing_x.cpython-38.pyc").write_bytes(b"\x00")
            self.assertEqual([], gate.discover_phase5_tests(root))

    def test_verifier_self_test_basename_names_this_actual_file(self):
        # Without this binding the exclusion below is self-referential: it would only prove the
        # constant excludes itself. Renaming this suite to a `test_phase5*.py` name while the
        # constant went stale would make the gate discover its own passing self-test as Phase 5
        # coverage — the exact false accept the exclusion exists to prevent.
        self.assertEqual(Path(__file__).name, gate.VERIFIER_SELF_TEST_BASENAME)

    def test_discovery_ignores_verifier_self_test(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self._fixture(root)
            (root / "tests" / gate.VERIFIER_SELF_TEST_BASENAME).write_text("")
            (root / "tests" / "test_phase5_only_real.py").write_text("")
            found = gate.discover_phase5_tests(root)
            self.assertEqual(1, len(found))
            self.assertNotIn(gate.VERIFIER_SELF_TEST_BASENAME, found[0]["path"])

    def test_discovery_would_reject_this_suite_if_it_were_phase5_named(self):
        # Names are what discovery keys on, so state plainly what the exclusion is buying: this
        # file's name is outside the Phase 5 rule, and a hypothetical phase5-named twin is not.
        self.assertIsNone(gate.phase5_discovery_rule(Path(__file__).resolve(), REPO_ROOT))
        self.assertEqual(
            "phase5_named_test_module",
            gate.phase5_discovery_rule(REPO_ROOT / "tests" / "test_phase5_verifier_gate.py", REPO_ROOT),
        )

    def test_both_phase5_naming_tokens_are_accepted(self):
        # `phase_5` exists because an abandoned earlier attempt named its module
        # `phase5_landing_vision_guidance_state_test.py`-style, and the suffix convention matters
        # as much as the prefix. Both tokens and both conventions must keep being recognised.
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "tests").mkdir(parents=True)
            for name in ("test_phase5_a.py", "test_phase_5_b.py", "phase5_c_test.py"):
                (root / "tests" / name).write_text("")
            found = gate.discover_phase5_tests(root)
            self.assertEqual(
                ["phase5_c_test.py", "test_phase5_a.py", "test_phase_5_b.py"],
                sorted(Path(str(m["relpath"])).name for m in found),
            )

    def test_checkout_path_containing_phase5_does_not_grant_coverage(self):
        # The rule is scoped to the test root. If it matched every component of the absolute
        # path, cloning the repo under a directory named `phase5` would make every existing
        # Phase 3/4 suite count as Phase 5 coverage and satisfy the fail-closed requirement.
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "phase5" / "FixedWing_Vision_Landing"
            (root / "tests").mkdir(parents=True)
            (root / "tests" / "test_phase3_sitl_wiring.py").write_text("")
            self.assertEqual([], gate.discover_phase5_tests(root))
            self.assertIsNone(
                gate.phase5_discovery_rule(root / "tests" / "test_phase3_sitl_wiring.py", root)
            )

    def test_phase5_directory_under_the_test_root_still_matches(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "tests" / "phase5").mkdir(parents=True)
            (root / "tests" / "phase5" / "test_heading.py").write_text("")
            found = gate.discover_phase5_tests(root)
            self.assertEqual(1, len(found))
            self.assertEqual("inside_phase5_directory", found[0]["rule"])

    def test_discovery_ignores_preexisting_phase3_and_phase4_tests(self):
        """Existing suites must never satisfy the Phase 5 coverage requirement."""
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self._fixture(root)
            (root / "tests" / "test_phase3_sitl_wiring.py").write_text("")
            (root / "tests" / "test_phase4_p0_recorder.py").write_text("")
            (root / "tests" / "test_phase2_contract_and_separation.py").write_text("")
            self.assertEqual([], gate.discover_phase5_tests(root))

    def test_stale_phase5_bytecode_in_the_live_tree_is_not_coverage(self):
        discovered = gate.discover_phase5_tests()
        for module in discovered:
            self.assertTrue(str(module["path"]).endswith(".py"))
            self.assertNotIn("__pycache__", str(module["path"]))


class SitlSafetyTest(unittest.TestCase):
    def test_default_entrypoints_are_sitl_free(self):
        self.assertEqual([], gate.assert_no_sitl_entrypoints(gate.build_entrypoints()))

    def test_each_default_entrypoint_runs_a_host_python_suite(self):
        for entrypoint in gate.build_entrypoints():
            self.assertEqual(gate.PYTHON, entrypoint.argv[0])
            self.assertTrue(entrypoint.cwd.is_dir(), entrypoint.cwd)

    def test_sitl_hazard_markers_are_detected(self):
        hazardous = (
            gate.Entrypoint(
                name="bad_rostest",
                cwd=REPO_ROOT,
                argv=(gate.PYTHON, "PX4-Autopilot/test/mavros_posix_tests_missions.test"),
                covers="should be rejected",
            ),
            gate.Entrypoint(
                name="bad_roslaunch",
                cwd=REPO_ROOT,
                argv=(gate.PYTHON, "scripts/auto_sitl_test.py"),
                covers="should be rejected",
            ),
        )
        violations = gate.assert_no_sitl_entrypoints(hazardous)
        flagged = {violation.split(":", 1)[0] for violation in violations}
        self.assertEqual({"bad_rostest", "bad_roslaunch"}, flagged)
        # Every hazardous entrypoint must be flagged, not merely some of them.
        self.assertEqual(2, len(flagged))

    def test_real_sitl_launchers_in_this_repository_are_flagged(self):
        # Markers that do not cover the launchers this repo actually ships are decoration. These
        # are the documented SITL entrypoints named in CLAUDE.md and the runbooks.
        launchers = (
            ("bash", "run.sh"),
            ("bash", "run_stock_reference.sh"),
            (gate.PYTHON, "scripts/auto_sitl_test.py"),
            (gate.PYTHON, "scripts/native_sdf_recovery_run.py"),
            (gate.PYTHON, "scripts/native_sdf_recovery_gazebo_contacts.py"),
            ("roslaunch", "bringup/phase3_ground_alignment_sitl.launch"),
        )
        for argv in launchers:
            with self.subTest(argv=argv):
                entrypoint = gate.Entrypoint(name="probe", cwd=REPO_ROOT, argv=argv, covers="x")
                self.assertTrue(gate.assert_no_sitl_entrypoints([entrypoint]), argv)

    def test_hazard_marker_list_cannot_be_quietly_shrunk(self):
        # The guard is only as good as its list, so pin the entries that matter.
        for marker in ("gazebo", "roslaunch", "roscore", "px4_sitl", "run.sh", "mavros"):
            with self.subTest(marker=marker):
                self.assertIn(marker, gate.SITL_HAZARD_MARKERS)

    def test_reviewed_baseline_command_matches_the_operator_addendum(self):
        """The addendum fixes this exact cwd and argv; drifting from it invalidates the waiver."""
        baseline = next(
            entrypoint
            for entrypoint in gate.build_entrypoints()
            if entrypoint.baseline_waiver_eligible
        )
        self.assertEqual("px4_phase3_ground_alignment_state", baseline.name)
        self.assertEqual(gate.PX4_ROOT, baseline.cwd)
        self.assertEqual(
            ("/usr/bin/python3", "test/phase3_ground_alignment_state_test.py"),
            baseline.argv,
        )

    def test_only_one_entrypoint_is_baseline_waiver_eligible(self):
        eligible = [entrypoint.name for entrypoint in gate.build_entrypoints() if entrypoint.baseline_waiver_eligible]
        self.assertEqual(["px4_phase3_ground_alignment_state"], eligible)

    def test_a_phase5_module_named_for_sitl_is_screened_out(self):
        """The reviewed miss: this name counted as Phase 5 coverage and matched no hazard marker.

        Markers for the specific spellings (`px4_sitl`, `sitl_run`, `auto_sitl_test`) do not cover
        the token they are built from, so a module naming SITL outright was discovered, passed the
        screen, and would have been run by the gate that must never start SITL.
        """
        relpath = "tests/test_phase5_sitl_e2e.py"
        self.assertEqual("phase5_named_test_module", gate.phase5_discovery_rule(REPO_ROOT / relpath))
        entrypoint = gate.Entrypoint(
            name="phase5_00_test_phase5_sitl_e2e", cwd=REPO_ROOT, argv=(relpath,), covers="x"
        )
        self.assertTrue(gate.assert_no_sitl_entrypoints([entrypoint]))

    def test_every_sitl_shaped_phase5_name_is_screened_out(self):
        # Both discovery rules, both naming conventions, and either case: the screen must not
        # depend on which spelling a future goal happens to choose.
        for relpath in (
            "tests/test_phase5_sitl_e2e.py",
            "tests/phase5/test_sitl_landing.py",
            "tests/test_phase5_SITL_rollout.py",
            "tests/phase5_sitl_test.py",
        ):
            with self.subTest(relpath=relpath):
                self.assertIsNotNone(gate.phase5_discovery_rule(REPO_ROOT / relpath))
                entrypoint = gate.Entrypoint(name="phase5_probe", cwd=REPO_ROOT, argv=(relpath,), covers="x")
                self.assertTrue(gate.assert_no_sitl_entrypoints([entrypoint]))


class ReviewedConstantTest(unittest.TestCase):
    def test_waiver_fingerprint_matches_the_operator_addendum(self):
        self.assertEqual(
            {
                "phase3_state_test_sha256": "9dc5f72e23002bcb4a9dd313b0ad2098ff46a2d0199add9bc35c2d3df53e9aab",
                "phase3_sdf_sha256": "833e52ef4b7f76b7dfe272445f27af248862640b0a6ae501465a183ed6449df3",
                "phase3_sdf_last_generated_sha256": "833e52ef4b7f76b7dfe272445f27af248862640b0a6ae501465a183ed6449df3",
                "gazebo_submodule_revision": "8b972f4360f4db8327932ee134383baa6b15dd2c",
            },
            gate.REVIEWED_WAIVER_FINGERPRINT,
        )

    def test_reviewed_baseline_counts_match_the_operator_addendum(self):
        self.assertEqual({"ran": 27, "failures": 3, "errors": 0, "skips": 0}, gate.REVIEWED_BASELINE_COUNTS)

    def test_waived_signatures_cover_exactly_three_named_tests(self):
        self.assertEqual(3, len(gate.WAIVED_SIGNATURES))
        self.assertEqual(
            {
                "test_front_contact_plane_matches_the_measured_rear_contact_depth",
                "test_front_steer_mapping_preserves_the_verified_phase3_sign",
                "test_phase4_passive_trace_is_built_and_sdf_is_synchronized",
            },
            {signature.test_id for signature in gate.WAIVED_SIGNATURES},
        )

    def test_each_waived_signature_records_a_classification_reason(self):
        for signature in gate.WAIVED_SIGNATURES:
            self.assertTrue(signature.classification_reason.strip(), signature.test_id)
            self.assertTrue(signature.assertion_token.strip(), signature.test_id)


class NoEscapeHatchTest(unittest.TestCase):
    """The addendum forbids a generic "ignore failures" switch."""

    FORBIDDEN = (
        "--ignore-failures",
        "--allow-failures",
        "--skip-failures",
        "--no-fail",
        "--ignore",
        "--force",
        "--no-verify",
        "--relax",
        "--best-effort",
    )

    def test_help_output_exposes_no_failure_ignoring_switch(self):
        completed = subprocess.run(
            [sys.executable, str(VERIFIER), "--help"],
            cwd=str(REPO_ROOT),
            capture_output=True,
            text=True,
            timeout=120,
        )
        self.assertEqual(0, completed.returncode, completed.stderr)
        for forbidden in self.FORBIDDEN:
            self.assertNotIn(forbidden, completed.stdout, forbidden)

    def test_source_defines_no_failure_ignoring_switch(self):
        source = VERIFIER.read_text(encoding="utf-8")
        for forbidden in self.FORBIDDEN:
            self.assertNotIn(f'"{forbidden}"', source, forbidden)

    def test_module_exposes_no_public_failure_override(self):
        public = [name for name in dir(gate) if not name.startswith("_")]
        for name in public:
            lowered = name.lower()
            self.assertNotIn("ignore", lowered, name)
            self.assertNotIn("override", lowered, name)


class ReentrancyGuardTest(unittest.TestCase):
    """The gate runs the repository suites, which contain this file. A nested invocation must be
    refused rather than recursing."""

    def test_nested_invocation_is_refused(self):
        environment = os.environ.copy()
        environment[gate.PHASE5_VERIFY_ENV_MARKER] = "1"
        with tempfile.TemporaryDirectory() as tmp:
            # Point the nested run at a scratch evidence dir. This suite executes inside the
            # gate's own repo_tests entrypoint, so a nested run that defaulted to the canonical
            # outputs/verify_phase5 would overwrite the real bundle mid-verification.
            completed = subprocess.run(
                [sys.executable, str(VERIFIER), "--evidence-dir", tmp],
                cwd=str(REPO_ROOT),
                capture_output=True,
                text=True,
                env=environment,
                timeout=120,
            )
            self.assertNotEqual(0, completed.returncode)
            report = json.loads(completed.stdout)
            self.assertFalse(report["aggregate_acceptance"]["accepted"])
            self.assertIn(
                "reentrant_invocation_refused", " ".join(report["aggregate_acceptance"]["reasons"])
            )
            # The refused run must leave its own rejection on disk, not a stale acceptance.
            written = json.loads((Path(tmp) / "report.json").read_text(encoding="utf-8"))
            self.assertFalse(written["aggregate_acceptance"]["accepted"])

    def test_child_environment_carries_the_marker(self):
        environment = gate.build_environment(gate.DEFAULT_ROS_PYTHONPATH)
        self.assertEqual("1", environment[gate.PHASE5_VERIFY_ENV_MARKER])
        self.assertIn(gate.DEFAULT_ROS_PYTHONPATH, environment["PYTHONPATH"])


class NonBaselineRejectionTest(unittest.TestCase):
    """The generic (non-waiver) rejection surface.

    Asserted explicitly because the baseline path is not the only way a suite can be unacceptable:
    without these, a mutant that accepts a FAILED suite, an errored suite, or a skips-only suite
    would keep the whole file green.
    """

    def _verify(self, stderr, exit_code=0, execution_error=None):
        return gate.evaluate_entrypoint(
            {
                "name": "subject",
                "exit_code": exit_code,
                "execution_error": execution_error,
                "baseline_waiver_eligible": False,
            },
            stdout=b"",
            stderr=stderr,
            fingerprint_ok=True,
        )

    FAILED = b"FAIL: test_x (m.T)\n\n" + b"-" * 70 + b"\nRan 3 tests in 0.1s\n\nFAILED (failures=1)\n"
    ERRORED = b"ERROR: test_y (m.T)\n\n" + b"-" * 70 + b"\nRan 3 tests in 0.1s\n\nFAILED (errors=1)\n"
    SKIPPED = b"-" * 70 + b"\nRan 3 tests in 0.1s\n\nOK (skipped=1)\n"
    OK = b"-" * 70 + b"\nRan 3 tests in 0.1s\n\nOK\n"

    def test_failed_suite_is_rejected(self):
        verdict = self._verify(self.FAILED)
        self.assertFalse(verdict["acceptable"], verdict)
        self.assertIn("unexpected_failures", reasons_text(verdict))
        self.assertEqual(1, verdict["parsed"]["failures"])

    def test_errored_suite_is_rejected(self):
        verdict = self._verify(self.ERRORED)
        self.assertFalse(verdict["acceptable"], verdict)
        self.assertIn("unexpected_errors", reasons_text(verdict))

    def test_skip_only_suite_is_rejected_and_named_as_skips(self):
        verdict = self._verify(self.SKIPPED)
        self.assertFalse(verdict["acceptable"], verdict)
        # Naming the category that actually tripped: a skip-only suite reported as "failures"
        # sends a reader hunting for a failure that does not exist.
        self.assertIn("unexpected_skips", reasons_text(verdict))
        self.assertNotIn("unexpected_failures", reasons_text(verdict))

    def test_nonzero_exit_is_rejected_and_reports_what_failed(self):
        verdict = self._verify(self.FAILED, exit_code=1)
        self.assertFalse(verdict["acceptable"], verdict)
        self.assertIn("nonzero_exit", reasons_text(verdict))
        self.assertIn("failures=1", reasons_text(verdict))

    def test_execution_error_is_rejected(self):
        verdict = self._verify(b"", execution_error="FileNotFoundError: nope")
        self.assertFalse(verdict["acceptable"], verdict)
        self.assertIn("FileNotFoundError", reasons_text(verdict))

    def test_unparseable_output_is_rejected(self):
        verdict = self._verify(b"this is not unittest output\n")
        self.assertFalse(verdict["acceptable"], verdict)
        self.assertIn("output_incomplete_or_truncated", reasons_text(verdict))

    def test_passing_suite_is_accepted(self):
        self.assertTrue(self._verify(self.OK)["acceptable"])


class FingerprintTest(unittest.TestCase):
    """`fingerprint_matches` decides whether the Phase 3 waiver still applies at all.

    It was previously never executed by any test, so an inverted or always-true comparison would
    have gone unnoticed while silently granting the waiver to any future SDF or test revision.
    """

    def test_live_tree_matches_the_reviewed_fingerprint(self):
        observed = gate.compute_waiver_fingerprint()
        self.assertTrue(gate.fingerprint_matches(observed), observed)

    def test_each_fingerprint_component_is_compared(self):
        observed = gate.compute_waiver_fingerprint()
        for key in gate.REVIEWED_WAIVER_FINGERPRINT:
            with self.subTest(component=key):
                mutated = dict(observed)
                mutated[key] = "0" * 64
                self.assertFalse(gate.fingerprint_matches(mutated))

    def test_a_missing_component_does_not_match(self):
        observed = gate.compute_waiver_fingerprint()
        mutated = dict(observed)
        mutated["gazebo_submodule_revision"] = None
        self.assertFalse(gate.fingerprint_matches(mutated))

    def test_unexpected_extra_component_does_not_match(self):
        observed = gate.compute_waiver_fingerprint()
        mutated = dict(observed)
        mutated["something_new"] = "abc"
        self.assertFalse(gate.fingerprint_matches(mutated))


class ReportContentTest(unittest.TestCase):
    """What the report records is part of the evidence contract, so assert it, not just the exit."""

    def _report(self):
        with tempfile.TemporaryDirectory() as tmp:
            with unittest.mock.patch.object(gate, "run_entrypoint") as runner:
                runner.return_value = (
                    {
                        "name": "subject",
                        "cwd": "/cwd",
                        "argv": ["prog", "arg"],
                        "exit_code": 0,
                        "execution_error": None,
                    },
                    b"",
                    b"-" * 70 + b"\nRan 1 test in 0.1s\n\nOK\n",
                )
                with unittest.mock.patch.object(gate, "discover_phase5_tests", return_value=[]):
                    return gate.build_report(
                        entrypoints=[gate.Entrypoint(name="subject", cwd=Path("/cwd"), argv=("prog", "arg"), covers="x")],
                        environment=os.environ.copy(),
                        evidence_dir=Path(tmp),
                        timeout=10,
                        fingerprint={},
                        fingerprint_ok=True,
                        now_utc="2026-09-29T00:00:00Z",
                    )

    def test_cwd_and_argv_are_recorded_verbatim(self):
        record = self._report()["entrypoints"][0]
        self.assertEqual("/cwd", record["cwd"])
        self.assertEqual(["prog", "arg"], record["argv"])

    def test_dirty_state_is_recorded_as_state_not_only_a_count(self):
        observed = self._report()["revisions"]["observed"]["dirty_state"]
        self.assertTrue(observed["available"])
        self.assertEqual(len(observed["entries"]), observed["entry_count"])
        self.assertEqual(
            hashlib.sha256(("\n".join(observed["entries"]) + "\n").encode("utf-8")).hexdigest(),
            observed["sha256"],
        )

    def test_dirty_state_is_recorded_for_every_worktree_the_plan_names(self):
        observed = self._report()["revisions"]["observed"]
        by_worktree = observed["dirty_state_by_worktree"]
        self.assertEqual({"project", "px4", "gazebo"}, set(by_worktree))
        # The flat key is retained for continuity with earlier reports: it is the project
        # worktree's entry, not a third opinion about it.
        self.assertEqual(observed["dirty_state"], by_worktree["project"])
        for name, state in by_worktree.items():
            with self.subTest(worktree=name):
                self.assertEqual(len(state["entries"]), state["entry_count"])
                self.assertEqual(
                    hashlib.sha256(("\n".join(state["entries"]) + "\n").encode("utf-8")).hexdigest(),
                    state["sha256"],
                )

    def test_the_recorded_worktrees_are_three_distinct_repositories(self):
        # A per-worktree record is only worth anything if each listing is taken where the changes
        # are. The outer project reports a dirty submodule as one "modified content" line, which
        # announces that PX4 or Gazebo changed while saying nothing about what changed inside.
        self.assertEqual(gate.PX4_ROOT / gate.GAZEBO_SUBMODULE_PATH, gate.GAZEBO_ROOT)
        self.assertNotEqual(gate.REPO_ROOT, gate.PX4_ROOT)
        self.assertNotEqual(gate.PX4_ROOT, gate.GAZEBO_ROOT)

    def test_each_worktree_is_queried_directly(self):
        # The shape of the record alone proves nothing: three copies of the project listing have
        # exactly the same keys. What makes the record mean anything is that the listing is taken
        # where the changes are, so assert the roots that were actually asked.
        with unittest.mock.patch.object(gate, "run_git", return_value="") as git:
            by_worktree = gate.observed_dirty_state_by_worktree()
        self.assertEqual(
            [gate.REPO_ROOT, gate.PX4_ROOT, gate.GAZEBO_ROOT],
            [call.args[1] for call in git.call_args_list],
        )
        self.assertEqual({"project", "px4", "gazebo"}, set(by_worktree))
        for call in git.call_args_list:
            with self.subTest(cwd=call.args[1]):
                self.assertEqual(["status", "--porcelain"], list(call.args[0]))

    def test_an_unreadable_worktree_is_recorded_rather_than_raised(self):
        # Provenance is recorded, never assumed: a worktree git cannot read is reported as
        # unavailable instead of failing the run or, worse, silently borrowing another's listing.
        with unittest.mock.patch.object(gate, "run_git", return_value=None):
            state = gate.observed_dirty_state(gate.PX4_ROOT)
        self.assertFalse(state["available"])
        self.assertIsNone(state["sha256"])
        self.assertIsNone(state["entry_count"])


class CompositionTest(unittest.TestCase):
    """The real `build_report` composition, with only the execution boundary faked.

    ExitCodeMappingTest stubs `build_report` entirely, so on its own it would keep passing if
    `build_report` stopped folding Phase 5 coverage into acceptance. Here `build_report` runs for
    real — discovery, aggregation, the accepted flag and the exit code are all the production
    code paths — and only `run_entrypoint` (the subprocess boundary) and discovery are replaced.
    """

    def _fake_run(self, record_factory):
        def run(entrypoint, *, environment, timeout):
            # Phase 5 runs are judged on the independent driver result, so the fake execution
            # boundary has to produce one exactly as the real driver would.
            result_path = Path(str(entrypoint.argv[-1]))
            if result_path.suffix == ".json":
                result_path.write_text(
                    json.dumps(
                        {
                            "loaded": 1,
                            "tests_run": 1,
                            "failures": 0,
                            "errors": 0,
                            "skipped": 0,
                            "success": True,
                        }
                    ),
                    encoding="utf-8",
                )
            return record_factory(entrypoint), b"", b""

        return run

    def _passing_record(self, entrypoint):
        return {
            "name": entrypoint.name,
            "cwd": str(entrypoint.cwd),
            "argv": list(entrypoint.argv),
            "exit_code": 0,
            "parsed": {"ran": 1, "failures": 0, "errors": 0, "skips": 0},
            "stdout_sha256": "x",
            "stderr_sha256": "y",
        }

    def _build(self, *, phase5_modules):
        with tempfile.TemporaryDirectory() as tmp:
            with unittest.mock.patch.object(
                gate, "run_entrypoint", self._fake_run(self._passing_record)
            ):
                with unittest.mock.patch.object(gate, "discover_phase5_tests", return_value=phase5_modules):
                    with unittest.mock.patch.object(gate, "parse_unittest_output") as parser:
                        parser.return_value = gate.UnittestSummary(
                            ran=1, failures=0, errors=0, skips=0, failing_ids=(), error_ids=(),
                            outcome="OK", unexpected_keys=(),
                        )
                        return gate.build_report(
                            entrypoints=[gate.Entrypoint(name="fake", cwd=REPO_ROOT, argv=("true",), covers="x")],
                            environment=os.environ.copy(),
                            evidence_dir=Path(tmp),
                            timeout=10,
                            fingerprint={"a": "b"},
                            fingerprint_ok=True,
                            now_utc="2026-09-29T00:00:00Z",
                        )

    def test_absent_phase5_coverage_rejects_through_the_real_composition(self):
        report = self._build(phase5_modules=[])
        self.assertFalse(report["aggregate_acceptance"]["accepted"])
        self.assertIn(gate.PHASE5_ABSENT_REASON_PREFIX, " ".join(report["aggregate_acceptance"]["reasons"]))
        self.assertFalse(report["phase5_coverage"]["present"])

    def test_present_passing_phase5_coverage_accepts_through_the_real_composition(self):
        module = {"relpath": "tests/test_phase5_x.py", "path": "/x/tests/test_phase5_x.py", "rule": "r"}
        report = self._build(phase5_modules=[module])
        self.assertEqual([], report["aggregate_acceptance"]["reasons"])
        self.assertTrue(report["aggregate_acceptance"]["accepted"])
        self.assertTrue(report["phase5_coverage"]["passed"])

    def test_a_sitl_named_phase5_module_is_refused_and_never_executed(self):
        """The reviewed miss, driven through the real composition rather than the pure helpers.

        Refusing is not enough on its own: "the verifier does not start SITL" is a claim about
        what it ran, and a module that was executed and then rejected has still been executed. The
        call count is what makes that distinction, so it is asserted directly.
        """
        module = {
            "relpath": "tests/test_phase5_sitl_e2e.py",
            "path": "/x/tests/test_phase5_sitl_e2e.py",
            "rule": "phase5_named_test_module",
        }
        with tempfile.TemporaryDirectory() as tmp:
            with unittest.mock.patch.object(
                gate,
                "run_entrypoint",
                unittest.mock.MagicMock(side_effect=self._fake_run(self._passing_record)),
            ) as runner:
                with unittest.mock.patch.object(gate, "discover_phase5_tests", return_value=[module]):
                    report = gate.build_report(
                        entrypoints=[
                            gate.Entrypoint(name="fake", cwd=REPO_ROOT, argv=("true",), covers="x")
                        ],
                        environment=os.environ.copy(),
                        evidence_dir=Path(tmp),
                        timeout=10,
                        fingerprint={"a": "b"},
                        fingerprint_ok=True,
                        now_utc="2026-09-29T00:00:00Z",
                    )
        self.assertFalse(report["aggregate_acceptance"]["accepted"])
        # Exactly one call: the fixed entrypoint. The hazardous module was refused, not run.
        self.assertEqual(1, runner.call_count)
        run = report["phase5_coverage"]["runs"][0]
        self.assertIsNone(run["exit_code"])
        self.assertEqual(gate.CLASSIFICATION_REJECTED, run["verdict"]["classification"])
        self.assertIn("sitl", " ".join(run["verdict"]["reasons"]))
        self.assertFalse(report["phase5_coverage"]["passed"])

    def test_acceptance_is_derived_from_the_reasons_not_a_constant(self):
        # Guard against the composition hardcoding either verdict.
        self.assertFalse(self._build(phase5_modules=[])["aggregate_acceptance"]["accepted"])
        self.assertTrue(
            self._build(phase5_modules=[{"relpath": "tests/test_phase5_x.py", "path": "p", "rule": "r"}])[
                "aggregate_acceptance"
            ]["accepted"]
        )


class Phase5DriverTest(unittest.TestCase):
    """A Phase 5 module must not be able to manufacture its own passing verdict.

    `python -m unittest <module>` imports the module before running anything, so import-time code
    can write a synthetic "Ran 1 test ... OK" to stderr and exit 0 with no test ever running. The
    driver loads and runs the tests itself and records what it saw, so the verdict rests on a
    count the module does not control.
    """

    FORGED = b"----------------------------------------------------------------------\nRan 1 test in 0.001s\n\nOK\n"

    def _record(self, driver_result):
        return {
            "name": "phase5_00_probe",
            "exit_code": 0,
            "driver_result": driver_result,
            "baseline_waiver_eligible": False,
        }

    def _evaluate(self, driver_result, stderr):
        with unittest.mock.patch.object(gate, "parse_unittest_output") as parser:
            parser.return_value = gate.UnittestSummary(
                ran=1, failures=0, errors=0, skips=0, failing_ids=(), error_ids=(),
                outcome="OK", unexpected_keys=(),
            )
            return gate.evaluate_entrypoint(
                self._record(driver_result), stdout=b"", stderr=stderr,
                fingerprint_ok=True, minimum_tests=1, require_driver=True,
            )

    def test_forged_summary_with_import_time_exit_is_rejected(self):
        # Exactly what the driver produced for a module that printed a fake summary then exited.
        verdict = self._evaluate(
            {"loaded": 0, "tests_run": 0, "failures": 0, "errors": 0, "skipped": 0,
             "success": False, "load_error": "SystemExit: 0"},
            self.FORGED,
        )
        self.assertFalse(verdict["acceptable"])
        self.assertIn("driver_load_error", " ".join(verdict["reasons"]))

    def test_missing_driver_evidence_is_rejected(self):
        verdict = self._evaluate(None, self.FORGED)
        self.assertFalse(verdict["acceptable"])
        self.assertIn("driver_evidence_missing", " ".join(verdict["reasons"]))

    def test_driver_loading_zero_tests_is_rejected(self):
        verdict = self._evaluate(
            {"loaded": 0, "tests_run": 0, "failures": 0, "errors": 0, "skipped": 0, "success": True},
            self.FORGED,
        )
        self.assertFalse(verdict["acceptable"])
        self.assertIn("driver_loaded_no_tests", " ".join(verdict["reasons"]))

    def test_driver_and_stream_disagreeing_is_rejected(self):
        # The module claims one passing test; the driver saw five run with a failure.
        verdict = self._evaluate(
            {"loaded": 5, "tests_run": 5, "failures": 1, "errors": 0, "skipped": 0, "success": False},
            self.FORGED,
        )
        self.assertFalse(verdict["acceptable"])
        self.assertIn("driver_summary_disagreement", " ".join(verdict["reasons"]))

    def test_agreeing_driver_and_stream_are_accepted(self):
        verdict = self._evaluate(
            {"loaded": 1, "tests_run": 1, "failures": 0, "errors": 0, "skipped": 0, "success": True},
            self.FORGED,
        )
        self.assertTrue(verdict["acceptable"], verdict)

    def test_unexpected_summary_keys_are_rejected_outside_the_baseline_too(self):
        with unittest.mock.patch.object(gate, "parse_unittest_output") as parser:
            parser.return_value = gate.UnittestSummary(
                ran=1, failures=0, errors=0, skips=0, failing_ids=(), error_ids=(),
                outcome="OK", unexpected_keys=("expected failures=1",),
            )
            verdict = gate.evaluate_entrypoint(
                self._record(None), stdout=b"", stderr=b"", fingerprint_ok=True, minimum_tests=1
            )
        self.assertFalse(verdict["acceptable"])
        self.assertIn("unexpected_summary_keys", " ".join(verdict["reasons"]))

    def test_real_driver_rejects_a_forging_module_and_accepts_a_real_one(self):
        # End-to-end through the actual driver, not a synthetic record.
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "test_phase5_forge.py").write_text(
                "import sys\n"
                "sys.stderr.write('-' * 70 + '\\nRan 1 test in 0.001s\\n\\nOK\\n')\n"
                "sys.exit(0)\n",
                encoding="utf-8",
            )
            (root / "test_phase5_real.py").write_text(
                "import unittest\n\n\nclass T(unittest.TestCase):\n    def test_ok(self):\n        pass\n",
                encoding="utf-8",
            )
            outcomes = {}
            for name in ("test_phase5_forge", "test_phase5_real"):
                result_path = root / f"{name}.driver.json"
                completed = subprocess.run(
                    [gate.PYTHON, "-c", gate.PHASE5_DRIVER_SOURCE, str(root / f"{name}.py"), str(result_path)],
                    cwd=str(root), capture_output=True, timeout=120,
                )
                outcomes[name] = (completed.returncode, gate.read_driver_result(result_path))
        forge_code, forge_result = outcomes["test_phase5_forge"]
        self.assertNotEqual(0, forge_code)
        self.assertTrue(forge_result["load_error"])
        self.assertEqual(0, forge_result["loaded"])
        real_code, real_result = outcomes["test_phase5_real"]
        self.assertEqual(0, real_code)
        self.assertEqual(1, real_result["loaded"])
        self.assertTrue(real_result["success"])


class EvidenceBundleTest(unittest.TestCase):
    """An interrupted run must not leave one run's bytes beside another run's report."""

    def test_incomplete_marker_invalidates_the_bundle(self):
        with tempfile.TemporaryDirectory() as tmp:
            evidence = Path(tmp)
            self.assertFalse(gate.evidence_bundle_is_complete(evidence))
            gate.write_json_atomic(evidence / "report.json", {"aggregate_acceptance": {"accepted": True}})
            self.assertTrue(gate.evidence_bundle_is_complete(evidence))
            (evidence / gate.EVIDENCE_MARKER_NAME).write_text("run started\n", encoding="utf-8")
            self.assertFalse(gate.evidence_bundle_is_complete(evidence))

    def test_atomic_write_leaves_no_temporary_file(self):
        with tempfile.TemporaryDirectory() as tmp:
            target = Path(tmp) / "report.json"
            gate.write_json_atomic(target, {"a": 1})
            self.assertEqual({"a": 1}, json.loads(target.read_text(encoding="utf-8")))
            self.assertEqual(["report.json"], sorted(p.name for p in Path(tmp).iterdir()))

    def test_refusal_path_removes_a_stale_incomplete_marker(self):
        with tempfile.TemporaryDirectory() as tmp:
            evidence = Path(tmp)
            (evidence / gate.EVIDENCE_MARKER_NAME).write_text("run started\n", encoding="utf-8")
            with contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(1, gate.refuse(evidence, ["nope"]))
            self.assertTrue(gate.evidence_bundle_is_complete(evidence))

    def test_stale_artifacts_from_an_earlier_run_are_removed(self):
        """A disappeared module would otherwise leave its driver JSON in the bundle forever.

        Driver results are named after the module that produced them, so unlike the streams they
        are not overwritten by a later run that no longer discovers that module. Observed for real:
        a deleted probe's driver JSON survived in the canonical bundle.
        """
        with tempfile.TemporaryDirectory() as tmp:
            evidence = Path(tmp)
            stale = [
                "phase5_00_test_phase5_gone_tmp.driver.json",
                "repo_tests.stdout.bin",
                "repo_tests.stderr.bin",
            ]
            for name in stale:
                (evidence / name).write_bytes(b"old")
            (evidence / "report.json").write_text("{}", encoding="utf-8")
            (evidence / "operator-notes.txt").write_text("keep me", encoding="utf-8")

            removed = gate.clear_stale_evidence(evidence)

            self.assertEqual(sorted(stale), sorted(removed))
            for name in stale:
                self.assertFalse((evidence / name).exists(), name)
            # Not this gate's artifact, so not this gate's to delete.
            self.assertTrue((evidence / "operator-notes.txt").is_file())

    def test_cleanup_is_safe_on_a_missing_directory(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.assertEqual([], gate.clear_stale_evidence(Path(tmp) / "never-created"))

    def test_final_bundle_listing_excludes_the_incomplete_marker(self):
        """A bundle that claims `complete: true` must not list `run_incomplete` as one of its files."""
        with tempfile.TemporaryDirectory() as tmp:
            evidence = Path(tmp)
            with unittest.mock.patch.dict(os.environ):
                os.environ.pop(gate.PHASE5_VERIFY_ENV_MARKER, None)
                with unittest.mock.patch.object(
                    gate,
                    "build_report",
                    return_value={"aggregate_acceptance": {"accepted": True, "reasons": []}},
                ):
                    with contextlib.redirect_stdout(io.StringIO()):
                        self.assertEqual(0, gate.main(["--evidence-dir", str(evidence)]))
            on_disk = json.loads((evidence / "report.json").read_text(encoding="utf-8"))
        files = on_disk["evidence_bundle"]["files"]
        self.assertNotIn(gate.EVIDENCE_MARKER_NAME, files)
        self.assertIn("report.json", files)
        self.assertFalse((evidence / gate.EVIDENCE_MARKER_NAME).exists())


class ExecutionCaptureTest(unittest.TestCase):
    """Raw stream capture is the evidence contract; prove it without running the real suites."""

    def test_run_entrypoint_preserves_raw_streams_hashes_and_exit_code(self):
        script = "import sys; sys.stdout.write('OUT'); sys.stderr.write('ERR'); sys.exit(3)"
        entrypoint = gate.Entrypoint(name="probe", cwd=REPO_ROOT, argv=(gate.PYTHON, "-c", script), covers="probe")
        record, stdout, stderr = gate.run_entrypoint(
            entrypoint, environment=gate.build_environment(gate.DEFAULT_ROS_PYTHONPATH), timeout=120
        )
        self.assertEqual(3, record["exit_code"])
        self.assertEqual(b"OUT", stdout)
        self.assertEqual(b"ERR", stderr)
        # Independent digests, not `gate.sha256_bytes` compared against itself: the hash the gate
        # records must equal what any other tool would compute for those exact bytes.
        self.assertEqual(hashlib.sha256(b"OUT").hexdigest(), record["stdout_sha256"])
        self.assertEqual(hashlib.sha256(b"ERR").hexdigest(), record["stderr_sha256"])
        self.assertEqual(3, record["stdout_bytes"])
        self.assertEqual(3, record["stderr_bytes"])
        self.assertIsNone(record["execution_error"])

    def test_missing_executable_is_recorded_not_raised(self):
        entrypoint = gate.Entrypoint(
            name="missing", cwd=REPO_ROOT, argv=("/nonexistent/definitely-not-here",), covers="probe"
        )
        record, stdout, stderr = gate.run_entrypoint(
            entrypoint, environment=os.environ.copy(), timeout=60
        )
        self.assertIsNone(record["exit_code"])
        self.assertTrue(record["execution_error"])
        self.assertEqual(b"", stdout)
        self.assertEqual(b"", stderr)

    def test_evidence_bundle_writes_exact_bytes(self):
        with tempfile.TemporaryDirectory() as tmp:
            payload = b"\x00\x01raw-stream-bytes\n"
            name = gate.write_stream(Path(tmp), "probe", "stderr", payload)
            self.assertEqual("probe.stderr.bin", name)
            self.assertEqual(payload, (Path(tmp) / name).read_bytes())


if __name__ == "__main__":
    unittest.main()

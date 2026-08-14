import unittest

from scripts.native_sdf_recovery.contracts import Decision
from scripts.native_sdf_recovery.reducer import CandidateRule, ClockAnchor, TimedEvent, calibrate_clocks, reduce_events


class NativeSdfRecoveryReducerContractTest(unittest.TestCase):
    def setUp(self):
        self.calibration = calibrate_clocks(
            (
                ClockAnchor(100, 1_000_000, 1, "run-a"),
                ClockAnchor(200, 2_000_000, 2, "run-a"),
                ClockAnchor(300, 3_000_000, 3, "run-a"),
            ),
            max_residual_ns=1,
            association_window_ns=1_000,
        )

    def _events(self, kind="state", value="armed", run_id="run-a"):
        return (
            TimedEvent("ulog", 0, kind, value, px4_hrt_us=100, run_id=run_id),
            TimedEvent("gazebo", 1_000_000, kind, value, run_id=run_id),
        )

    def test_returns_insufficient_evidence_when_clock_calibration_is_missing(self):
        ulog, gazebo = self._events()

        reduction = reduce_events((ulog,), (gazebo,))

        self.assertEqual(reduction.decision, Decision.INSUFFICIENT_EVIDENCE)
        self.assertIn("clock mapping", reduction.reason)

    def test_returns_insufficient_evidence_when_events_and_calibration_have_different_run_ids(self):
        ulog, gazebo = self._events(run_id="run-b")

        reduction = reduce_events((ulog,), (gazebo,), calibration=self.calibration)

        self.assertEqual(reduction.decision, Decision.INSUFFICIENT_EVIDENCE)
        self.assertIn("one run", reduction.reason)

    def test_returns_insufficient_evidence_when_sources_disagree_on_a_paired_value(self):
        ulog, _ = self._events(value="armed")
        _, gazebo = self._events(value="disarmed")

        reduction = reduce_events((ulog,), (gazebo,), calibration=self.calibration)

        self.assertEqual(reduction.decision, Decision.INSUFFICIENT_EVIDENCE)
        self.assertIn("unmatched ULog", reduction.reason)

    def test_reports_early_stop_from_one_source_even_when_dual_source_evidence_is_incomplete(self):
        ulog = TimedEvent("ulog", 0, "failsafe", "roll_limit", px4_hrt_us=100, run_id="run-a")

        reduction = reduce_events((ulog,), (), calibration=self.calibration)

        self.assertEqual(reduction.decision, Decision.INSUFFICIENT_EVIDENCE)
        self.assertEqual(reduction.early_stop_source, "ulog")
        self.assertEqual(reduction.early_stop_ns, 1_000_000)

    def test_does_not_make_a_causal_claim_without_a_dual_source_crash_observation(self):
        ulog, gazebo = self._events()
        rule = CandidateRule("ground-contact", frozenset({"state"}), "slip decreases next run", "no slip change")

        reduction = reduce_events((ulog,), (gazebo,), calibration=self.calibration, candidate_rules=(rule,))

        self.assertEqual(reduction.decision, Decision.PASS)
        self.assertIsNone(reduction.causal_claim)

    def test_returns_insufficient_evidence_when_candidate_ranking_is_tied(self):
        ulog, gazebo = self._events(kind="wheel_slip", value="high")
        rules = (
            CandidateRule("contact", frozenset({"wheel_slip"}), "contact response", "no contact response"),
            CandidateRule("geometry", frozenset({"wheel_slip"}), "geometry response", "no geometry response"),
        )

        reduction = reduce_events((ulog,), (gazebo,), calibration=self.calibration, candidate_rules=rules)

        self.assertEqual(reduction.decision, Decision.INSUFFICIENT_EVIDENCE)
        self.assertIn("tied", reduction.reason)
        self.assertIsNone(reduction.highest_prediction)

    def test_returns_insufficient_evidence_when_no_falsifiable_prediction_is_available(self):
        ulog, gazebo = self._events()

        reduction = reduce_events((ulog,), (gazebo,), calibration=self.calibration, candidate_rules=())

        self.assertEqual(reduction.decision, Decision.INSUFFICIENT_EVIDENCE)
        self.assertIn("no evidence-ranked", reduction.reason)
        self.assertIsNone(reduction.highest_prediction)

    def test_returns_only_the_highest_ranked_falsifiable_prediction_for_calibrated_dual_source_evidence(self):
        ulog, gazebo = self._events(kind="wheel_slip", value="high")
        rules = (
            CandidateRule("contact", frozenset({"wheel_slip"}), "contact response", "no contact response"),
            CandidateRule("unrelated", frozenset({"unseen"}), "unrelated response", "no unrelated response"),
        )

        reduction = reduce_events((ulog,), (gazebo,), calibration=self.calibration, candidate_rules=rules)

        self.assertEqual(reduction.decision, Decision.PASS)
        self.assertEqual(reduction.ranked_candidates[0].name, "contact")
        self.assertEqual(reduction.highest_prediction, "contact response")


if __name__ == "__main__":
    unittest.main()

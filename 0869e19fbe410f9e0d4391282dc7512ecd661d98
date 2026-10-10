"""Source-level regression contract for Phase 3 handoff inference release."""
from pathlib import Path
import unittest


SOURCE = (Path(__file__).resolve().parents[1] / "scripts" / "runway_vision_node.py").read_text()


class TestPhase3HandoffPauseContract(unittest.TestCase):
    def test_takeoff_handoff_latches_and_releases_engine(self):
        self.assertIn("def _handoff_status_callback", SOURCE)
        self.assertIn('status.get("px4_handoff_eligible") is True', SOURCE)
        self.assertIn('self._pause_phase3_inference("PX4 takeoff handoff complete")', SOURCE)
        self.assertIn("def _pause_phase3_inference", SOURCE)
        self.assertIn("self.phase3_paused_after_handoff = True", SOURCE)
        self.assertIn("self.engine = None", SOURCE)
        self.assertIn("gc.collect()", SOURCE)

    def test_callback_and_worker_cannot_keep_inferencing_after_handoff(self):
        self.assertIn("if self.phase3_paused_after_handoff or not self._should_process()", SOURCE)
        self.assertIn("if self.phase3_paused_after_handoff or self.engine is None", SOURCE)
        self.assertIn("with self.engine_lock:", SOURCE)
        self.assertIn("if self.phase3_paused_after_handoff:\n                continue\n\n            self._publish_control", SOURCE)


if __name__ == "__main__":
    unittest.main()

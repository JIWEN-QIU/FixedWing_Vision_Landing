import subprocess
import sys
import tempfile
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
CLI = ROOT / "scripts" / "native_sdf_recovery_run.py"
FIXTURE = ROOT / "scripts" / "fixtures" / "native_takeoff_automation_1.plan"


class NativeRecoveryCliContractTest(unittest.TestCase):
    def test_live_invocation_with_missing_required_observer_arguments_fails_before_creating_evidence(self):
        with tempfile.TemporaryDirectory() as directory:
            evidence = Path(directory) / "evidence"
            result = subprocess.run(
                [sys.executable, str(CLI), "--fixture", str(FIXTURE), "--evidence-dir", str(evidence), "--run-id", "unit", "--execute-live"],
                cwd=ROOT, text=True, capture_output=True, check=False,
            )
        self.assertEqual(result.returncode, 2)
        self.assertIn("--execute-live requires", result.stderr)
        self.assertFalse(evidence.exists())

    def test_cli_exposes_only_explicit_native_observer_and_mavlink_inputs(self):
        text = CLI.read_text(encoding="utf-8")
        self.assertIn("--gzserver", text)
        self.assertIn("--ros-api-plugin", text)
        self.assertIn("--launch-shim-dir", text)
        self.assertIn("LazyPymavlinkTransport", text)
        self.assertIn("_require_existing_applied_trace_publisher", text)
        self.assertIn('b"~/phase4/applied_sequence"', text)
        self.assertNotIn("roslaunch", text)
        self.assertNotIn("MANUAL_CONTROL", text)
        self.assertNotIn("set_param", text)


if __name__ == "__main__":
    unittest.main()

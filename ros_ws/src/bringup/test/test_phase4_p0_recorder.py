#!/usr/bin/env python3
"""Pure-unit coverage for the passive P4-0 recorder."""

import ast
import io
import json
import sys
from pathlib import Path
import unittest


SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPTS))
import phase4_p0_recorder as recorder


class Phase4P0RecorderTest(unittest.TestCase):
    def test_model_trace_is_flushed_and_gap_gate_is_fail_closed(self):
        gazebo, bridge = io.StringIO(), io.StringIO()
        capture = recorder.Capture("plane", gazebo, bridge)
        capture.observe_model(0.0, 1.0, 0.2, 0.35, 10.0)
        capture.observe_model(0.01, 1.0, 0.2, 0.34, 10.01)
        trace = [json.loads(line) for line in gazebo.getvalue().splitlines()]
        self.assertEqual(len(trace), 2)
        self.assertTrue(capture.summary("timeout")["gazebo_sampling_valid"])
        capture.observe_model(0.02, 1.0, 0.2, 0.33, 10.06)
        self.assertFalse(capture.summary("timeout")["gazebo_sampling_valid"])

    def test_bridge_is_correlation_only_and_records_handoff(self):
        capture = recorder.Capture("plane", io.StringIO(), io.StringIO())
        capture.observe_bridge({"px4_state": 4, "px4_handoff_eligible": True}, 3.0)
        self.assertTrue(capture.handoff_observed)
        self.assertEqual(capture.bridge.samples, 1)

    def test_async_writer_drains_before_capture_files_close(self):
        stream = io.StringIO()
        writer = recorder.AsyncJsonlWriter(stream)
        capture = recorder.Capture("plane", writer, io.StringIO())
        capture.observe_model(0.0, 1.0, 0.2, 0.35, 10.0)
        capture.observe_model(0.01, 1.0, 0.2, 0.34, 10.01)
        writer.close()
        self.assertEqual(2, len(stream.getvalue().splitlines()))

    def test_recorder_has_no_control_api(self):
        source = (SCRIPTS / "phase4_p0_recorder.py").read_text()
        tree = ast.parse(source)
        imported = {
            alias.name for node in ast.walk(tree) if isinstance(node, (ast.Import, ast.ImportFrom))
            for alias in node.names
        }
        self.assertFalse({"mavutil", "pymavlink"} & imported)
        attributes = {
            node.attr for node in ast.walk(tree) if isinstance(node, ast.Attribute)
        }
        self.assertFalse({"Publisher", "ServiceProxy", "set_param", "call"} & attributes)

    def test_recorder_uses_monotonic_wall_sleep_not_ros_sim_rate(self):
        source = (SCRIPTS / "phase4_p0_recorder.py").read_text()
        self.assertIn("sleep(0.01)", source)
        self.assertNotIn("rospy.Rate(", source)


if __name__ == "__main__":
    unittest.main()

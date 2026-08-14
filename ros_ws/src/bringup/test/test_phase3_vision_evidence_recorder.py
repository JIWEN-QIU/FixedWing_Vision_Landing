#!/usr/bin/env python3
"""Unit checks for the passive Phase 3 visual evidence recorder."""

import ast
import io
import json
import sys
from pathlib import Path
import unittest


SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPTS))
import phase3_vision_evidence_recorder as recorder


class Phase3VisionEvidenceRecorderTest(unittest.TestCase):
    def test_records_topic_payload_and_both_clocks(self):
        stream = io.StringIO()
        capture = recorder.Capture(stream)
        capture.observe("guidance_command", {"available": False, "availability_reason": "runway_state_not_fresh"}, 4.25, 12.5)
        event = json.loads(stream.getvalue())
        self.assertEqual("guidance_command", event["topic"])
        self.assertEqual(4.25, event["received_monotonic_sec"])
        self.assertEqual(12.5, event["ros_time_sec"])
        self.assertEqual("runway_state_not_fresh", event["value"]["availability_reason"])
        self.assertEqual(1, capture.summary()["event_counts"]["guidance_command"])

    def test_recorder_has_no_control_api(self):
        source = (SCRIPTS / "phase3_vision_evidence_recorder.py").read_text()
        tree = ast.parse(source)
        imported = {
            alias.name for node in ast.walk(tree) if isinstance(node, (ast.Import, ast.ImportFrom))
            for alias in node.names
        }
        self.assertFalse({"mavutil", "pymavlink", "gazebo_msgs"} & imported)
        attributes = {node.attr for node in ast.walk(tree) if isinstance(node, ast.Attribute)}
        self.assertFalse({"Publisher", "ServiceProxy", "set_param", "call"} & attributes)

    def test_parser_accepts_roslaunch_remapping_arguments(self):
        original = sys.argv
        try:
            sys.argv = ["recorder", "--output-root", "/tmp/evidence", "__name:=observer", "__log:=/tmp/node.log"]
            self.assertEqual(Path("/tmp/evidence"), recorder.parse_args().output_root)
        finally:
            sys.argv = original


if __name__ == "__main__":
    unittest.main()

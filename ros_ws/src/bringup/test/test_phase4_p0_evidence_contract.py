#!/usr/bin/env python3
"""Unit tests for the P4-0A read-only fixture/evidence contract."""

import ast
import sys
import math
from pathlib import Path
import unittest


SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPTS))
import phase4_p0_evidence_contract as contract


def valid_manifest():
    return {
        "run_id": "p4-0-test",
        "px4_sha": "abc",
        "ros_sha": "def",
        "airframe": "22000_gazebo-classic_phase3_steerable_plane",
        "model": "phase3_steerable_plane",
        "sdf_digest": "digest",
        "parameter_dump": "parameters.txt",
        "mission_digest": "mission",
        "phase3_oracle_digest": "oracle",
        "bridge_status_trace": "bridge.jsonl",
        "ulog": "flight.ulg",
        "gazebo_trace": "trace.jsonl",
        "time_calibration": {"anchor_count": 3},
        "classification_version": 1,
        "fixture": dict(contract.FIXTURE_LAUNCH),
        "bounce_signature": dict(contract.FROZEN_BOUNCE_SIGNATURE),
    }


class Phase4P0EvidenceContractTest(unittest.TestCase):
    def test_exact_fixture_and_sampling_gate_are_frozen(self):
        self.assertEqual(contract.FIXTURE_LAUNCH["spawn_yaw_rad"], 0.35)
        self.assertEqual(contract.REQUIRED_SAMPLE_HZ, 50)
        self.assertEqual(contract.MAX_SAMPLE_GAP_MS, 40)
        self.assertEqual(contract.MIN_CALIBRATION_ANCHORS, 3)
        self.assertEqual(contract.FROZEN_BOUNCE_SIGNATURE["coordinate_frame"], "gazebo_world_x")

    def test_complete_manifest_is_accepted(self):
        contract.validate_manifest(valid_manifest())

    def test_wrong_fixture_or_missing_calibration_fails_closed(self):
        manifest = valid_manifest()
        manifest["fixture"]["spawn_yaw_rad"] = 0.0
        with self.assertRaisesRegex(ValueError, "exact non-zero-yaw"):
            contract.validate_manifest(manifest)
        manifest = valid_manifest()
        manifest["time_calibration"]["anchor_count"] = 2
        with self.assertRaisesRegex(ValueError, "three same-message"):
            contract.validate_manifest(manifest)

    def test_non_finite_bounce_threshold_fails_closed(self):
        manifest = valid_manifest()
        manifest["bounce_signature"]["observation_window_s"] = math.nan
        with self.assertRaisesRegex(ValueError, "finite positive"):
            contract.validate_manifest(manifest)

    def test_changed_bounce_signature_fails_closed(self):
        manifest = valid_manifest()
        manifest["bounce_signature"]["min_forward_displacement_m"] = 0.4
        with self.assertRaisesRegex(ValueError, "frozen bounce signature"):
            contract.validate_manifest(manifest)

    def test_contract_has_no_control_dependencies(self):
        source = (SCRIPTS / "phase4_p0_evidence_contract.py").read_text()
        tree = ast.parse(source)
        imported = {
            alias.name
            for node in ast.walk(tree)
            if isinstance(node, (ast.Import, ast.ImportFrom))
            for alias in node.names
        }
        self.assertFalse({"rospy", "mavutil", "pymavlink"} & imported)
        called = {
            node.func.id
            for node in ast.walk(tree)
            if isinstance(node, ast.Call) and isinstance(node.func, ast.Name)
        }
        self.assertFalse({"Publisher", "ServiceProxy", "set_param"} & called)


if __name__ == "__main__":
    unittest.main()

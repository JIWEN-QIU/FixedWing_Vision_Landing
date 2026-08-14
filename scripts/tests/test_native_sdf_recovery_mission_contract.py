import copy
import json
import unittest
from pathlib import Path

from scripts.native_sdf_recovery.mission import (
    canonicalize_mission_items,
    expand_qgc_plan,
    load_fixture,
    load_manifest,
    validate_mission_geometry,
    verify_readback,
    verify_source_identity,
)


ROOT = Path(__file__).resolve().parents[2]
FIXTURES = ROOT / "scripts" / "fixtures"
PLAN_PATH = FIXTURES / "native_takeoff_automation_1.plan"
MISSION_PATH = FIXTURES / "native_takeoff_automation_1.mission.json"
MANIFEST_PATH = FIXTURES / "native_takeoff_automation_1.manifest.json"


class NativeSdfRecoveryMissionContractTest(unittest.TestCase):
    def setUp(self):
        self.fixture = load_fixture(MISSION_PATH)
        self.manifest = load_manifest(MANIFEST_PATH)
        with PLAN_PATH.open(encoding="utf-8") as source:
            self.plan = json.load(source)

    def test_source_identity_accepts_the_frozen_qgc_plan(self):
        self.assertTrue(verify_source_identity(PLAN_PATH, self.manifest))

    def test_qgc_expansion_returns_the_reviewed_five_command_fixture(self):
        self.assertEqual(expand_qgc_plan(self.plan, self.fixture), self.fixture["items"])

    def test_frozen_fixture_geometry_is_accepted_before_arm(self):
        self.assertTrue(validate_mission_geometry(self.fixture, self.manifest))

    def test_geometry_rejects_a_takeoff_coordinate_equal_to_launch(self):
        invalid_fixture = copy.deepcopy(self.fixture)
        launch = self.manifest["geometry"]["launch"]
        invalid_fixture["items"][0]["latitude_deg"] = launch["latitude_deg"]
        invalid_fixture["items"][0]["longitude_deg"] = launch["longitude_deg"]
        with self.assertRaisesRegex(ValueError, "mission_geometry_invalid"):
            validate_mission_geometry(invalid_fixture, self.manifest)

    def test_geometry_rejects_a_takeoff_coordinate_equal_to_the_first_waypoint(self):
        invalid_fixture = copy.deepcopy(self.fixture)
        invalid_fixture["items"][0]["latitude_deg"] = invalid_fixture["items"][1]["latitude_deg"]
        invalid_fixture["items"][0]["longitude_deg"] = invalid_fixture["items"][1]["longitude_deg"]
        with self.assertRaisesRegex(ValueError, "mission_geometry_invalid"):
            validate_mission_geometry(invalid_fixture, self.manifest)

    def test_readback_accepts_only_the_frozen_expected_tuples(self):
        self.assertTrue(verify_readback(self.manifest["expected_readback_tuples"], self.manifest))

    def test_readback_rejects_a_single_changed_float_bit_pattern(self):
        mismatched_readback = copy.deepcopy(self.manifest["expected_readback_tuples"])
        mismatched_readback[1]["param4_bits"] = "7fc00001"
        with self.assertRaisesRegex(ValueError, "mission_identity_mismatch"):
            verify_readback(mismatched_readback, self.manifest)

    def test_upload_canonicalization_uses_the_frozen_tuple_hash(self):
        self.assertEqual(
            canonicalize_mission_items(self.manifest["upload_tuples"], self.manifest),
            self.manifest["upload_wire_sha256"],
        )


if __name__ == "__main__":
    unittest.main()

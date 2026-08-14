import copy
import hashlib
import json
import math
import struct
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
FIXTURES = ROOT / "scripts" / "fixtures"
PLAN_PATH = FIXTURES / "native_takeoff_automation_1.plan"
MISSION_PATH = FIXTURES / "native_takeoff_automation_1.mission.json"
MANIFEST_PATH = FIXTURES / "native_takeoff_automation_1.manifest.json"
SCHEMA_PATH = FIXTURES / "native_sdf_recovery_evidence.schema.json"
SOURCE_SHA256 = "1688e9b6f503bef3a61d63c66d555f6683af22ffcd40e080613ff0131eca3229"
COMMANDS = [22, 16, 189, 31, 21]
WIRE_FIELDS = [
    "mission_type", "seq", "frame", "command", "current", "autocontinue",
    "param1_bits", "param2_bits", "param3_bits", "param4_bits", "x", "y", "z_bits",
]


def load_json(path):
    with path.open(encoding="utf-8") as source:
        return json.load(source)


def validate_expanded_fixture_identity(manifest):
    expected = manifest.get("expanded_fixture_sha256")
    if not isinstance(expected, str):
        raise ValueError("expanded_fixture_identity_missing")
    actual = hashlib.sha256(MISSION_PATH.read_bytes()).hexdigest()
    if actual != expected:
        raise ValueError("expanded_fixture_identity_mismatch")


def horizontal_distance_m(left, right):
    radius_m = 6_371_000.0
    latitude_1, longitude_1 = map(math.radians, left)
    latitude_2, longitude_2 = map(math.radians, right)
    half_latitude = math.sin((latitude_2 - latitude_1) / 2.0)
    half_longitude = math.sin((longitude_2 - longitude_1) / 2.0)
    haversine = half_latitude**2 + math.cos(latitude_1) * math.cos(latitude_2) * half_longitude**2
    return 2.0 * radius_m * math.atan2(math.sqrt(haversine), math.sqrt(1.0 - haversine))


class NativeSdfRecoveryFixtureTest(unittest.TestCase):
    def setUp(self):
        self.mission = load_json(MISSION_PATH)
        self.manifest = load_json(MANIFEST_PATH)

    def test_source_plan_matches_the_frozen_sha256_identity(self):
        self.assertEqual(hashlib.sha256(PLAN_PATH.read_bytes()).hexdigest(), SOURCE_SHA256)

    def test_offline_expansion_contains_the_exact_five_command_sequence(self):
        self.assertEqual([item["command"] for item in self.mission["items"]], COMMANDS)

    def test_manifest_records_the_exact_five_command_signature(self):
        self.assertEqual(self.manifest["expanded_commands"], COMMANDS)

    def test_manifest_upload_tuples_are_in_sequence_order(self):
        self.assertEqual([item["seq"] for item in self.manifest["upload_tuples"]], list(range(5)))

    def test_manifest_serialization_hash_matches_the_frozen_upload_tuples(self):
        self.assertEqual(self._wire_sha256(self.manifest["upload_tuples"]), self.manifest["upload_wire_sha256"])

    def test_manifest_serialization_hash_matches_the_frozen_readback_tuples(self):
        self.assertEqual(self._wire_sha256(self.manifest["expected_readback_tuples"]), self.manifest["expected_readback_sha256"])

    def _wire_sha256(self, tuples):
        tuple_format = ">" + self.manifest["serialization"]["tuple_format"]
        payload = b"".join(
            struct.pack(
                tuple_format,
                item["mission_type"], item["seq"], item["frame"], item["command"],
                item["current"], item["autocontinue"],
                *[int(item[field], 16) for field in ("param1_bits", "param2_bits", "param3_bits", "param4_bits")],
                item["x"], item["y"], int(item["z_bits"], 16),
            )
            for item in tuples
        )
        return hashlib.sha256(payload).hexdigest()

    def test_expanded_fixture_digest_is_a_frozen_identity(self):
        self.assertEqual(
            hashlib.sha256(MISSION_PATH.read_bytes()).hexdigest(),
            self.manifest["expanded_fixture_sha256"],
        )

    def test_normalization_account_covers_every_wire_field(self):
        identity = self.manifest["upload_to_readback_identity"]
        self.assertEqual(identity["field_order"], WIRE_FIELDS)
        self.assertEqual(set(identity["field_rules"]), set(WIRE_FIELDS))
        self.assertTrue(identity["source_rule_references"])

    def test_missing_or_changed_expanded_fixture_identity_is_rejected(self):
        missing_identity = copy.deepcopy(self.manifest)
        del missing_identity["expanded_fixture_sha256"]
        with self.assertRaisesRegex(ValueError, "expanded_fixture_identity_missing"):
            validate_expanded_fixture_identity(missing_identity)

        changed_identity = copy.deepcopy(self.manifest)
        changed_identity["expanded_fixture_sha256"] = "0" * 64
        with self.assertRaisesRegex(ValueError, "expanded_fixture_identity_mismatch"):
            validate_expanded_fixture_identity(changed_identity)

    def test_readback_is_not_upload_identity_when_px4_normalizes_it(self):
        self.assertNotEqual(self.manifest["expected_readback_tuples"], self.manifest["upload_tuples"])
        self.assertEqual(
            [(entry["seq"], entry["field"]) for entry in self.manifest["readback_transformations"]],
            [(0, "frame"), (0, "param1_bits"), (1, "frame"), (3, "frame"), (4, "frame")],
        )

    def test_takeoff_target_is_at_least_one_meter_from_launch(self):
        launch = self.manifest["geometry"]["launch"]
        takeoff = self.mission["items"][0]
        self.assertGreaterEqual(
            horizontal_distance_m(
                (launch["latitude_deg"], launch["longitude_deg"]),
                (takeoff["latitude_deg"], takeoff["longitude_deg"]),
            ),
            self.manifest["geometry"]["minimum_horizontal_separation_m"],
        )

    def test_takeoff_target_is_at_least_one_meter_from_the_first_waypoint(self):
        takeoff, waypoint = self.mission["items"][:2]
        self.assertGreaterEqual(
            horizontal_distance_m(
                (takeoff["latitude_deg"], takeoff["longitude_deg"]),
                (waypoint["latitude_deg"], waypoint["longitude_deg"]),
            ),
            self.manifest["geometry"]["minimum_horizontal_separation_m"],
        )

    def test_evidence_schema_requires_a_terminal_verdict_and_mission_identity(self):
        schema = load_json(SCHEMA_PATH)
        self.assertEqual(
            schema["required"],
            ["schema_version", "run_id", "terminal_verdict", "mission_identity", "artifacts", "sealed_at"],
        )


if __name__ == "__main__":
    unittest.main()

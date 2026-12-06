"""Regression checks for the isolated Phase 2 observation-to-guidance graph."""

from __future__ import annotations

from pathlib import Path
import hashlib
import subprocess
import sys
import unittest
import xml.etree.ElementTree as ET


REPOSITORY_ROOT = Path(__file__).resolve().parents[1]
PHASE2_LAUNCH = REPOSITORY_ROOT / "ros_ws/src/bringup/launch/phase2_takeoff_heading_guidance.launch"
MANIFEST_VALIDATOR = REPOSITORY_ROOT / "scripts/validate_phase1_manifest.py"
PHASE1_MANIFEST = REPOSITORY_ROOT / "configs/phase1_baseline_manifest.yaml"
PHASE2_RUNTIME_ARTIFACTS = (
    REPOSITORY_ROOT / "ros_ws/src/runway_state_estimator/scripts/runway_state.py",
    REPOSITORY_ROOT / "ros_ws/src/runway_state_estimator/scripts/runway_state_estimation.py",
    REPOSITORY_ROOT / "ros_ws/src/fixedwing_visual_guidance/scripts/takeoff_heading_guidance.py",
    REPOSITORY_ROOT / "ros_ws/src/fixedwing_visual_guidance/scripts/takeoff_heading_guidance_node.py",
    PHASE2_LAUNCH,
)
SEMANTIC_TEST_SUITES = (
    REPOSITORY_ROOT / "ros_ws/src/runway_state_estimator/tests",
    REPOSITORY_ROOT / "ros_ws/src/fixedwing_visual_guidance/tests",
)


class Phase2ContractAndSeparationTest(unittest.TestCase):
    def test_accepted_phase1_manifest_record_and_validator_remain_available(self):
        # The Phase 1 manifest is frozen evidence. The active PX4 checkout may
        # advance to later phases, so do not run its live-checkout validator here.
        manifest = PHASE1_MANIFEST.read_bytes()
        self.assertEqual(
            hashlib.sha256(manifest).hexdigest(),
            "5e8760c3896ae3f9f2c2dc71a560deb75637970d5ec820c62a39f8eab4b0da82",
        )
        self.assertIn(b"commit: 905f6bef788537fabbd870878cf512b2a68add57", manifest)
        self.assertIn(b"remote: https://github.com/PX4/PX4-Autopilot.git", manifest)
        result = subprocess.run(
            [sys.executable, str(MANIFEST_VALIDATOR), "--help"],
            cwd=REPOSITORY_ROOT,
            capture_output=True,
            text=True,
        )
        self.assertEqual(0, result.returncode, msg=result.stdout + result.stderr)

    def test_g001_and_g002_semantic_test_suites_remain_runnable(self):
        for suite_directory in SEMANTIC_TEST_SUITES:
            result = subprocess.run(
                [sys.executable, "-m", "unittest", "discover", "-s", "tests", "-p", "test_*.py"],
                cwd=suite_directory.parent,
                capture_output=True,
                text=True,
            )
            self.assertEqual(
                0,
                result.returncode,
                msg=(
                    f"{suite_directory} is no longer runnable:\n"
                    f"stdout:\n{result.stdout}\nstderr:\n{result.stderr}"
                ),
            )

    def test_phase2_launch_wires_namespaced_state_to_guidance(self):
        root = ET.parse(PHASE2_LAUNCH).getroot()
        phase2_group = next(group for group in root.findall("group") if group.get("ns") == "phase2")
        state_node = phase2_group.find("node[@name='runway_state_estimation']")
        guidance_node = phase2_group.find("node[@name='takeoff_heading_guidance']")

        self.assertIsNotNone(state_node)
        self.assertIsNotNone(guidance_node)
        self.assertEqual(
            "/phase2/runway_state_estimation/state",
            guidance_node.find("param[@name='runway_state_topic']").get("value"),
        )
        vision_includes = root.findall("include")
        self.assertEqual(1, len(vision_includes))
        self.assertEqual("$(arg start_vision)", vision_includes[0].get("if"))

    def test_phase2_launch_reuses_existing_vision_by_default(self):
        root = ET.parse(PHASE2_LAUNCH).getroot()
        start_vision = root.find("arg[@name='start_vision']")
        self.assertIsNotNone(start_vision)
        self.assertEqual("false", start_vision.get("default"))

    def test_phase2_runtime_artifacts_do_not_bind_phase1_or_vehicle_systems(self):
        forbidden_bindings = (
            "steer_cmd",
            "runway_ground_motion_assist",
            "gazebo",
            "px4",
            "mavros",
        )
        for artifact in PHASE2_RUNTIME_ARTIFACTS:
            content = artifact.read_text(encoding="utf-8").lower()
            for binding in forbidden_bindings:
                self.assertNotIn(binding, content, msg=f"{artifact} binds {binding}")

    def test_guidance_command_remains_image_relative_degrees_and_defers_phase3_selection(self):
        guidance_scripts = REPOSITORY_ROOT / "ros_ws/src/fixedwing_visual_guidance/scripts"
        sys.path.insert(0, str(guidance_scripts))
        try:
            from takeoff_heading_guidance import HEADING_UNITS, TARGET, build_guidance
        finally:
            sys.path.pop(0)

        command = build_guidance(
            {
                "schema_version": 2,
                "heading_error_deg": 3.0,
                "lateral_error_runway_half_width": None,
                "heading_units": "degrees",
                "positive_heading_convention": "runway_direction_right_of_image_center",
                "positive_lateral_convention": "runway_center_right_of_image_center",
                "quality": 0.8,
                "source": "vanishing_point",
                "freshness": "fresh",
                "stability": "stable",
                "lateral_stability": "unknown",
                "valid": True,
                "validity_reason": "ok",
                "lateral_edge_risk": "none",
            }
        )
        contract = (
            REPOSITORY_ROOT / "docs/phase2_takeoff_heading_guidance_contract.md"
        ).read_text(encoding="utf-8")

        self.assertEqual("degrees", HEADING_UNITS)
        self.assertEqual("degrees", command.correction_units)
        self.assertEqual(3.0, command.heading_error_deg)
        self.assertEqual("reduce_runway_heading_error_to_zero", TARGET)
        self.assertIn("`GuidanceCommand` is a **Phase 3 input**", contract)
        self.assertIn("## Deliberately not selected", contract)

    def test_phase2_node_names_do_not_collide_with_phase1_controller_or_adapter(self):
        phase2_root = ET.parse(PHASE2_LAUNCH).getroot()
        phase2_group = next(group for group in phase2_root.findall("group") if group.get("ns") == "phase2")
        phase2_node_names = {node.get("name") for node in phase2_group.findall("node")}

        baseline_launches = (
            REPOSITORY_ROOT / "ros_ws/src/fixedwing_visual_guidance/launch/takeoff_heading_baseline.launch",
            REPOSITORY_ROOT / "ros_ws/src/fixedwing_sim/launch/gazebo_adapter.launch",
        )
        phase1_node_names = {
            node.get("name")
            for launch in baseline_launches
            for node in ET.parse(launch).getroot().findall("node")
        }

        self.assertTrue({"runway_clean_controller", "runway_ground_motion_assist"} <= phase1_node_names)
        self.assertTrue(phase2_node_names.isdisjoint(phase1_node_names))


if __name__ == "__main__":
    unittest.main()

#!/usr/bin/env python3
"""Static isolation guards for the Phase 3-only SITL bringup."""

from pathlib import Path
import os
import re
import subprocess
import sys
import unittest
import xml.etree.ElementTree as ET
import importlib.util
from unittest import mock


ROOT = Path(__file__).resolve().parents[1]
LAUNCH = ROOT / "ros_ws/src/bringup/launch/phase3_ground_alignment_sitl.launch"
LAUNCH_PHASE2 = ROOT / "ros_ws/src/bringup/launch/phase2_takeoff_heading_guidance.launch"
BRIDGE = ROOT / "ros_ws/src/px4_interface/launch/phase3_ground_alignment_bridge.launch"
STARTER = ROOT / "ros_ws/src/bringup/scripts/start_phase3_ground_alignment_sitl.sh"
STARTER_RELAY = ROOT / "ros_ws/src/bringup/scripts/start_phase3_ground_alignment_sitl.py"
ROS1_WRAPPER = ROOT / "PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_run_phase3_ros1.sh"
SITL_TARGETS = ROOT / "PX4-Autopilot/src/modules/simulation/simulator_mavlink/sitl_targets_gazebo-classic.cmake"
MODEL = ROOT / "PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/phase3_steerable_plane/phase3_steerable_plane.sdf"
MODEL_JINJA = MODEL.with_suffix(".sdf.jinja")
MODEL_LAST_GENERATED = MODEL.with_suffix(".sdf.last_generated")
BASELINE_WORLD = ROOT / "ros_ws/src/fixedwing_sim/worlds/grass_runway_3m.world"
PHASE3_WORLD = ROOT / "ros_ws/src/fixedwing_sim/worlds/phase3_grass_runway_3m.world"
PHASE3_AIRFRAME = ROOT / "PX4-Autopilot/ROMFS/px4fmu_common/init.d-posix/airframes/22000_gazebo-classic_phase3_steerable_plane"
PHASE3_ACCEPTANCE_DOC = ROOT / "docs/phase3_nonzero_yaw_sitl_acceptance.md"
ORACLE = ROOT / "ros_ws/src/bringup/scripts/phase3_alignment_oracle.py"
PHASE3_VISION_LAUNCHER = ROOT / "ros_ws/src/bringup/scripts/phase3_runway_vision_launcher.py"


def load_oracle_module():
    spec = importlib.util.spec_from_file_location("phase3_alignment_oracle", ORACLE)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


class Phase3SitlWiringTest(unittest.TestCase):
    def test_launch_has_one_vision_phase2_owner_and_one_bridge(self):
        root = ET.parse(LAUNCH).getroot()
        args = {item.attrib["name"]: item.attrib.get("default") for item in root.findall("arg")}
        params = {item.attrib["name"]: item.attrib.get("value") for item in root.findall("param")}
        self.assertEqual(params["/use_sim_time"], "true")
        includes = root.findall("include")
        files = [item.attrib["file"] for item in includes]
        self.assertEqual(files.count("$(find runway_vision)/launch/vision.launch"), 0)
        self.assertEqual(files.count("$(find bringup)/launch/phase2_takeoff_heading_guidance.launch"), 1)
        self.assertEqual(files.count("$(find px4_interface)/launch/phase3_ground_alignment_bridge.launch"), 1)
        bridge = next(item for item in includes if "phase3_ground_alignment_bridge" in item.attrib["file"])
        bridge_args = {arg.attrib["name"]: arg.attrib["value"] for arg in bridge.findall("arg")}
        self.assertEqual(bridge_args["request_tx_enabled"], "true")
        vision = next(item for item in root.findall("node") if item.attrib["name"] == "runway_vision")
        self.assertEqual(vision.attrib["pkg"], "bringup")
        self.assertEqual(vision.attrib["type"], "phase3_runway_vision_launcher.py")
        self.assertEqual(vision.attrib["launch-prefix"], "taskset -c 3-7")
        self.assertEqual(
            [(env.attrib["name"], env.attrib["value"]) for env in vision.findall("env")],
            [("PHASE3_TORCH_NUM_THREADS", "$(arg phase3_torch_num_threads)"), ("PHASE3_TORCH_INTEROP_THREADS", "1")],
        )
        self.assertEqual(args["phase3_torch_num_threads"], "3")
        self.assertEqual(args["phase3_observation_max_age_sec"], "0.75")
        phase2 = next(item for item in includes if "phase2_takeoff_heading_guidance" in item.attrib["file"])
        self.assertEqual(
            [(arg.attrib["name"], arg.attrib["value"]) for arg in phase2.findall("arg")],
            [
                ("start_vision", "false"),
                ("observation_age_topic", "/runway_vision/pipeline_latency_ms"),
                ("observation_max_age_sec", "$(arg phase3_observation_max_age_sec)"),
            ],
        )
        phase2_root = ET.parse(LAUNCH_PHASE2).getroot()
        phase2_args = {item.attrib["name"]: item.attrib.get("default") for item in phase2_root.findall("arg")}
        self.assertEqual(phase2_args["observation_age_topic"], "/runway_vision/image_age_ms")
        self.assertEqual(phase2_args["observation_max_age_sec"], "0.5")
        node = next(item for item in root.findall("node") if item.attrib["name"] == "phase3_px4_sitl")
        self.assertIsNotNone(node)
        self.assertEqual(node.attrib["type"], "start_phase3_ground_alignment_sitl.py")
        self.assertEqual(node.attrib["launch-prefix"], "taskset -c 0-2")
        self.assertIn('with_suffix(".sh")', STARTER_RELAY.read_text())

    def test_phase3_cpu_affinity_isolated_without_touching_phase1_default(self):
        vision = ROOT / "ros_ws/src/runway_vision/launch/vision.launch"
        self.assertNotIn("launch_prefix", vision.read_text())
        launcher = PHASE3_VISION_LAUNCHER.read_text()
        self.assertIn("torch.set_num_threads", launcher)
        self.assertIn("torch.set_num_interop_threads", launcher)
        self.assertIn("roslib.packages.find_node(", launcher)
        self.assertIn('"runway_vision", "runway_vision_node.py"', launcher)
        self.assertIn('path.parent.name == "runway_vision"', launcher)
        self.assertIn('path.parent.name == "scripts"', launcher)
        self.assertIn("expected one installed runway_vision_node.py", launcher)
        self.assertNotIn("RosPack().get_path", launcher)
        self.assertTrue((ROOT / "ros_ws/install/lib/runway_vision/runway_vision_node.py").is_file())
        environment = os.environ.copy()
        environment["ROS_PACKAGE_PATH"] = f"{ROOT}/ros_ws/install/share:/opt/ros/noetic/share"
        environment["CMAKE_PREFIX_PATH"] = f"{ROOT}/ros_ws/install:/opt/ros/noetic"
        result = subprocess.run(
            [
                "/usr/bin/python3",
                "-c",
                "import roslib.packages; print(roslib.packages.find_node('runway_vision', 'runway_vision_node.py')[0])",
            ],
            text=True,
            capture_output=True,
            env=environment,
        )
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(
            result.stdout.strip(),
            str(ROOT / "ros_ws/install/lib/runway_vision/runway_vision_node.py"),
        )

    def test_launcher_relay_splits_roslaunch_packed_args(self):
        text = STARTER_RELAY.read_text()
        self.assertIn("import shlex", text)
        self.assertIn("for item in shlex.split(argument)", text)
        self.assertIn('if ":=" not in item', text)
        result = subprocess.run(
            ["python3", str(STARTER_RELAY), "--check", "__name:=phase3_px4_sitl"],
            cwd=ROOT,
            text=True,
            capture_output=True,
        )
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_isolated_launch_and_bridge_have_no_baseline_or_prohibited_control_path(self):
        launch_text = re.sub(r"<!--.*?-->", "", LAUNCH.read_text() + "\n" + BRIDGE.read_text(), flags=re.DOTALL)
        starter_text = "\n".join(
            line for line in STARTER.read_text().splitlines() if not line.lstrip().startswith("#")
        )
        text = launch_text + "\n" + starter_text
        forbidden = ("align_baseline.launch", "gazebo_adapter.launch", "runway_ground_motion_assist", "mavros", "MANUAL_CONTROL", "Offboard", "RC override", "ground_truth")
        for token in forbidden:
            self.assertNotIn(token, text, token)
        self.assertIn("/phase2/takeoff_heading_guidance/guidance_command", BRIDGE.read_text())
        bridge_text = BRIDGE.read_text()
        self.assertIn("udp://127.0.0.1:14580", bridge_text)
        self.assertIn("udp://127.0.0.1:14540", bridge_text)

    def test_bridge_leaves_normal_gcs_liveness_to_qgc_by_default(self):
        root = ET.parse(BRIDGE).getroot()
        args = {item.attrib["name"]: item.attrib.get("default") for item in root.findall("arg")}
        self.assertEqual(args["enable_gcs_heartbeat"], "false")
        node = root.find("node")
        self.assertIsNotNone(node)
        params = {item.attrib["name"]: item.attrib.get("value") for item in node.findall("param")}
        self.assertEqual(params["enable_gcs_heartbeat"], "$(arg enable_gcs_heartbeat)")

    def test_launcher_uses_the_phase3_model_and_mavlink_development_build(self):
        text = STARTER.read_text()
        self.assertIn("px4_sitl_mavlink-dev", text)
        self.assertIn("gazebo-classic_phase3_steerable_plane_ros1", text)
        self.assertIn("22000_gazebo-classic_phase3_steerable_plane", text)
        self.assertIn("phase3_grass_runway_3m.world", text)
        result = subprocess.run([str(STARTER), "--check"], cwd=ROOT, text=True, capture_output=True)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("prerequisites are valid", result.stdout)

    def test_launcher_exposes_the_configured_default_pose_and_validated_override(self):
        text = STARTER.read_text()
        launch = ET.parse(LAUNCH).getroot()
        args = {item.attrib["name"]: item.attrib.get("default") for item in launch.findall("arg")}
        node = next(item for item in launch.findall("node") if item.attrib["name"] == "phase3_px4_sitl")
        self.assertEqual(
            {name: args[name] for name in ("spawn_x", "spawn_y", "spawn_z", "spawn_yaw_rad")},
            {"spawn_x": "0.0", "spawn_y": "1.0", "spawn_z": "0.2", "spawn_yaw_rad": "-0.7853981633974483"},
        )
        self.assertIsNotNone(node)
        self.assertIn("--spawn-x $(arg spawn_x)", node.attrib["args"])
        self.assertIn("--spawn-y $(arg spawn_y)", node.attrib["args"])
        self.assertIn("--spawn-z $(arg spawn_z)", node.attrib["args"])
        self.assertIn("--spawn-yaw-rad $(arg spawn_yaw_rad)", node.attrib["args"])
        self.assertIn('export PHASE3_GROUND_SPAWN_X="$spawn_x"', text)
        self.assertIn('export PHASE3_GROUND_SPAWN_Y="$spawn_y"', text)
        self.assertIn('export PHASE3_GROUND_SPAWN_Z="$spawn_z"', text)
        self.assertIn('export PHASE3_GROUND_SPAWN_YAW_RAD="$spawn_yaw_rad"', text)
        self.assertIn("spawn pose values must be finite decimal numbers", text)
        invalid = subprocess.run([str(STARTER), "--check", "--spawn-z", "nan"], cwd=ROOT,
                                 text=True, capture_output=True)
        self.assertEqual(invalid.returncode, 2)
        self.assertIn("finite decimal numbers", invalid.stderr)

    def test_phase3_airframe_sets_px4_owned_takeoff_alignment_entry_values(self):
        text = PHASE3_AIRFRAME.read_text()
        self.assertIn(". ${R}etc/init.d-posix/airframes/1030_gazebo-classic_plane", text)
        self.assertIn("param set-default PWM_MAIN_FUNC10 440", text)
        for parameter in ("RWTO_TKOFF", "FW_W_EN", "G3_ALIGN_EN"):
            self.assertRegex(text, rf"(?m)^param set {parameter} 1$")

    def test_launcher_exports_the_absolute_phase3_world_override(self):
        text = STARTER.read_text()
        self.assertRegex(
            text,
            r'world="\$project_root/ros_ws/src/fixedwing_sim/worlds/phase3_grass_runway_3m\.world"',
        )
        self.assertIn('export PX4_SITL_WORLD="$world"', text)

    def test_phase3_world_keeps_baseline_geometry_but_uses_its_own_ground_solver(self):
        baseline_text = BASELINE_WORLD.read_text()
        phase3_text = PHASE3_WORLD.read_text()
        self.assertNotIn("gazebo_ros_api_plugin", baseline_text)
        self.assertNotIn("gazebo_ros_api_plugin", phase3_text)
        self.assertIn("<iters>10</iters>", baseline_text)
        self.assertIn("<sor>1.3</sor>", baseline_text)
        self.assertIn("<iters>50</iters>", phase3_text)
        self.assertIn("<sor>1.0</sor>", phase3_text)
        self.assertEqual(
            phase3_text.replace("<iters>50</iters>", "<iters>10</iters>")
            .replace("<sor>1.0</sor>", "<sor>1.3</sor>")
            .replace(
                "          <!-- Isolated Phase 3 ground-contact solver.  Keep the Phase 1 world\n"
                "               unchanged; steerable multi-link gear needs the same 50/1.0\n"
                "               ODE settings used by PX4's higher-stability vehicle worlds. -->\n",
                "",
            ),
            baseline_text,
        )

    def test_launcher_preserves_the_gazebo_camera_plugin_search_path(self):
        text = STARTER.read_text()
        self.assertIn('gazebo_classic_plugin_dir="/usr/lib/x86_64-linux-gnu/gazebo-11/plugins"', text)
        self.assertIn('export LD_LIBRARY_PATH="$gazebo_classic_plugin_dir${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"', text)
        self.assertNotIn("gazebo_ros_api_plugin", text)

    def test_phase3_ros1_wrapper_injects_the_system_plugin_and_preserves_paths(self):
        text = ROS1_WRAPPER.read_text()
        self.assertIn("set -eo pipefail", text)
        self.assertNotIn("set -euo pipefail", text)
        self.assertNotIn('source "$script_dir/sitl_run.sh" "$@"', text)
        self.assertIn('command gzserver -s libgazebo_ros_api_plugin.so "$@"', text)
        self.assertIn("grep -qx '/gazebo/spawn_sdf_model'", text)
        self.assertIn('rosservice call /gazebo/get_world_properties', text)
        self.assertIn('grep -Fqx "  - $model_name"', text)
        self.assertIn('rosrun gazebo_ros spawn_model -sdf -file "$model_file"', text)
        self.assertNotIn('spawn_model -sdf -file "$model_file" -model "$model_name" -x 1.01 -y 0.98 -z 0.83 >/dev/null 2>&1 || true', text)
        self.assertIn('echo "Phase 3 model spawn command failed: $model_name" >&2', text)
        self.assertIn('echo "An instance of Gazebo is not running."', text)
        self.assertIn("return 1", text)
        self.assertIn('phase3_ground_spawn_x="${PHASE3_GROUND_SPAWN_X:-0.0}"', text)
        self.assertIn('phase3_ground_spawn_y="${PHASE3_GROUND_SPAWN_Y:-1.0}"', text)
        self.assertIn('phase3_ground_spawn_z="${PHASE3_GROUND_SPAWN_Z:-0.2}"', text)
        self.assertIn('phase3_ground_spawn_yaw_rad="${PHASE3_GROUND_SPAWN_YAW_RAD:--0.7853981633974483}"', text)
        self.assertIn('-x "$phase3_ground_spawn_x"', text)
        self.assertIn('-y "$phase3_ground_spawn_y"', text)
        self.assertIn('-z "$phase3_ground_spawn_z"', text)
        self.assertIn('-Y "$phase3_ground_spawn_yaw_rad"', text)
        self.assertIn('export PX4_SIM_MODEL="gazebo-classic_${model}"', text)
        self.assertIn('ros_plugin_dir="${GAZEBO_ROS_PLUGIN_DIR:-/opt/ros/noetic/lib}"', text)
        self.assertIn('export GAZEBO_PLUGIN_PATH="${ros_plugin_dir}${GAZEBO_PLUGIN_PATH:+:${GAZEBO_PLUGIN_PATH}}"', text)
        self.assertIn('gazebo-classic_phase3_steerable_plane_ros1', SITL_TARGETS.read_text())

    def test_phase3_model_is_the_only_new_camera_source_and_keeps_wheel_joint(self):
        for path in (MODEL, MODEL_JINJA):
            text = path.read_text()
            self.assertIn("front_camera_controller", text)
            self.assertIn("/front_camera/image_raw", text)
            self.assertIn("front_steer_joint", text)
            self.assertIn("<input_index>9</input_index>", text)
            self.assertNotIn("<child>front_steer_link</child><pose>", text)

    def test_phase3_ground_gear_separates_px4_steering_from_wheel_roll(self):
        for path in (MODEL, MODEL_JINJA):
            root = ET.parse(path).getroot()
            joints = {joint.attrib["name"]: joint for joint in root.findall(".//joint")}
            self.assertEqual(joints["front_steer_joint"].findtext("child"), "front_steer_link")
            for name, parent, child in (
                ("front_wheel_roll_joint", "front_steer_link", "front_wheel_link"),
                ("left_rear_wheel_joint", "base_link", "left_rear_wheel_link"),
                ("right_rear_wheel_joint", "base_link", "right_rear_wheel_link"),
            ):
                joint = joints[name]
                self.assertEqual(joint.attrib["type"], "revolute")
                self.assertEqual(joint.findtext("parent"), parent)
                self.assertEqual(joint.findtext("child"), child)
                self.assertEqual(joint.findtext("axis/xyz"), "0 1 0")
                self.assertEqual(joint.findtext("axis/use_parent_model_frame"),
                                 "false" if name == "front_wheel_roll_joint" else "true")

    def test_phase3_ground_gear_has_explicit_passive_roll_damping_and_contact_friction(self):
        wheel_joints = (
            "front_wheel_roll_joint",
            "left_rear_wheel_joint",
            "right_rear_wheel_joint",
        )
        wheel_collisions = (
            "front_wheel_collision",
            "left_rear_wheel_collision",
            "right_rear_wheel_collision",
        )
        for path in (MODEL_JINJA, MODEL, MODEL_LAST_GENERATED):
            root = ET.parse(path).getroot()
            joints = {joint.attrib["name"]: joint for joint in root.findall(".//joint")}
            collisions = {collision.attrib["name"]: collision for collision in root.findall(".//collision")}
            for name in wheel_joints:
                self.assertEqual(joints[name].findtext("axis/dynamics/damping"), "0")
            for name in wheel_collisions:
                collision = collisions[name]
                self.assertEqual(collision.findtext("max_contacts"), "1")
                friction = collision.find("surface/friction/ode")
                self.assertIsNotNone(friction)
                self.assertEqual(friction.findtext("mu"), "1.0")
                self.assertEqual(friction.findtext("mu2"), "0.25")
                self.assertEqual(friction.findtext("fdir1"), "0 0 1")
                self.assertEqual(friction.findtext("slip1"), "0.0")
                self.assertEqual(friction.findtext("slip2"), "0.0")
                self.assertEqual(collision.findtext("surface/contact/ode/min_depth"), "0.005")

    def test_phase3_generated_model_matches_its_generation_provenance(self):
        self.assertEqual(MODEL.read_bytes(), MODEL_LAST_GENERATED.read_bytes())

    def test_phase3_camera_installation_matches_the_frozen_phase1_plane(self):
        baseline = ROOT / "ros_ws/src/fixedwing_sim/models/plane/plane.sdf.jinja"
        expected_pose = "<pose>0.10 0 0.14 0 0 0</pose>"
        self.assertIn(expected_pose, baseline.read_text())
        self.assertIn(expected_pose, MODEL_JINJA.read_text())

    def test_phase3_model_uses_its_own_visual_mesh_assets(self):
        expected_meshes = {
            "body.dae",
            "iris_prop_ccw.dae",
            "left_aileron.dae",
            "right_aileron.dae",
            "left_flap.dae",
            "right_flap.dae",
            "elevators.dae",
            "rudder.dae",
        }
        expected_uris = {
            f"model://phase3_steerable_plane/meshes/{mesh}"
            for mesh in expected_meshes
        }
        for path in (MODEL_JINJA, MODEL, MODEL_LAST_GENERATED):
            mesh_uris = {
                uri.text
                for uri in ET.parse(path).findall(".//visual/geometry/mesh/uri")
            }
            self.assertEqual(mesh_uris, expected_uris)

    def test_phase3_propeller_visual_is_scaled_without_changing_physics(self):
        for path in (MODEL_JINJA, MODEL, MODEL_LAST_GENERATED):
            root = ET.parse(path).getroot()
            rotor = root.find(".//link[@name='rotor_puller']")
            self.assertIsNotNone(rotor)
            self.assertEqual(
                rotor.findtext("visual[@name='rotor_puller_visual']/geometry/mesh/scale"),
                "0.4 0.4 0.4",
            )
            self.assertEqual(
                rotor.findtext("collision[@name='rotor_puller_collision']/geometry/cylinder/radius"),
                "0.1",
            )
            self.assertEqual(rotor.findtext("inertial/mass"), "0.005")

    def test_phase2_launch_remains_an_isolated_guidance_owner(self):
        text = LAUNCH_PHASE2.read_text()
        self.assertIn('name="start_vision" default="false"', text)
        self.assertNotIn("px4_interface", text)
        self.assertNotIn("gazebo_adapter", text)

    def test_nonzero_yaw_oracle_requires_landed_stability_and_px4_handoff(self):
        module = load_oracle_module()
        evidence = module.Evidence("phase3_steerable_plane", 0.0, 0.046, 2.0, 0.222, 0.03)
        oracle = module.AlignmentOracle(evidence, require_nonzero_initial_yaw=True)
        oracle.observe_model(0.35, 0.222, 10.0)
        oracle.observe_model(0.03, 0.222, 11.0)
        oracle.observe_px4_status(4, True)
        self.assertEqual(evidence.result, "running", "handoff cannot replace stable oracle dwell")
        oracle.observe_model(0.03, 0.222, 13.1)
        self.assertEqual(evidence.result, "accepted")
        self.assertTrue(evidence.all_samples_landed)
        self.assertAlmostEqual(evidence.initial_yaw_rad, 0.35)
        self.assertAlmostEqual(evidence.final_yaw_error_rad, 0.03)
        self.assertEqual(evidence.px4_handoff_state, 4)
        self.assertTrue(evidence.px4_handoff_eligible)

    def test_oracle_and_current_airframe_dwell_are_recorded_separately(self):
        module = load_oracle_module()
        with mock.patch.object(sys, "argv", ["phase3_alignment_oracle.py", "--output", "/tmp/evidence.json"]):
            args = module.parse_args()
        self.assertEqual(args.stable_seconds, 0.5)
        # Current uncommitted airframe tuning is a snapshot, not an acceptance decision.
        airframe = PHASE3_AIRFRAME.read_text()
        self.assertIn("param set-default P3A_STB 0.1", airframe)
        self.assertIn("param set P3A_STB 0.1", airframe)
        self.assertIn("连续 `0.5` 秒", PHASE3_ACCEPTANCE_DOC.read_text())

    def test_nonzero_yaw_oracle_rejects_liftoff_and_aligned_initial_pose(self):
        module = load_oracle_module()
        airborne = module.AlignmentOracle(
            module.Evidence("phase3_steerable_plane", 0.0, 0.046, 2.0, 0.222, 0.03), True
        )
        airborne.observe_model(0.35, 0.30, 10.0)
        self.assertEqual(airborne.evidence.failure_reason, "vehicle_left_ground_before_handoff")
        aligned = module.AlignmentOracle(
            module.Evidence("phase3_steerable_plane", 0.0, 0.046, 2.0, 0.222, 0.03), True
        )
        aligned.observe_model(0.01, 0.222, 10.0)
        self.assertEqual(aligned.evidence.failure_reason, "initial_yaw_not_outside_acceptance_tolerance")


if __name__ == "__main__":
    unittest.main()

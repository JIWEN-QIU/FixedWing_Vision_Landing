#!/usr/bin/env python3
"""Static safety guards for the Phase 3-only real-hardware entrypoint."""

from pathlib import Path
import re
import unittest
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]
REAL_LAUNCH = ROOT / "ros_ws/src/bringup/launch/phase3_ground_alignment_real.launch"
BRIDGE_LAUNCH = ROOT / "ros_ws/src/px4_interface/launch/phase3_ground_alignment_bridge.launch"


class Phase3RealWiringTest(unittest.TestCase):
    def test_real_launch_is_wall_clock_phase3_only_and_receive_only_by_default(self):
        root = ET.parse(REAL_LAUNCH).getroot()
        args = {item.attrib["name"]: item.attrib.get("default") for item in root.findall("arg")}
        params = {item.attrib["name"]: item.attrib.get("value") for item in root.findall("param")}

        self.assertEqual(params["/use_sim_time"], "false")
        self.assertIsNone(args["mavlink_tx_endpoint"])
        self.assertIsNone(args["mavlink_rx_endpoint"])
        self.assertIsNone(args["calibrated_yaw_sign"])
        self.assertIsNone(args["dialect_xml"])
        self.assertIsNone(args["target_system"])
        self.assertIsNone(args["target_component"])
        self.assertEqual(args["request_tx_enabled"], "false")

        text = re.sub(r"<!--.*?-->", "", REAL_LAUNCH.read_text(), flags=re.DOTALL)
        for forbidden in (
            "start_phase3_ground_alignment_sitl", "gazebo", "phase3_physics_evidence",
            "MAVROS", "MANUAL_CONTROL", "Offboard",
            "RC override",
        ):
            self.assertNotIn(forbidden, text, forbidden)

    def test_real_launch_keeps_one_vision_one_phase2_and_one_phase3_bridge(self):
        root = ET.parse(REAL_LAUNCH).getroot()
        nodes = root.findall("node")
        self.assertEqual(sum(node.attrib.get("name") == "runway_vision" for node in nodes), 1)
        includes = root.findall("include")
        files = [item.attrib["file"] for item in includes]
        self.assertEqual(files.count("$(find bringup)/launch/phase2_takeoff_heading_guidance.launch"), 1)
        self.assertEqual(files.count("$(find px4_interface)/launch/phase3_ground_alignment_bridge.launch"), 1)

        bridge = next(item for item in includes if "px4_interface" in item.attrib["file"])
        bridge_args = {item.attrib["name"]: item.attrib["value"] for item in bridge.findall("arg")}
        self.assertEqual(bridge_args["request_tx_enabled"], "$(arg request_tx_enabled)")
    def test_shared_bridge_is_phase3_only(self):
        root = ET.parse(BRIDGE_LAUNCH).getroot()
        args = {item.attrib["name"]: item.attrib.get("default") for item in root.findall("arg")}
        self.assertEqual(args["request_tx_enabled"], "false")
        node = root.find("node")
        self.assertIsNotNone(node)
        params = {item.attrib["name"]: item.attrib["value"] for item in node.findall("param")}
        self.assertEqual(params["request_tx_enabled"], "$(arg request_tx_enabled)")


if __name__ == "__main__":
    unittest.main()

#!/usr/bin/env python3
"""ROS adapter for JSON RunwayState to JSON GuidanceCommand."""

from __future__ import annotations

import json
import math
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parent))

import rospy
from std_msgs.msg import String

from takeoff_heading_guidance import GuidanceConfig, build_guidance


class TakeoffHeadingGuidanceNode:
    def __init__(self) -> None:
        self.config = self._config_from_params()
        raw_timeout = self.config.state_timeout_sec
        publish_hz = self.config.publish_hz
        # A safe local timeout/frequency keeps the adapter alive long enough
        # to publish the explicit pure-contract configuration failure.  The
        # raw values remain in self.config and are never repaired semantically.
        self.state_timeout_sec = (
            raw_timeout
            if math.isfinite(raw_timeout) and raw_timeout >= 0.0
            else 0.75
        )
        self.state = None
        self.state_received_at = None
        self.previous_correction_deg = None

        self.command_pub = rospy.Publisher("~guidance_command", String, queue_size=1)
        state_topic = rospy.get_param("~runway_state_topic", "/runway_state_estimation/state")
        rospy.Subscriber(state_topic, String, self._state_cb, queue_size=1)
        if not math.isfinite(publish_hz) or publish_hz <= 0.0:
            publish_hz = 10.0
        rospy.Timer(rospy.Duration(1.0 / publish_hz), self._publish)

    @staticmethod
    def _numeric_param(name: str, default: float) -> float:
        value = rospy.get_param(name, default)
        if isinstance(value, bool):
            return float("nan")
        try:
            value = float(value)
        except (TypeError, ValueError):
            return float("nan")
        return value if math.isfinite(value) else float("nan")

    @classmethod
    def _config_from_params(cls) -> GuidanceConfig:
        return GuidanceConfig(
            heading_to_correction_ratio=cls._numeric_param(
                "~heading_to_correction_ratio", 1.0
            ),
            max_visual_correction_deg=cls._numeric_param(
                "~max_visual_correction_deg", 12.0
            ),
            smoothing_factor=cls._numeric_param("~smoothing_factor", 0.35),
            state_timeout_sec=cls._numeric_param("~state_timeout_sec", 0.75),
            publish_hz=cls._numeric_param("~publish_hz", 10.0),
        )

    def _state_cb(self, msg: String) -> None:
        try:
            decoded = json.loads(msg.data)
        except (TypeError, ValueError):
            self.state = "invalid-json"
        else:
            self.state = decoded if isinstance(decoded, dict) else "invalid-json"
        self.state_received_at = time.monotonic()

    def _publish(self, _event: rospy.timer.TimerEvent) -> None:
        current_state = self.state
        if (
            self.state_received_at is None
            or time.monotonic() - self.state_received_at > self.state_timeout_sec
        ):
            current_state = None
        command = build_guidance(
            current_state,
            previous_correction_deg=self.previous_correction_deg,
            config=self.config,
        )
        self.previous_correction_deg = command.visual_correction_deg if command.available else None
        self.command_pub.publish(String(json.dumps(command.as_dict(), separators=(",", ":"), sort_keys=True)))


def main() -> None:
    rospy.init_node("takeoff_heading_guidance")
    TakeoffHeadingGuidanceNode()
    rospy.spin()


if __name__ == "__main__":
    main()

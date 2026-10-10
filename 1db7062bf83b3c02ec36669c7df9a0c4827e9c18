#!/usr/bin/env python3
"""Read-only G006 oracle for a nonzero-yaw Phase 3 SITL run.

This node observes Gazebo model truth and the bridge's read-only PX4 status.
Neither input is fed back into the vision, bridge, MAVLink, or PX4 control
path.  A result is accepted only after the vehicle starts misaligned, remains
landed, holds runway yaw within the configured tolerance, and PX4 reports its
own THROTTLE_RAMP handoff.
"""

from __future__ import annotations

import argparse
import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path
from time import monotonic
from typing import Optional


def wrap_pi(angle_rad: float) -> float:
    wrapped = (angle_rad + math.pi) % (2.0 * math.pi) - math.pi
    return math.pi if wrapped == -math.pi else wrapped


def quaternion_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


@dataclass
class Evidence:
    model: str
    runway_yaw_rad: float
    yaw_tolerance_rad: float
    stable_seconds: float
    landed_z_m: float
    landed_z_tolerance_m: float
    initial_yaw_rad: Optional[float] = None
    initial_yaw_error_rad: Optional[float] = None
    final_yaw_rad: Optional[float] = None
    final_yaw_error_rad: Optional[float] = None
    max_altitude_error_m: float = 0.0
    samples: int = 0
    all_samples_landed: bool = True
    stable_started_monotonic_sec: Optional[float] = None
    stable_duration_sec: float = 0.0
    px4_handoff_state: Optional[int] = None
    px4_handoff_eligible: bool = False
    result: str = "running"
    failure_reason: Optional[str] = None


class AlignmentOracle:
    """Pure acceptance state so its safety contract is unit-testable."""

    def __init__(self, evidence: Evidence, require_nonzero_initial_yaw: bool) -> None:
        self.evidence = evidence
        self._require_nonzero_initial_yaw = require_nonzero_initial_yaw

    def observe_model(self, yaw_rad: float, z_m: float, now_sec: float) -> None:
        if self.evidence.result != "running":
            return
        yaw_error = wrap_pi(yaw_rad - self.evidence.runway_yaw_rad)
        altitude_error = abs(z_m - self.evidence.landed_z_m)
        landed = altitude_error <= self.evidence.landed_z_tolerance_m

        if self.evidence.initial_yaw_rad is None:
            self.evidence.initial_yaw_rad = yaw_rad
            self.evidence.initial_yaw_error_rad = yaw_error
            if self._require_nonzero_initial_yaw and abs(yaw_error) <= self.evidence.yaw_tolerance_rad:
                self.fail("initial_yaw_not_outside_acceptance_tolerance")
                return

        self.evidence.samples += 1
        self.evidence.final_yaw_rad = yaw_rad
        self.evidence.final_yaw_error_rad = yaw_error
        self.evidence.max_altitude_error_m = max(self.evidence.max_altitude_error_m, altitude_error)
        self.evidence.all_samples_landed &= landed
        if not landed:
            self.fail("vehicle_left_ground_before_handoff")
            return

        if abs(yaw_error) <= self.evidence.yaw_tolerance_rad:
            if self.evidence.stable_started_monotonic_sec is None:
                self.evidence.stable_started_monotonic_sec = now_sec
            self.evidence.stable_duration_sec = now_sec - self.evidence.stable_started_monotonic_sec
        else:
            self.evidence.stable_started_monotonic_sec = None
            self.evidence.stable_duration_sec = 0.0

        self._accept_if_complete()

    def observe_px4_status(self, state: object, handoff_eligible: object) -> None:
        if self.evidence.result != "running":
            return
        if isinstance(state, int) and not isinstance(state, bool):
            self.evidence.px4_handoff_state = state
        self.evidence.px4_handoff_eligible = bool(handoff_eligible)
        self._accept_if_complete()

    def fail(self, reason: str) -> None:
        self.evidence.result = "failed"
        self.evidence.failure_reason = reason

    def _accept_if_complete(self) -> None:
        if self.evidence.stable_duration_sec < self.evidence.stable_seconds:
            return
        # These values are PX4's public status contract: 4 is only the
        # THROTTLE_RAMP state, and handoff_eligible is set by PX4 itself.
        if self.evidence.px4_handoff_state == 4 and self.evidence.px4_handoff_eligible:
            self.evidence.result = "accepted"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", default="phase3_steerable_plane")
    parser.add_argument("--runway-yaw-rad", type=float, default=0.0)
    parser.add_argument("--yaw-tolerance-rad", type=float, default=0.046)
    # Keep the read-only acceptance dwell aligned with the isolated Phase 3
    # airframe's PX4-owned P3A_STB default.  This value observes control; it
    # never feeds Gazebo truth back into the control path.
    parser.add_argument("--stable-seconds", type=float, default=0.5)
    parser.add_argument("--landed-z-m", type=float, default=0.174)
    parser.add_argument("--landed-z-tolerance-m", type=float, default=0.03)
    parser.add_argument("--timeout-seconds", type=float, default=60.0)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--require-nonzero-initial-yaw", action="store_true")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    values = (args.runway_yaw_rad, args.yaw_tolerance_rad, args.stable_seconds,
              args.landed_z_m, args.landed_z_tolerance_m, args.timeout_seconds)
    if not all(math.isfinite(value) for value in values) or args.yaw_tolerance_rad <= 0 or \
            args.stable_seconds <= 0 or args.landed_z_tolerance_m <= 0 or args.timeout_seconds <= 0:
        raise SystemExit("all oracle limits must be finite and strictly positive where applicable")

    import rospy
    from gazebo_msgs.msg import ModelStates
    from std_msgs.msg import String

    evidence = Evidence(args.model, args.runway_yaw_rad, args.yaw_tolerance_rad, args.stable_seconds,
                        args.landed_z_m, args.landed_z_tolerance_m)
    oracle = AlignmentOracle(evidence, args.require_nonzero_initial_yaw)
    started = monotonic()

    def model_callback(message: ModelStates) -> None:
        try:
            index = message.name.index(args.model)
        except ValueError:
            return
        pose = message.pose[index]
        oracle.observe_model(
            quaternion_yaw(pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w),
            pose.position.z,
            monotonic(),
        )

    def status_callback(message: String) -> None:
        try:
            status = json.loads(message.data)
        except (TypeError, ValueError):
            return
        if isinstance(status, dict):
            oracle.observe_px4_status(status.get("px4_state"), status.get("px4_handoff_eligible"))

    rospy.init_node("phase3_alignment_oracle")
    rospy.Subscriber("/gazebo/model_states", ModelStates, model_callback, queue_size=10)
    rospy.Subscriber("/phase3_ground_alignment_bridge/status", String, status_callback, queue_size=10)
    rate = rospy.Rate(20)
    while not rospy.is_shutdown() and evidence.result == "running":
        if monotonic() - started > args.timeout_seconds:
            oracle.fail("timeout_before_landed_stable_px4_handoff")
            break
        rate.sleep()

    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(asdict(evidence), indent=2, sort_keys=True) + "\n")
    if evidence.result != "accepted":
        raise SystemExit("Phase 3 alignment oracle failed: " + (evidence.failure_reason or evidence.result))


if __name__ == "__main__":
    main()

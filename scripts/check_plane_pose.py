#!/usr/bin/env python3
from __future__ import annotations

import argparse
import math
import sys

import rospy
from gazebo_msgs.msg import ModelStates
from gazebo_msgs.srv import GetModelState


def check_close(name: str, actual: float, expected: float, tolerance: float) -> None:
    if not math.isfinite(actual) or abs(actual - expected) > tolerance:
        raise AssertionError(f"{name}: actual={actual:.9f}, expected={expected:.9f}, tolerance={tolerance}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Assert Phase 1 baseline plane pose and zero twist in Gazebo.")
    parser.add_argument("--topic", default="")
    parser.add_argument("--model", default="plane")
    parser.add_argument("--x", type=float, default=0.0)
    parser.add_argument("--y", type=float, default=1.0)
    parser.add_argument("--z", type=float, default=0.2)
    parser.add_argument("--qx", type=float, default=0.0)
    parser.add_argument("--qy", type=float, default=0.0)
    parser.add_argument("--qz", type=float, default=-0.382683)
    parser.add_argument("--qw", type=float, default=0.923880)
    parser.add_argument("--vx", type=float, default=0.0)
    parser.add_argument("--vy", type=float, default=0.0)
    parser.add_argument("--vz", type=float, default=0.0)
    parser.add_argument("--wx", type=float, default=0.0)
    parser.add_argument("--wy", type=float, default=0.0)
    parser.add_argument("--wz", type=float, default=0.0)
    parser.add_argument("--reference-frame", default="world")
    parser.add_argument("--position-tolerance", type=float, default=1e-3)
    parser.add_argument("--orientation-tolerance", type=float, default=1e-3)
    parser.add_argument("--twist-tolerance", type=float, default=1e-4)
    args = parser.parse_args(rospy.myargv(argv=sys.argv)[1:])

    rospy.init_node("check_phase1_plane_pose", anonymous=True)
    if args.topic:
        model_states = rospy.wait_for_message(args.topic, ModelStates, timeout=10.0)
        try:
            index = model_states.name.index(args.model)
        except ValueError as exc:
            raise SystemExit(f"{args.model!r} is not present in {args.topic}") from exc

        class State:
            pass

        state = State()
        state.pose = model_states.pose[index]
        state.twist = model_states.twist[index]
    else:
        rospy.wait_for_service("/gazebo/get_model_state", timeout=10.0)
        get_state = rospy.ServiceProxy("/gazebo/get_model_state", GetModelState)
        state = get_state(args.model, args.reference_frame)
        if not state.success:
            raise SystemExit(f"Gazebo get_model_state failed: {state.status_message}")

    check_close("position.x", state.pose.position.x, args.x, args.position_tolerance)
    check_close("position.y", state.pose.position.y, args.y, args.position_tolerance)
    check_close("position.z", state.pose.position.z, args.z, args.position_tolerance)
    check_close("orientation.x", state.pose.orientation.x, args.qx, args.orientation_tolerance)
    check_close("orientation.y", state.pose.orientation.y, args.qy, args.orientation_tolerance)
    check_close("orientation.z", state.pose.orientation.z, args.qz, args.orientation_tolerance)
    check_close("orientation.w", state.pose.orientation.w, args.qw, args.orientation_tolerance)
    check_close("twist.linear.x", state.twist.linear.x, args.vx, args.twist_tolerance)
    check_close("twist.linear.y", state.twist.linear.y, args.vy, args.twist_tolerance)
    check_close("twist.linear.z", state.twist.linear.z, args.vz, args.twist_tolerance)
    check_close("twist.angular.x", state.twist.angular.x, args.wx, args.twist_tolerance)
    check_close("twist.angular.y", state.twist.angular.y, args.wy, args.twist_tolerance)
    check_close("twist.angular.z", state.twist.angular.z, args.wz, args.twist_tolerance)
    print("phase1 plane pose and zero twist check passed")


if __name__ == "__main__":
    main()

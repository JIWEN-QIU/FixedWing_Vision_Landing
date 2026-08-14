#!/usr/bin/env python3
"""Passive, run-bound Gazebo Classic model-state recorder.

The program is an evidence sidecar only.  It subscribes to the ROS API output
created by the separately authorized Gazebo *system* plugin and writes an
append-only JSONL file.  It never publishes, calls services, changes
parameters, opens MAVLink, or requests Gazebo motion.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import threading
from pathlib import Path
from time import monotonic_ns, sleep


def _write(stream, record: dict[str, object]) -> None:
    stream.write(json.dumps(record, sort_keys=True, separators=(",", ":")) + "\n")
    stream.flush()
    os.fsync(stream.fileno())


def _finite(*values: float) -> bool:
    return all(math.isfinite(value) for value in values)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-id", required=True)
    parser.add_argument("--model", choices=("plane", "phase3_steerable_plane"), required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--max-wall-seconds", type=float, required=True)
    parser.add_argument("--max-records", type=int, required=True)
    parser.add_argument("--sample-period-seconds", type=float, required=True)
    args = parser.parse_args()
    if (not args.run_id or not math.isfinite(args.max_wall_seconds) or args.max_wall_seconds <= 0
            or args.max_records < 1 or not math.isfinite(args.sample_period_seconds) or args.sample_period_seconds <= 0):
        raise SystemExit("run ID and a finite positive wall timeout are required")
    if args.output.exists():
        raise SystemExit("recorder output must not already exist")

    import rospy
    from gazebo_msgs.msg import LinkStates, ModelStates
    from rosgraph_msgs.msg import Clock

    args.output.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    started = monotonic_ns()
    sequence = 0
    last_recorded_monotonic_ns = 0
    last_link_recorded_monotonic_ns = 0
    link_records = 0
    # Preserve enough model states for the calibrated dual-source bridge while
    # reserving a bounded slice for the project-only kinematic supplement.
    max_link_records = max(1, args.max_records // 3)
    max_model_records = args.max_records - max_link_records
    latest_gazebo_sim_ns: int | None = None
    observed = False
    callback_lock = threading.Lock()
    with args.output.open("x", encoding="utf-8") as stream:
        _write(stream, {
            "schema_version": 1,
            "record_type": "header",
            "source": "ros_gazebo_state_recorder",
            "clock_domain": "gazebo_sim_plus_host_monotonic",
            "run_id": args.run_id,
            "recorder_started_monotonic_ns": started,
        })

        def clock_callback(message: Clock) -> None:
            nonlocal latest_gazebo_sim_ns
            clock_ns = message.clock.to_nsec()
            if clock_ns >= 0:
                latest_gazebo_sim_ns = clock_ns

        def callback(message: ModelStates) -> None:
            nonlocal sequence, observed, last_recorded_monotonic_ns
            with callback_lock:
                if sequence >= args.max_records or sequence - link_records >= max_model_records:
                    return
                received_monotonic_ns = monotonic_ns()
                if received_monotonic_ns - last_recorded_monotonic_ns < int(args.sample_period_seconds * 1_000_000_000):
                    return
                try:
                    index = message.name.index(args.model)
                except ValueError:
                    return
                # ModelStates has no header stamp.  Never substitute the observer's
                # wall clock: only the passive Gazebo /clock stream is a valid
                # simulation-time source for the cross-clock calibration.
                if latest_gazebo_sim_ns is None:
                    return
                pose, twist = message.pose[index], message.twist[index]
                values = (
                    pose.position.x, pose.position.y, pose.position.z,
                    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w,
                    twist.linear.x, twist.linear.y, twist.linear.z,
                    twist.angular.x, twist.angular.y, twist.angular.z,
                )
                if not _finite(*values):
                    return
                sequence += 1
                observed = True
                last_recorded_monotonic_ns = received_monotonic_ns
                _write(stream, {
                    "record_type": "model_state",
                    "run_id": args.run_id,
                    "sequence": sequence,
                    "monotonic_ns": received_monotonic_ns,
                    "gazebo_sim_ns": latest_gazebo_sim_ns,
                    "model_name": args.model,
                    "position_xyz": [pose.position.x, pose.position.y, pose.position.z],
                    "orientation_xyzw": [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w],
                    "linear_velocity_xyz": [twist.linear.x, twist.linear.y, twist.linear.z],
                    "angular_velocity_xyz": [twist.angular.x, twist.angular.y, twist.angular.z],
                })

        expected_link_names = tuple(
            f"{args.model}::{link}" for link in (
                "base_link", "front_steer_link", "front_wheel_link",
                "left_rear_wheel_link", "right_rear_wheel_link",
            )
        )

        def link_callback(message: LinkStates) -> None:
            nonlocal sequence, link_records, last_link_recorded_monotonic_ns
            with callback_lock:
                if sequence >= args.max_records or link_records >= max_link_records or latest_gazebo_sim_ns is None:
                    return
                received_monotonic_ns = monotonic_ns()
                # This slower supplement is deliberately independent of model
                # sampling.  It is raw kinematic visibility, not a physics-tick
                # contact/force trace.
                if received_monotonic_ns - last_link_recorded_monotonic_ns < int(0.1 * 1_000_000_000):
                    return
                by_name = {name: index for index, name in enumerate(message.name)}
                if any(name not in by_name for name in expected_link_names):
                    return
                links = []
                for name in expected_link_names:
                    pose, twist = message.pose[by_name[name]], message.twist[by_name[name]]
                    values = (
                        pose.position.x, pose.position.y, pose.position.z,
                        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w,
                        twist.linear.x, twist.linear.y, twist.linear.z,
                        twist.angular.x, twist.angular.y, twist.angular.z,
                    )
                    if not _finite(*values):
                        return
                    links.append({
                        "link_name": name,
                        "position_xyz": [pose.position.x, pose.position.y, pose.position.z],
                        "orientation_xyzw": [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w],
                        "linear_velocity_xyz": [twist.linear.x, twist.linear.y, twist.linear.z],
                        "angular_velocity_xyz": [twist.angular.x, twist.angular.y, twist.angular.z],
                    })
                sequence += 1
                link_records += 1
                last_link_recorded_monotonic_ns = received_monotonic_ns
                _write(stream, {
                    "record_type": "link_state_batch",
                    "run_id": args.run_id,
                    "sequence": sequence,
                    "monotonic_ns": received_monotonic_ns,
                    "gazebo_sim_ns": latest_gazebo_sim_ns,
                    "clock_sample_policy": "latest_clock_at_receive_not_same_physics_tick",
                    "links": links,
                })

        rospy.init_node("native_sdf_recovery_recorder", anonymous=True, disable_signals=True)
        rospy.Subscriber("/clock", Clock, clock_callback, queue_size=500)
        rospy.Subscriber("/gazebo/model_states", ModelStates, callback, queue_size=500)
        rospy.Subscriber("/gazebo/link_states", LinkStates, link_callback, queue_size=100)
        while not rospy.is_shutdown() and monotonic_ns() - started < int(args.max_wall_seconds * 1_000_000_000):
            sleep(0.01)
    return 0 if observed else 2


if __name__ == "__main__":
    raise SystemExit(main())

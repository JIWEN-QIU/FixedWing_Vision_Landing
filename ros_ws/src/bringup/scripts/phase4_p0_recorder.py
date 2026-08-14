#!/usr/bin/env python3
"""Passive P4-0 recorder for a manual Phase 3-to-PX4 handoff run.

This process only subscribes to Gazebo model truth and the bridge's diagnostic
status mirror.  It deliberately creates no publishers, service clients,
parameter writes, MAVLink transports, or Gazebo control calls.  Each callback
is flushed to a JSONL file so a Gazebo shutdown after an anomalous liftoff does
not discard the pre-exit evidence.
"""

from __future__ import annotations

import argparse
import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path
from queue import Empty, Queue
from threading import Thread
from time import monotonic, sleep
from typing import Any, TextIO


REQUIRED_HZ = 50
MAX_GAP_SEC = 0.040


class AsyncJsonlWriter:
    """Keep subscription callbacks free of synchronous filesystem stalls."""

    def __init__(self, stream: TextIO) -> None:
        self._stream = stream
        self._pending: Queue[str | None] = Queue()
        self._closed = False
        self._worker = Thread(target=self._drain, name="phase4-p0-jsonl", daemon=True)
        self._worker.start()

    def write(self, value: str) -> int:
        if not self._closed:
            self._pending.put(value)
        return len(value)

    def flush(self) -> None:
        """The writer thread flushes after each queued batch."""

    def close(self) -> None:
        if not self._closed:
            self._closed = True
            self._pending.put(None)
            self._worker.join()

    def _drain(self) -> None:
        while True:
            value = self._pending.get()
            if value is None:
                break
            self._stream.write(value)
            while True:
                try:
                    value = self._pending.get_nowait()
                except Empty:
                    break
                if value is None:
                    self._stream.flush()
                    return
                self._stream.write(value)
            self._stream.flush()
        self._stream.flush()


def quaternion_yaw(x: float, y: float, z: float, w: float) -> float:
    """Return NED/Gazebo planar yaw from a normalized-or-not quaternion."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


@dataclass
class StreamStats:
    samples: int = 0
    max_gap_sec: float = 0.0
    last_sample_monotonic_sec: float | None = None

    def observe(self, now_sec: float) -> None:
        if self.last_sample_monotonic_sec is not None:
            self.max_gap_sec = max(self.max_gap_sec, now_sec - self.last_sample_monotonic_sec)
        self.last_sample_monotonic_sec = now_sec
        self.samples += 1

    def valid(self) -> bool:
        return self.samples >= 2 and self.max_gap_sec <= MAX_GAP_SEC


class Capture:
    """Callback-owned JSONL capture state, independently testable without ROS."""

    def __init__(self, model: str, gazebo_file: TextIO, bridge_file: TextIO) -> None:
        self.model = model
        self._gazebo_file = gazebo_file
        self._bridge_file = bridge_file
        self.gazebo = StreamStats()
        self.bridge = StreamStats()
        self.handoff_observed = False

    @staticmethod
    def _write(stream: TextIO, value: dict[str, Any]) -> None:
        stream.write(json.dumps(value, sort_keys=True, separators=(",", ":")) + "\n")
        stream.flush()

    def observe_model(self, x_m: float, y_m: float, z_m: float, yaw_rad: float, now_sec: float) -> None:
        self.gazebo.observe(now_sec)
        self._write(self._gazebo_file, {
            "monotonic_sec": now_sec,
            "model": self.model,
            "x_m": x_m,
            "y_m": y_m,
            "z_m": z_m,
            "yaw_rad": yaw_rad,
        })

    def observe_bridge(self, status: dict[str, Any], now_sec: float) -> None:
        self.bridge.observe(now_sec)
        self.handoff_observed |= bool(status.get("px4_handoff_eligible")) and status.get("px4_state") == 4
        self._write(self._bridge_file, {"monotonic_sec": now_sec, "status": status})

    def summary(self, stop_reason: str) -> dict[str, Any]:
        return {
            "schema_version": 1,
            "read_only": True,
            "model": self.model,
            "required_hz": REQUIRED_HZ,
            "max_gap_sec_allowed": MAX_GAP_SEC,
            "gazebo": asdict(self.gazebo),
            "bridge": asdict(self.bridge),
            "handoff_observed": self.handoff_observed,
            "stop_reason": stop_reason,
            "gazebo_sampling_valid": self.gazebo.valid(),
        }


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", default="phase3_steerable_plane")
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--timeout-seconds", type=float, default=90.0)
    parser.add_argument("--stream-loss-seconds", type=float, default=0.5)
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    if not math.isfinite(args.timeout_seconds) or not math.isfinite(args.stream_loss_seconds) or \
            args.timeout_seconds <= 0.0 or args.stream_loss_seconds <= 0.0:
        raise SystemExit("timeout and stream-loss limits must be finite and positive")

    import rospy
    from gazebo_msgs.msg import ModelStates
    from std_msgs.msg import String

    args.output_dir.mkdir(parents=True, exist_ok=True)
    gazebo_path = args.output_dir / "gazebo_model_states.jsonl"
    bridge_path = args.output_dir / "bridge_status.jsonl"
    summary_path = args.output_dir / "capture_summary.json"
    started = monotonic()
    stop_reason = "ros_shutdown"
    with gazebo_path.open("w", encoding="utf-8") as gazebo_file, bridge_path.open("w", encoding="utf-8") as bridge_file:
        gazebo_writer = AsyncJsonlWriter(gazebo_file)
        bridge_writer = AsyncJsonlWriter(bridge_file)
        capture = Capture(args.model, gazebo_writer, bridge_writer)

        def model_callback(message: ModelStates) -> None:
            try:
                index = message.name.index(args.model)
            except ValueError:
                return
            pose = message.pose[index]
            capture.observe_model(
                pose.position.x, pose.position.y, pose.position.z,
                quaternion_yaw(pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w),
                monotonic(),
            )

        def status_callback(message: String) -> None:
            try:
                status = json.loads(message.data)
            except (TypeError, ValueError):
                return
            if isinstance(status, dict):
                capture.observe_bridge(status, monotonic())

        try:
            rospy.init_node("phase4_p0_recorder")
            rospy.Subscriber("/gazebo/model_states", ModelStates, model_callback, queue_size=500)
            rospy.Subscriber("/phase3_ground_alignment_bridge/status", String, status_callback, queue_size=100)
            while not rospy.is_shutdown():
                now = monotonic()
                if now - started > args.timeout_seconds:
                    stop_reason = "timeout"
                    break
                last = capture.gazebo.last_sample_monotonic_sec
                if last is not None and now - last > args.stream_loss_seconds:
                    stop_reason = "gazebo_stream_lost"
                    break
                # Do not use rospy.Rate here: it sleeps on /clock when
                # /use_sim_time is true, exactly the clock that stops when the
                # Gazebo failure we need to capture terminates the simulator.
                sleep(0.01)
        finally:
            gazebo_writer.close()
            bridge_writer.close()

        summary_path.write_text(json.dumps(capture.summary(stop_reason), indent=2, sort_keys=True) + "\n")
    if stop_reason != "timeout" or not capture.gazebo.valid():
        raise SystemExit("P4-0 recorder stopped: " + stop_reason)


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Passive Phase 3 vision-to-PX4 evidence recorder.

The recorder subscribes only.  It writes each received observation with both
the local monotonic receipt time and ROS simulation time, so an alignment
request gap can be traced back through vision, RunwayState, GuidanceCommand,
and the bridge without creating a control path.
"""

from __future__ import annotations

import argparse
from collections import Counter
from datetime import datetime, timezone
import json
from pathlib import Path
from queue import Empty, Queue
from threading import Thread
from time import monotonic
from typing import Any, TextIO


class AsyncJsonlWriter:
    """Flush callback events asynchronously without blocking ROS delivery."""

    def __init__(self, stream: TextIO) -> None:
        self._stream = stream
        self._queue: Queue[str | None] = Queue()
        self._closed = False
        self._worker = Thread(target=self._drain, name="phase3-vision-jsonl", daemon=True)
        self._worker.start()

    def write(self, value: str) -> int:
        if not self._closed:
            self._queue.put(value)
        return len(value)

    def flush(self) -> None:
        """The worker flushes each drained batch."""

    def close(self) -> None:
        if not self._closed:
            self._closed = True
            self._queue.put(None)
            self._worker.join()

    def _drain(self) -> None:
        while True:
            value = self._queue.get()
            if value is None:
                break
            self._stream.write(value)
            while True:
                try:
                    value = self._queue.get_nowait()
                except Empty:
                    break
                if value is None:
                    self._stream.flush()
                    return
                self._stream.write(value)
            self._stream.flush()
        self._stream.flush()


class Capture:
    """Serializable callback evidence, kept independent of ROS for tests."""

    def __init__(self, stream: TextIO) -> None:
        self._stream = stream
        self.counts: Counter[str] = Counter()

    def observe(self, topic: str, value: Any, monotonic_sec: float, ros_time_sec: float) -> None:
        self.counts[topic] += 1
        self._stream.write(json.dumps({
            "topic": topic,
            "received_monotonic_sec": monotonic_sec,
            "ros_time_sec": ros_time_sec,
            "value": value,
        }, sort_keys=True, separators=(",", ":")) + "\n")
        self._stream.flush()

    def summary(self) -> dict[str, object]:
        return {"schema_version": 1, "read_only": True, "event_counts": dict(self.counts)}


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    # roslaunch appends ``__name`` and ``__log`` remapping arguments after the
    # executable arguments.  They are consumed by rospy, not this observer.
    args, _unknown_ros_args = parser.parse_known_args()
    return args


def main() -> None:
    args = parse_args()
    import rospy
    from std_msgs.msg import Bool, Float32, String

    run_id = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ") + f"-pid{__import__('os').getpid()}"
    output_dir = args.output_root.expanduser() / run_id
    output_dir.mkdir(parents=True, exist_ok=False)
    events_path = output_dir / "phase3_vision_evidence.jsonl"
    summary_path = output_dir / "summary.json"

    with events_path.open("w", encoding="utf-8") as event_file:
        writer = AsyncJsonlWriter(event_file)
        capture = Capture(writer)

        def observe(topic: str, value: Any) -> None:
            capture.observe(topic, value, monotonic(), rospy.get_time())

        def json_callback(topic: str):
            def callback(message: String) -> None:
                try:
                    value = json.loads(message.data)
                except (TypeError, ValueError):
                    value = {"raw": message.data, "decode_error": True}
                observe(topic, value)
            return callback

        rospy.init_node("phase3_vision_evidence_recorder")
        rospy.Subscriber("/phase2/runway_state_estimation/state", String,
                         json_callback("runway_state"), queue_size=100)
        rospy.Subscriber("/phase2/takeoff_heading_guidance/guidance_command", String,
                         json_callback("guidance_command"), queue_size=100)
        rospy.Subscriber("/phase3_ground_alignment_bridge/status", String,
                         json_callback("bridge_status"), queue_size=100)
        rospy.Subscriber("/runway_vision/pipeline_latency_ms", Float32,
                         lambda message: observe("pipeline_latency_ms", float(message.data)), queue_size=100)
        rospy.Subscriber("/runway_vision/interface_valid", Bool,
                         lambda message: observe("interface_valid", bool(message.data)), queue_size=100)
        rospy.Subscriber("/runway_vision/heading_error_source", String,
                         lambda message: observe("heading_error_source", message.data), queue_size=100)
        rospy.loginfo("Phase 3 vision evidence: %s", output_dir)
        try:
            rospy.spin()
        finally:
            writer.close()
            summary_path.write_text(json.dumps(capture.summary(), indent=2, sort_keys=True) + "\n")


if __name__ == "__main__":
    main()

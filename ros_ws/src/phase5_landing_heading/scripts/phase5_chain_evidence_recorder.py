#!/usr/bin/env python3
"""Passive Phase5 vision, gate and transport evidence; never publishes control."""
import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import runpy
import time

# Reuse the existing asynchronous evidence writer without changing Phase3.
_helpers = runpy.run_path(str(Path(__file__).resolve().parents[2] /
                             "bringup/scripts/phase3_vision_evidence_recorder.py"))
Capture = _helpers["Capture"]
AsyncJsonlWriter = _helpers["AsyncJsonlWriter"]
JSON_TOPICS = (
    "/phase5/runway_state_estimation/state",
    "/phase5/takeoff_heading_guidance/guidance_command",
    "/phase5/landing_heading_gate/gated_guidance_command",
    "/phase5/phase5_landing_heading_gate/status",
    "/phase5/phase5_landing_heading_bridge/status",
    "/phase5/phase5_landing_heading_bridge/operator_status",
)
FLOAT_TOPICS = tuple("/phase5/runway_vision/" + name for name in (
    "heading_error_deg", "lateral_error_runway_half_width", "confidence",
    "pipeline_latency_ms", "inference_ms", "image_age_ms"))
BOOL_TOPICS = ("/phase5/runway_vision/interface_valid",)
TEXT_TOPICS = ("/phase5/runway_vision/heading_error_source",)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    args, _ = parser.parse_known_args()
    import rospy
    from std_msgs.msg import Bool, Float32, String
    rospy.init_node("phase5_chain_evidence_recorder")
    run_id = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ") + f"-pid{os.getpid()}"
    output = args.output_root.expanduser() / run_id
    output.mkdir(parents=True, exist_ok=False)
    with (output / "phase5_chain_evidence.jsonl").open("w", encoding="utf-8") as stream:
        writer = AsyncJsonlWriter(stream)
        capture = Capture(writer)
        def callback(topic, decode):
            def receive(message):
                try:
                    value = decode(message.data)
                except (ValueError, TypeError):
                    value = {"decode_error": True, "raw": message.data}
                capture.observe(topic, value, time.monotonic(), rospy.get_time())
            return receive
        subscriptions = []
        for topics, kind, decode in ((JSON_TOPICS, String, json.loads),
                                    (FLOAT_TOPICS, Float32, float),
                                    (BOOL_TOPICS, Bool, bool),
                                    (TEXT_TOPICS, String, str)):
            subscriptions.extend(rospy.Subscriber(topic, kind, callback(topic, decode), queue_size=100)
                                 for topic in topics)
        rospy.loginfo("Phase5 read-only chain evidence: %s", output)
        try:
            rospy.spin()
        finally:
            for subscription in subscriptions:
                subscription.unregister()
            writer.close()
            (output / "summary.json").write_text(json.dumps(capture.summary(), indent=2) + "\n")

if __name__ == "__main__":
    main()

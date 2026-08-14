#!/usr/bin/env python3
"""Publish the pure RunwayState contract from existing runway_vision topics."""

from __future__ import annotations

import json
import math
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parent))

import rospy
from std_msgs.msg import Bool, Float32, String

from runway_state import RunwayStateConfig, VisionObservation, build_runway_state


class RunwayStateEstimationNode:
    def __init__(self) -> None:
        self.config = self._config_from_params()
        self.interface_valid: bool | None = None
        self.heading_error_deg: float | None = None
        self.lateral_error: float | None = None
        self.confidence: float | None = None
        self.heading_source: str | None = None
        self.image_age_sec: float | None = None
        self.last_update: dict[str, float] = {}
        self.field_generation: dict[str, int] = {}
        self.last_committed_generation: dict[str, int] = {}
        self.previous: VisionObservation | None = None
        self.image_age_sequence = 0
        self.last_processed_image_age_sequence = -1
        self.last_state = None

        self.state_pub = rospy.Publisher("~state", String, queue_size=1)
        self.valid_pub = rospy.Publisher("~valid", Bool, queue_size=1)
        self.quality_pub = rospy.Publisher("~quality", Float32, queue_size=1)
        self.freshness_pub = rospy.Publisher("~freshness", String, queue_size=1)
        self.stability_pub = rospy.Publisher("~stability", String, queue_size=1)
        self.lateral_stability_pub = rospy.Publisher("~lateral_stability", String, queue_size=1)
        self.reason_pub = rospy.Publisher("~validity_reason", String, queue_size=1)
        self.edge_risk_pub = rospy.Publisher("~lateral_edge_risk", String, queue_size=1)

        rospy.Subscriber(rospy.get_param("~interface_valid_topic", "/runway_vision/interface_valid"), Bool, self._interface_cb, queue_size=1)
        rospy.Subscriber(rospy.get_param("~heading_topic", "/runway_vision/heading_error_deg"), Float32, self._heading_cb, queue_size=1)
        rospy.Subscriber(rospy.get_param("~lateral_topic", "/runway_vision/lateral_error_runway_half_width"), Float32, self._lateral_cb, queue_size=1)
        rospy.Subscriber(rospy.get_param("~confidence_topic", "/runway_vision/confidence"), Float32, self._confidence_cb, queue_size=1)
        rospy.Subscriber(rospy.get_param("~heading_source_topic", "/runway_vision/heading_error_source"), String, self._source_cb, queue_size=1)
        rospy.Subscriber(rospy.get_param("~image_age_topic", "/runway_vision/image_age_ms"), Float32, self._image_age_cb, queue_size=1)
        publish_hz = self.config.publish_hz
        # Keep the adapter alive to emit its explicit invalid-configuration
        # state even when a launch parameter cannot be interpreted.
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
    def _config_from_params(cls) -> RunwayStateConfig:
        return RunwayStateConfig(
            min_quality=cls._numeric_param("~min_quality", 0.0),
            max_age_sec=cls._numeric_param("~max_age_sec", 0.5),
            stable_heading_delta_deg=cls._numeric_param("~stable_heading_delta_deg", 4.0),
            stable_lateral_delta_half_width=cls._numeric_param(
                "~stable_lateral_delta_half_width", 0.10
            ),
            lateral_edge_caution_half_width=cls._numeric_param(
                "~lateral_edge_caution_half_width", 0.60
            ),
            lateral_edge_high_half_width=cls._numeric_param(
                "~lateral_edge_high_half_width", 0.85
            ),
            publish_hz=cls._numeric_param("~publish_hz", 10.0),
        )

    @staticmethod
    def _finite_or_none(value: float) -> float | None:
        return float(value) if math.isfinite(value) else None

    def _mark(self, name: str) -> None:
        self.last_update[name] = time.monotonic()
        generations = getattr(self, "field_generation", {})
        generations[name] = generations.get(name, 0) + 1
        self.field_generation = generations

    def _generation(self, name: str) -> int:
        return getattr(self, "field_generation", {}).get(name, 0)

    def _committed_generation(self, name: str) -> int:
        return getattr(self, "last_committed_generation", {}).get(name, 0)

    def _coherent_marker_ready(self) -> bool:
        # The latency marker is published after one vision result, but the ROS
        # scalar topics can arrive independently. Never pair a new marker with
        # a prior result: each required field must advance since the last
        # committed marker.
        return all(
            self._generation(name) > self._committed_generation(name)
            for name in ("interface", "heading", "confidence", "source")
        )

    def _commit_marker_generations(self) -> None:
        committed = getattr(self, "last_committed_generation", {})
        for name in ("interface", "heading", "confidence", "source"):
            committed[name] = self._generation(name)
        if self._generation("lateral") > self._committed_generation("lateral"):
            committed["lateral"] = self._generation("lateral")
        self.last_committed_generation = committed

    def _interface_cb(self, msg: Bool) -> None:
        self.interface_valid = bool(msg.data)
        self._mark("interface")

    def _heading_cb(self, msg: Float32) -> None:
        self.heading_error_deg = self._finite_or_none(msg.data)
        self._mark("heading")

    def _lateral_cb(self, msg: Float32) -> None:
        self.lateral_error = self._finite_or_none(msg.data)
        self._mark("lateral")

    def _confidence_cb(self, msg: Float32) -> None:
        self.confidence = self._finite_or_none(msg.data)
        self._mark("confidence")

    def _source_cb(self, msg: String) -> None:
        self.heading_source = msg.data
        self._mark("source")

    def _image_age_cb(self, msg: Float32) -> None:
        age_ms = self._finite_or_none(msg.data)
        self.image_age_sec = None if age_ms is None or age_ms < 0.0 else age_ms / 1000.0
        self.image_age_sequence += 1
        self._mark("image_age")

    def _observation(self) -> VisionObservation:
        # Lateral evidence is diagnostic-only in Phase 2.  Its arrival age must
        # never make otherwise coherent heading evidence stale or unavailable.
        required = ("interface", "heading", "confidence", "source", "image_age")
        if any(name not in self.last_update for name in required):
            return VisionObservation(
                interface_valid=self.interface_valid,
                heading_error_deg=self.heading_error_deg,
                lateral_error_runway_half_width=self.lateral_error,
                confidence=self.confidence,
                heading_source=self.heading_source,
                age_sec=None,
            )
        now = time.monotonic()
        callback_age = max(now - self.last_update[name] for name in required)
        marker_pending = self.image_age_sequence != getattr(
            self, "last_processed_image_age_sequence", -1
        )
        # Once a marker has been committed, continue aging that coherent
        # observation between timer ticks. The stricter generation check is
        # required only while a newer marker is waiting for its scalar fields.
        marker_coherent = not marker_pending or self._coherent_marker_ready()
        image_age = (
            self.image_age_sec
            if marker_coherent and callback_age <= self.config.max_age_sec
            else None
        )
        lateral_error = self.lateral_error
        if (
            not marker_coherent
            or
            "lateral" not in self.last_update
            or now - self.last_update["lateral"] > self.config.max_age_sec
            or self._generation("lateral") <= self._committed_generation("lateral")
        ):
            lateral_error = None
        return VisionObservation(
            interface_valid=self.interface_valid,
            heading_error_deg=self.heading_error_deg,
            lateral_error_runway_half_width=lateral_error,
            confidence=self.confidence,
            heading_source=self.heading_source,
            age_sec=(None if image_age is None else image_age + callback_age),
        )

    def _publish(self, _event: rospy.timer.TimerEvent) -> None:
        observation = self._observation()
        new_vision_observation = (
            self.image_age_sequence != self.last_processed_image_age_sequence
            and self._coherent_marker_ready()
        )
        if (
            not new_vision_observation
            and self.last_state is not None
            and observation.age_sec is not None
            and observation.age_sec <= self.config.max_age_sec
        ):
            state = self.last_state
        else:
            state = build_runway_state(observation, previous=self.previous, config=self.config)
        if new_vision_observation:
            self.previous = observation
            self.last_processed_image_age_sequence = self.image_age_sequence
            self._commit_marker_generations()
        self.last_state = state
        payload = json.dumps(state.as_dict(), separators=(",", ":"), sort_keys=True)
        self.state_pub.publish(String(payload))
        self.valid_pub.publish(Bool(state.valid))
        self.quality_pub.publish(Float32(float("nan") if state.quality is None else state.quality))
        self.freshness_pub.publish(String(state.freshness))
        self.stability_pub.publish(String(state.stability))
        self.lateral_stability_pub.publish(String(state.lateral_stability))
        self.reason_pub.publish(String(state.validity_reason))
        self.edge_risk_pub.publish(String(state.lateral_edge_risk))


def main() -> None:
    rospy.init_node("runway_state_estimation")
    RunwayStateEstimationNode()
    rospy.spin()


if __name__ == "__main__":
    main()

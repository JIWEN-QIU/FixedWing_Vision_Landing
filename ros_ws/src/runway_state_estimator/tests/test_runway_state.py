import sys
import math
import json
from pathlib import Path
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

from runway_state import (
    RunwayStateConfig,
    VisionObservation,
    build_runway_state,
)
from runway_state_estimation import RunwayStateEstimationNode


def observation(**overrides):
    values = {
        "interface_valid": True,
        "heading_error_deg": 4.0,
        "lateral_error_runway_half_width": -0.30,
        "confidence": 0.8,
        "heading_source": "vanishing_point",
        "age_sec": 0.1,
    }
    values.update(overrides)
    return VisionObservation(**values)


class RunwayStateTest(unittest.TestCase):
    def test_valid_state_declares_signed_image_conventions(self):
        state = build_runway_state(observation(), previous=observation(heading_error_deg=3.5))
        self.assertTrue(state.valid)
        self.assertEqual("ok", state.validity_reason)
        self.assertEqual("fresh", state.freshness)
        self.assertEqual("stable", state.stability)
        self.assertEqual("stable", state.lateral_stability)
        self.assertEqual(2, state.schema_version)
        self.assertEqual("degrees", state.heading_units)
        self.assertEqual("runway_direction_right_of_image_center", state.positive_heading_convention)
        self.assertEqual("runway_center_right_of_image_center", state.positive_lateral_convention)

    def test_stale_observation_is_invalid(self):
        state = build_runway_state(observation(age_sec=0.6))
        self.assertFalse(state.valid)
        self.assertEqual("stale", state.freshness)
        self.assertEqual("vision_observation_stale", state.validity_reason)

    def test_malformed_freshness_input_fails_closed(self):
        state = build_runway_state(observation(age_sec="not-a-duration"))
        self.assertFalse(state.valid)
        self.assertEqual("missing", state.freshness)
        self.assertEqual("vision_observation_missing", state.validity_reason)

    def test_quality_threshold_and_missing_source_are_explicit(self):
        config = RunwayStateConfig(min_quality=0.9)
        low_quality = build_runway_state(observation(confidence=0.5), config=config)
        missing_source = build_runway_state(observation(heading_source=""))
        self.assertEqual("quality_below_minimum", low_quality.validity_reason)
        self.assertEqual("heading_source_unavailable", missing_source.validity_reason)

    def test_stability_compares_previous_observation(self):
        previous = observation(heading_error_deg=4.0, lateral_error_runway_half_width=0.1)
        stable = build_runway_state(observation(heading_error_deg=5.5, lateral_error_runway_half_width=0.15), previous)
        unstable = build_runway_state(observation(heading_error_deg=9.0, lateral_error_runway_half_width=0.25), previous)
        self.assertEqual("stable", stable.stability)
        self.assertEqual("unstable", unstable.stability)
        self.assertFalse(unstable.valid)
        self.assertEqual("heading_evidence_unstable", unstable.validity_reason)

    def test_first_heading_evidence_is_unavailable_until_a_stable_successor_arrives(self):
        first = build_runway_state(observation())
        self.assertFalse(first.valid)
        self.assertEqual("unknown", first.stability)
        self.assertEqual("heading_evidence_unavailable", first.validity_reason)

    def test_lateral_evidence_never_affects_heading_stability_or_freshness(self):
        previous = observation(lateral_error_runway_half_width=None)
        state = build_runway_state(
            observation(lateral_error_runway_half_width=None), previous=previous
        )
        self.assertTrue(state.valid)
        self.assertEqual("fresh", state.freshness)
        self.assertEqual("stable", state.stability)
        self.assertEqual("unknown", state.lateral_edge_risk)
        self.assertEqual("unknown", state.lateral_stability)

    def test_lateral_edge_risk_is_only_an_annotation(self):
        state = build_runway_state(
            observation(lateral_error_runway_half_width=0.9),
            previous=observation(lateral_error_runway_half_width=0.1),
        )
        self.assertTrue(state.valid)
        self.assertEqual("high", state.lateral_edge_risk)

    def test_missing_lateral_observation_does_not_gate_heading_validity(self):
        complete = build_runway_state(observation(), previous=observation())
        missing_lateral = build_runway_state(
            observation(lateral_error_runway_half_width=None),
            previous=observation(lateral_error_runway_half_width=None),
        )
        self.assertTrue(complete.valid)
        self.assertTrue(missing_lateral.valid)
        self.assertEqual("ok", missing_lateral.validity_reason)
        self.assertEqual("unknown", missing_lateral.lateral_edge_risk)
        self.assertEqual("unknown", missing_lateral.lateral_stability)

    def test_invalid_lateral_thresholds_are_unknown_risk_without_gating_heading(self):
        state = build_runway_state(
            observation(),
            previous=observation(),
            config=RunwayStateConfig(
                lateral_edge_caution_half_width=0.9,
                lateral_edge_high_half_width=0.6,
            ),
        )
        self.assertTrue(state.valid)
        self.assertEqual("ok", state.validity_reason)
        self.assertEqual("fresh", state.freshness)
        self.assertEqual("stable", state.stability)
        self.assertEqual("unknown", state.lateral_edge_risk)

    def test_non_numeric_lateral_thresholds_are_unknown_risk_without_gating_heading(self):
        state = build_runway_state(
            observation(),
            previous=observation(),
            config=RunwayStateConfig(lateral_edge_caution_half_width="near"),
        )
        self.assertTrue(state.valid)
        self.assertEqual("ok", state.validity_reason)
        self.assertEqual("unknown", state.lateral_edge_risk)

    def test_non_numeric_state_configuration_fails_closed(self):
        state = build_runway_state(
            observation(), previous=observation(), config=RunwayStateConfig(min_quality="high")
        )
        self.assertFalse(state.valid)
        self.assertEqual("runway_state_configuration_invalid", state.validity_reason)

    def test_malformed_ros_numeric_params_build_an_invalid_state_config(self):
        params = {
            "~min_quality": "high",
            "~max_age_sec": True,
        }
        with patch(
            "runway_state_estimation.rospy.get_param",
            side_effect=lambda name, default: params.get(name, default),
        ):
            config = RunwayStateEstimationNode._config_from_params()

        self.assertTrue(math.isnan(config.min_quality))
        self.assertTrue(math.isnan(config.max_age_sec))
        state = build_runway_state(observation(), previous=observation(), config=config)
        self.assertFalse(state.valid)
        self.assertEqual("runway_state_configuration_invalid", state.validity_reason)

    def test_invalid_publish_hz_remains_semantically_invalid_in_adapter_config(self):
        for value in ("fast", True, 0, -1.0):
            with self.subTest(value=value), patch(
                "runway_state_estimation.rospy.get_param",
                side_effect=lambda name, default: (
                    value if name == "~publish_hz" else default
                ),
            ):
                config = RunwayStateEstimationNode._config_from_params()

            state = build_runway_state(
                observation(), previous=observation(), config=config
            )
            self.assertFalse(state.valid)
            self.assertEqual("runway_state_configuration_invalid", state.validity_reason)

    def test_publish_emits_configuration_invalid_for_bad_publish_hz(self):
        class Publisher:
            def __init__(self):
                self.messages = []

            def publish(self, message):
                self.messages.append(message)

        node = RunwayStateEstimationNode.__new__(RunwayStateEstimationNode)
        node.config = RunwayStateConfig(publish_hz=0.0)
        node.interface_valid = True
        node.heading_error_deg = 4.0
        node.lateral_error = 0.2
        node.confidence = 0.8
        node.heading_source = "vanishing_point"
        node.image_age_sec = 0.1
        node.last_update = {
            "interface": 10.0,
            "heading": 10.0,
            "confidence": 10.0,
            "source": 10.0,
            "image_age": 10.0,
        }
        node.previous = observation()
        node.image_age_sequence = 1
        node.last_processed_image_age_sequence = 0
        node.last_state = None
        node.state_pub = Publisher()
        node.valid_pub = Publisher()
        node.quality_pub = Publisher()
        node.freshness_pub = Publisher()
        node.stability_pub = Publisher()
        node.lateral_stability_pub = Publisher()
        node.reason_pub = Publisher()
        node.edge_risk_pub = Publisher()

        with patch("runway_state_estimation.time.monotonic", return_value=10.1):
            node._publish(None)

        payload = json.loads(node.state_pub.messages[-1].data)
        self.assertFalse(payload["valid"])
        self.assertEqual("runway_state_configuration_invalid", payload["validity_reason"])

    def test_stale_lateral_callback_cannot_age_heading_observation(self):
        node = RunwayStateEstimationNode.__new__(RunwayStateEstimationNode)
        node.config = RunwayStateConfig(max_age_sec=0.5)
        node.interface_valid = True
        node.heading_error_deg = 4.0
        node.lateral_error = 0.9
        node.confidence = 0.8
        node.heading_source = "vanishing_point"
        node.image_age_sec = 0.1
        node.last_update = {
            "interface": 100.0,
            "heading": 100.0,
            "confidence": 100.0,
            "source": 100.0,
            "image_age": 100.0,
            "lateral": 90.0,
        }
        node.field_generation = {
            "interface": 2,
            "heading": 2,
            "confidence": 2,
            "source": 2,
            "image_age": 2,
            "lateral": 1,
        }
        node.last_committed_generation = {
            "interface": 1,
            "heading": 1,
            "confidence": 1,
            "source": 1,
            "lateral": 1,
        }
        node.image_age_sequence = 2
        node.last_processed_image_age_sequence = 1
        with patch("runway_state_estimation.time.monotonic", return_value=100.1):
            current = node._observation()

        state = build_runway_state(current, previous=observation())
        self.assertAlmostEqual(0.2, current.age_sec)
        self.assertIsNone(current.lateral_error_runway_half_width)
        self.assertTrue(state.valid)
        self.assertEqual("fresh", state.freshness)
        self.assertEqual("unknown", state.lateral_edge_risk)

    def test_marker_before_required_fields_fails_closed_until_one_complete_generation_arrives(self):
        node = RunwayStateEstimationNode.__new__(RunwayStateEstimationNode)
        node.config = RunwayStateConfig(max_age_sec=0.5)
        node.interface_valid = True
        node.heading_error_deg = 4.0
        node.lateral_error = 0.2
        node.confidence = 0.8
        node.heading_source = "vanishing_point"
        node.image_age_sec = 0.1
        node.last_update = {name: 10.0 for name in ("interface", "heading", "confidence", "source", "image_age", "lateral")}
        node.field_generation = {"interface": 2, "heading": 1, "confidence": 2, "source": 2, "image_age": 2, "lateral": 2}
        node.last_committed_generation = {"interface": 1, "heading": 1, "confidence": 1, "source": 1, "lateral": 1}
        node.image_age_sequence = 2
        node.last_processed_image_age_sequence = 1

        with patch("runway_state_estimation.time.monotonic", return_value=10.1):
            incomplete = node._observation()

        self.assertIsNone(incomplete.age_sec)
        self.assertIsNone(incomplete.lateral_error_runway_half_width)

        node.field_generation["heading"] = 2
        with patch("runway_state_estimation.time.monotonic", return_value=10.1):
            complete = node._observation()

        self.assertAlmostEqual(0.2, complete.age_sec)
        self.assertEqual(0.2, complete.lateral_error_runway_half_width)

    def test_replayed_lateral_is_excluded_from_next_marker(self):
        node = RunwayStateEstimationNode.__new__(RunwayStateEstimationNode)
        node.config = RunwayStateConfig(max_age_sec=0.5)
        node.interface_valid = True
        node.heading_error_deg = 4.0
        node.lateral_error = 0.9
        node.confidence = 0.8
        node.heading_source = "vanishing_point"
        node.image_age_sec = 0.1
        node.last_update = {name: 10.0 for name in ("interface", "heading", "confidence", "source", "image_age", "lateral")}
        node.field_generation = {name: 2 for name in ("interface", "heading", "confidence", "source", "image_age", "lateral")}
        node.last_committed_generation = {name: 1 for name in ("interface", "heading", "confidence", "source", "lateral")}
        node.last_committed_generation["lateral"] = 2
        node.image_age_sequence = 2
        node.last_processed_image_age_sequence = 1

        with patch("runway_state_estimation.time.monotonic", return_value=10.1):
            current = node._observation()

        self.assertAlmostEqual(0.2, current.age_sec)
        self.assertIsNone(current.lateral_error_runway_half_width)


if __name__ == "__main__":
    unittest.main()

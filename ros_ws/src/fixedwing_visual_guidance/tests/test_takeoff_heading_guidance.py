import sys
from pathlib import Path
import unittest
from unittest.mock import patch
import json

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

from takeoff_heading_guidance import GuidanceConfig, build_guidance
from takeoff_heading_guidance_node import TakeoffHeadingGuidanceNode


def runway_state(**overrides):
    state = {
        "schema_version": 2,
        "heading_error_deg": 4.0,
        "lateral_error_runway_half_width": -0.2,
        "heading_units": "degrees",
        "positive_heading_convention": "runway_direction_right_of_image_center",
        "positive_lateral_convention": "runway_center_right_of_image_center",
        "quality": 0.8,
        "source": "vanishing_point",
        "freshness": "fresh",
        "stability": "stable",
        "lateral_stability": "stable",
        "valid": True,
        "validity_reason": "ok",
        "lateral_edge_risk": "none",
    }
    state.update(overrides)
    return state


class TakeoffHeadingGuidanceTest(unittest.TestCase):
    def test_signed_visual_correction_matches_signed_heading_error(self):
        right = build_guidance(runway_state(heading_error_deg=3.0))
        left = build_guidance(runway_state(heading_error_deg=-3.0))
        self.assertTrue(right.available)
        self.assertEqual(3.0, right.visual_correction_deg)
        self.assertEqual(-3.0, left.visual_correction_deg)
        self.assertEqual(3.0, right.heading_error_deg)
        self.assertEqual(-3.0, left.heading_error_deg)
        self.assertEqual("rightward_image_alignment_correction", right.positive_correction_convention)

    def test_correction_is_bounded_and_smooth(self):
        config = GuidanceConfig(max_visual_correction_deg=5.0, smoothing_factor=0.25)
        first = build_guidance(runway_state(heading_error_deg=100.0), config=config)
        smooth = build_guidance(
            runway_state(heading_error_deg=-100.0),
            previous_correction_deg=first.visual_correction_deg,
            config=config,
        )
        self.assertEqual(5.0, first.visual_correction_deg)
        self.assertEqual(2.5, smooth.visual_correction_deg)
        self.assertLessEqual(abs(smooth.visual_correction_deg), 5.0)

    def test_invalid_stale_missing_and_unstable_states_are_unavailable(self):
        invalid = build_guidance(runway_state(valid=False, validity_reason="quality_below_minimum"))
        stale = build_guidance(runway_state(freshness="stale"))
        unstable = build_guidance(runway_state(stability="unstable"))
        missing = build_guidance(None)
        self.assertFalse(invalid.available)
        self.assertFalse(stale.available)
        self.assertFalse(unstable.available)
        self.assertFalse(missing.available)

    def test_malformed_context_and_negative_ratio_fail_closed(self):
        malformed_source = build_guidance(runway_state(source=[]))
        malformed_freshness = build_guidance(runway_state(freshness="current"))
        malformed_enum = build_guidance(runway_state(stability="maybe"))
        negative_ratio = build_guidance(
            runway_state(), config=GuidanceConfig(heading_to_correction_ratio=-1.0)
        )
        self.assertFalse(malformed_source.available)
        self.assertEqual("runway_state_context_invalid", malformed_source.availability_reason)
        self.assertFalse(malformed_enum.available)
        self.assertEqual("runway_state_context_invalid", malformed_enum.availability_reason)
        self.assertFalse(malformed_freshness.available)
        self.assertEqual("runway_state_context_invalid", malformed_freshness.availability_reason)
        self.assertFalse(negative_ratio.available)
        self.assertEqual("guidance_configuration_invalid", negative_ratio.availability_reason)

    def test_unhashable_freshness_and_stability_fail_closed_without_raising(self):
        malformed_states = (
            runway_state(freshness=[]),
            runway_state(freshness={"fresh": True}),
            runway_state(stability=[]),
            runway_state(stability={"stable": True}),
        )

        for state in malformed_states:
            with self.subTest(state=state):
                command = build_guidance(state)
                self.assertFalse(command.available)
                self.assertEqual("runway_state_context_invalid", command.availability_reason)

    def test_schema_reason_and_config_contracts_fail_closed(self):
        bool_version = build_guidance(runway_state(schema_version=True))
        old_version = build_guidance(runway_state(schema_version=1))
        inconsistent_reason = build_guidance(runway_state(valid=True, validity_reason="stale"))
        invalid_ok_reason = build_guidance(runway_state(valid=False, validity_reason="ok"))
        negative_maximum = build_guidance(
            runway_state(), config=GuidanceConfig(max_visual_correction_deg=-1.0)
        )
        oversmoothed = build_guidance(
            runway_state(), config=GuidanceConfig(smoothing_factor=1.1)
        )
        self.assertFalse(bool_version.available)
        self.assertFalse(old_version.available)
        self.assertEqual("runway_state_schema_unsupported", old_version.availability_reason)
        self.assertFalse(inconsistent_reason.available)
        self.assertFalse(invalid_ok_reason.available)
        self.assertFalse(negative_maximum.available)
        self.assertFalse(oversmoothed.available)

    def test_lateral_context_cannot_change_heading_guidance(self):
        baseline = build_guidance(runway_state())
        high_risk = build_guidance(
            runway_state(lateral_error_runway_half_width=0.98, lateral_edge_risk="high")
        )
        self.assertEqual(baseline.visual_correction_deg, high_risk.visual_correction_deg)
        self.assertEqual(baseline.available, high_risk.available)
        self.assertEqual("high", high_risk.lateral_edge_risk)

    def test_high_edge_risk_outward_correction_is_reported_without_arbitration(self):
        command = build_guidance(
            runway_state(
                heading_error_deg=-6.0,
                lateral_error_runway_half_width=0.95,
                lateral_edge_risk="high",
                lateral_stability="stable",
            )
        )
        self.assertTrue(command.available)
        self.assertEqual(-6.0, command.visual_correction_deg)
        self.assertEqual("high", command.lateral_edge_risk)
        self.assertFalse(command.edge_recovery_authorized)
        self.assertEqual("reduce_runway_heading_error_to_zero", command.target)

    def test_high_edge_risk_centre_seeking_correction_is_semantically_authorized(self):
        right_of_centre = build_guidance(
            runway_state(
                heading_error_deg=6.0,
                lateral_error_runway_half_width=0.95,
                lateral_edge_risk="high",
                lateral_stability="stable",
            )
        )
        left_of_centre = build_guidance(
            runway_state(
                heading_error_deg=-6.0,
                lateral_error_runway_half_width=-0.95,
                lateral_edge_risk="high",
                lateral_stability="stable",
            )
        )

        for command in (right_of_centre, left_of_centre):
            self.assertTrue(command.available)
            self.assertTrue(command.edge_recovery_authorized)
            self.assertEqual("high", command.lateral_edge_risk)

    def test_high_edge_risk_without_signed_lateral_evidence_is_not_authorized(self):
        zero = build_guidance(runway_state(
            heading_error_deg=6.0,
            lateral_error_runway_half_width=0.0,
            lateral_edge_risk="high",
        ))
        malformed = build_guidance(runway_state(
            heading_error_deg=6.0,
            lateral_error_runway_half_width={"unknown": "side"},
            lateral_edge_risk="high",
        ))
        self.assertFalse(zero.edge_recovery_authorized)
        self.assertFalse(malformed.edge_recovery_authorized)

    def test_high_edge_risk_requires_two_frame_stable_lateral_evidence(self):
        unstable = build_guidance(runway_state(
            heading_error_deg=6.0,
            lateral_error_runway_half_width=0.95,
            lateral_edge_risk="high",
            lateral_stability="unstable",
        ))
        unknown = build_guidance(runway_state(
            heading_error_deg=6.0,
            lateral_error_runway_half_width=0.95,
            lateral_edge_risk="high",
            lateral_stability="unknown",
        ))
        self.assertTrue(unstable.available)
        self.assertTrue(unknown.available)
        self.assertFalse(unstable.edge_recovery_authorized)
        self.assertFalse(unknown.edge_recovery_authorized)

    def test_malformed_lateral_risk_normalizes_without_affecting_guidance(self):
        baseline = build_guidance(runway_state())
        malformed = build_guidance(runway_state(lateral_edge_risk={"bad": "risk"}))
        missing = build_guidance(runway_state(lateral_edge_risk=None))
        self.assertTrue(malformed.available)
        self.assertTrue(missing.available)
        self.assertEqual(baseline.visual_correction_deg, malformed.visual_correction_deg)
        self.assertEqual(baseline.visual_correction_deg, missing.visual_correction_deg)
        self.assertEqual("unknown", malformed.lateral_edge_risk)
        self.assertEqual("unknown", missing.lateral_edge_risk)

    def test_malformed_lateral_error_is_normalized_as_context(self):
        baseline = build_guidance(runway_state())
        malformed = build_guidance(
            runway_state(lateral_error_runway_half_width={"bad": "lateral"}, lateral_edge_risk="high")
        )
        self.assertTrue(malformed.available)
        self.assertEqual(baseline.visual_correction_deg, malformed.visual_correction_deg)
        self.assertEqual("unknown", malformed.lateral_edge_risk)

    def test_absent_lateral_error_is_unknown_context_without_gating_guidance(self):
        baseline = build_guidance(runway_state())
        absent_lateral_state = {
            key: value
            for key, value in runway_state(lateral_edge_risk="high").items()
            if key != "lateral_error_runway_half_width"
        }
        absent = build_guidance(absent_lateral_state)

        self.assertTrue(absent.available)
        self.assertEqual(baseline.visual_correction_deg, absent.visual_correction_deg)
        self.assertEqual("unknown", absent.lateral_edge_risk)

    def test_lateral_convention_is_diagnostic_context_without_gating_guidance(self):
        baseline = build_guidance(runway_state())
        absent = build_guidance(
            {
                key: value
                for key, value in runway_state().items()
                if key != "positive_lateral_convention"
            }
        )
        malformed = build_guidance(runway_state(positive_lateral_convention={"bad": "sign"}))

        for command in (absent, malformed):
            self.assertTrue(command.available)
            self.assertEqual(baseline.availability_reason, command.availability_reason)
            self.assertEqual(baseline.visual_correction_deg, command.visual_correction_deg)
            self.assertEqual("none", command.lateral_edge_risk)

    def test_malformed_ros_numeric_params_build_a_fail_closed_command(self):
        params = {
            "~heading_to_correction_ratio": "right",
            "~max_visual_correction_deg": True,
        }
        with patch(
            "takeoff_heading_guidance_node.rospy.get_param",
            side_effect=lambda name, default: params.get(name, default),
        ):
            config = TakeoffHeadingGuidanceNode._config_from_params()

        command = build_guidance(runway_state(), config=config)
        self.assertFalse(command.available)
        self.assertEqual("guidance_configuration_invalid", command.availability_reason)

    def test_invalid_timing_params_remain_semantically_invalid_in_adapter_config(self):
        invalid_params = (
            ("~state_timeout_sec", "late"),
            ("~state_timeout_sec", True),
            ("~state_timeout_sec", -0.1),
            ("~publish_hz", "fast"),
            ("~publish_hz", True),
            ("~publish_hz", 0),
            ("~publish_hz", -1.0),
        )
        for name, value in invalid_params:
            with self.subTest(name=name, value=value), patch(
                "takeoff_heading_guidance_node.rospy.get_param",
                side_effect=lambda param, default: value if param == name else default,
            ):
                config = TakeoffHeadingGuidanceNode._config_from_params()

            command = build_guidance(runway_state(), config=config)
            self.assertFalse(command.available)
            self.assertEqual("guidance_configuration_invalid", command.availability_reason)

    def test_publish_passes_latest_state_to_builder_for_invalid_config(self):
        class Publisher:
            def __init__(self):
                self.messages = []

            def publish(self, message):
                self.messages.append(message)

        node = TakeoffHeadingGuidanceNode.__new__(TakeoffHeadingGuidanceNode)
        node.state = runway_state()
        node.state_received_at = 10.0
        node.state_timeout_sec = 0.75
        node.previous_correction_deg = None
        node.command_pub = Publisher()

        for config in (
            GuidanceConfig(heading_to_correction_ratio=-1.0),
            GuidanceConfig(max_visual_correction_deg=-1.0),
            GuidanceConfig(smoothing_factor=1.1),
        ):
            node.config = config
            with patch("takeoff_heading_guidance_node.time.monotonic", return_value=10.1):
                node._publish(None)
            command = json.loads(node.command_pub.messages[-1].data)
            self.assertFalse(command["available"])
            self.assertEqual("guidance_configuration_invalid", command["availability_reason"])

    def test_publish_uses_safe_timeout_only_without_repairing_bad_timing_config(self):
        class Publisher:
            def __init__(self):
                self.messages = []

            def publish(self, message):
                self.messages.append(message)

        for config in (
            GuidanceConfig(state_timeout_sec=-0.1),
            GuidanceConfig(publish_hz=0.0),
        ):
            with self.subTest(config=config):
                node = TakeoffHeadingGuidanceNode.__new__(TakeoffHeadingGuidanceNode)
                node.config = config
                node.state = runway_state()
                node.state_received_at = 10.0
                # This mirrors __init__'s safe local fallback; config remains
                # untouched and must be rejected by the pure builder.
                node.state_timeout_sec = 0.75
                node.previous_correction_deg = None
                node.command_pub = Publisher()

                with patch("takeoff_heading_guidance_node.time.monotonic", return_value=10.1):
                    node._publish(None)

                command = json.loads(node.command_pub.messages[-1].data)
                self.assertFalse(command["available"])
                self.assertEqual("guidance_configuration_invalid", command["availability_reason"])

    def test_publish_normalizes_malformed_lateral_error_without_gating_guidance(self):
        class Publisher:
            def __init__(self):
                self.messages = []

            def publish(self, message):
                self.messages.append(message)

        node = TakeoffHeadingGuidanceNode.__new__(TakeoffHeadingGuidanceNode)
        node.config = GuidanceConfig()
        node.state = runway_state(
            lateral_error_runway_half_width="not-a-number", lateral_edge_risk="high"
        )
        node.state_received_at = 10.0
        node.state_timeout_sec = 0.75
        node.previous_correction_deg = None
        node.command_pub = Publisher()

        with patch("takeoff_heading_guidance_node.time.monotonic", return_value=10.1):
            node._publish(None)

        command = json.loads(node.command_pub.messages[-1].data)
        self.assertTrue(command["available"])
        self.assertEqual(4.0, command["visual_correction_deg"])
        self.assertEqual("unknown", command["lateral_edge_risk"])


if __name__ == "__main__":
    unittest.main()

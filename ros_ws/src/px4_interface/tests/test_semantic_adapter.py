#!/usr/bin/env python3
"""Focused contract tests for the ROS-side Phase 3 semantic boundary."""

import math
from pathlib import Path
import sys
import unittest


SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPTS))

from semantic_adapter import (  # noqa: E402
    AdapterConfig,
    Px4HeadingStatus,
    SemanticAdapter,
    wrap_pi,
)


def valid_command(**changes):
    command = {
        "schema_version": 2,
        "available": True,
        "availability_reason": "ok",
        "heading_error_deg": -99.0,  # Diagnostic-only; never used for target creation.
        "visual_correction_deg": 10.0,
        "correction_units": "degrees",
        "positive_correction_convention": "rightward_image_alignment_correction",
        "target": "reduce_runway_heading_error_to_zero",
        "freshness": "fresh",
        "stability": "stable",
        "lateral_edge_risk": "none",
    }
    command.update(changes)
    return command


def fresh_status(**changes):
    status = {
        "px4_boot_nonce": 1234,
        "vehicle_heading_rad_ned": 3.10,
        "vehicle_heading_timestamp": 9_000_000,
        "received_monotonic_sec": 10.0,
    }
    status.update(changes)
    return Px4HeadingStatus(**status)


class SemanticAdapterTest(unittest.TestCase):
    def setUp(self):
        self.adapter = SemanticAdapter(AdapterConfig(calibrated_yaw_sign=1))

    def test_valid_input_maps_only_to_normalized_px4_heading_target(self):
        result = self.adapter.adapt(valid_command(), fresh_status(), 77, 1, 10.1)
        self.assertEqual(result.reason, "ok")
        self.assertIsNotNone(result.request)
        self.assertAlmostEqual(result.request.target_ground_heading_rad_ned, wrap_pi(3.10 + math.radians(10.0)))
        self.assertEqual(result.request.vehicle_heading_timestamp, 9_000_000)
        self.assertFalse(hasattr(result.request, "visual_correction_deg"))
        self.assertFalse(hasattr(result.request, "heading_error_deg"))

    def test_heading_error_cannot_replace_visual_correction(self):
        result = self.adapter.adapt(valid_command(visual_correction_deg=None), fresh_status(), 77, 1, 10.1)
        self.assertIsNone(result.request)
        self.assertEqual(result.reason, "guidance_visual_correction_invalid")

    def test_invalid_stale_nonfinite_and_uncalibrated_inputs_fail_closed(self):
        cases = [
            (valid_command(available=False), fresh_status(), "guidance_unavailable"),
            (valid_command(visual_correction_deg=float("nan")), fresh_status(), "guidance_visual_correction_invalid"),
            (valid_command(), fresh_status(received_monotonic_sec=9.0), "px4_heading_status_stale"),
            (valid_command(), fresh_status(vehicle_heading_rad_ned=float("inf")), "px4_heading_nonfinite"),
        ]
        for command, status, reason in cases:
            with self.subTest(reason=reason):
                result = self.adapter.adapt(command, status, 77, 1, 10.1)
                self.assertIsNone(result.request)
                self.assertEqual(result.reason, reason)
        uncalibrated = SemanticAdapter(AdapterConfig(calibrated_yaw_sign=0))
        result = uncalibrated.adapt(valid_command(), fresh_status(), 77, 1, 10.1)
        self.assertEqual(result.reason, "camera_to_px4_sign_uncalibrated")
        bad_config = SemanticAdapter(AdapterConfig(calibrated_yaw_sign=1, max_visual_correction_deg=float("nan")))
        result = bad_config.adapt(valid_command(), fresh_status(), 77, 1, 10.1)
        self.assertEqual(result.reason, "adapter_time_configuration_invalid")

    def test_px4_request_ttl_cannot_outlive_the_short_cached_advice_window(self):
        adapter = SemanticAdapter(
            AdapterConfig(
                calibrated_yaw_sign=1,
                cached_advice_timeout_sec=0.20,
                relative_ttl_us=200_001,
            )
        )
        result = adapter.adapt(valid_command(), fresh_status(), 77, 1, 10.1)
        self.assertIsNone(result.request)
        self.assertEqual(result.reason, "adapter_configuration_invalid")

    def test_high_risk_retains_exact_prior_request_without_new_target_or_sequence(self):
        original = self.adapter.adapt(valid_command(visual_correction_deg=4.0), fresh_status(), 77, 1, 10.0)
        self.assertIsNotNone(original.request)
        high = self.adapter.adapt(
            valid_command(lateral_edge_risk="high", visual_correction_deg=-12.0),
            fresh_status(vehicle_heading_rad_ned=-2.0, vehicle_heading_timestamp=9_000_001),
            88,
            2,
            10.1,
        )
        self.assertTrue(high.used_cached_advice)
        self.assertEqual(high.reason, "lateral_edge_risk_high_retained_request")
        self.assertEqual(high.request, original.request)
        self.assertEqual(high.request.sequence, 1)
        self.assertAlmostEqual(high.request.target_ground_heading_rad_ned, wrap_pi(3.10 + math.radians(4.0)))
        expired = self.adapter.adapt(valid_command(lateral_edge_risk="high"), fresh_status(), 77, 3, 10.21)
        self.assertIsNone(expired.request)
        self.assertEqual(expired.reason, "lateral_edge_risk_high_no_cached_advice")

    def test_high_risk_centre_recovery_can_create_a_new_semantic_request(self):
        result = self.adapter.adapt(
            valid_command(
                lateral_edge_risk="high",
                edge_recovery_authorized=True,
                visual_correction_deg=-6.0,
            ),
            fresh_status(), 77, 3, 10.1,
        )
        self.assertEqual(result.reason, "ok")
        self.assertFalse(result.used_cached_advice)
        self.assertIsNotNone(result.request)
        self.assertEqual(result.request.sequence, 3)
        self.assertEqual(result.request.lateral_edge_risk, 2)
        self.assertTrue(result.request.edge_recovery_authorized)
        self.assertFalse(hasattr(result.request, "lateral_error_runway_half_width"))

    def test_high_risk_recovery_authorization_must_be_a_boolean(self):
        result = self.adapter.adapt(
            valid_command(lateral_edge_risk="high", edge_recovery_authorized=1),
            fresh_status(), 77, 1, 10.1,
        )
        self.assertIsNone(result.request)
        self.assertEqual(result.reason, "guidance_edge_recovery_authorization_invalid")

    def test_sign_and_boundary_vectors(self):
        negative = SemanticAdapter(AdapterConfig(calibrated_yaw_sign=-1))
        result = negative.adapt(valid_command(visual_correction_deg=12.0), fresh_status(vehicle_heading_rad_ned=0.0), 77, 1, 10.1)
        self.assertAlmostEqual(result.request.target_ground_heading_rad_ned, -math.radians(12.0))
        self.assertEqual(wrap_pi(-math.pi), math.pi)

    def test_zero_sender_session_or_sequence_is_not_a_valid_execution_request(self):
        for session_id, sequence in ((0, 1), (77, 0)):
            result = self.adapter.adapt(valid_command(), fresh_status(), session_id, sequence, 10.1)
            self.assertIsNone(result.request)
            self.assertEqual(result.reason, "sender_session_or_sequence_invalid")


if __name__ == "__main__":
    unittest.main()

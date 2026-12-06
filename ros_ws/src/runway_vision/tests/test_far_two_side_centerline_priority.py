#!/usr/bin/env python3
from __future__ import annotations

import sys
import unittest
from pathlib import Path

import numpy as np


PACKAGE = Path(__file__).resolve().parents[1]
BUNDLE = PACKAGE / "models" / "fixed_wing_vm_bundle"
SCRIPTS = PACKAGE / "scripts"
sys.path.insert(0, str(BUNDLE))
sys.path.insert(0, str(SCRIPTS))

from control_interface import _far_two_side_support_stats  # noqa: E402
from runway_inference import stabilize_video_geometry  # noqa: E402
from utils import extract_mask_geometry  # noqa: E402


def _trend(source: str, x: float, reliable: int) -> dict:
    return {
        "available": True,
        "source": source,
        "support_points": max(reliable, 8),
        "reliable_support_points": reliable,
        "auxiliary_support_points": 0,
        "slope_x_per_y": 0.0,
        "intercept_x": x,
        "start": {"x": x, "y": 100.0},
        "end": {"x": x, "y": 479.0},
        "observed_start": {"x": x, "y": 100.0},
        "observed_end": {"x": x, "y": 220.0},
        "center": {"x": x, "y": 160.0},
        "ray_anchor": {"x": x, "y": 180.0},
        "ray_end": {"x": x, "y": 80.0},
        "projected_down_start": None,
        "projected_down_end": None,
    }


class FarTwoSideCenterlinePriorityTest(unittest.TestCase):
    def test_short_far_two_side_segment_beats_wide_single_side_fallback(self) -> None:
        mask = np.zeros((480, 640), dtype=np.uint8)
        for y in range(100, 113):
            left = 500 - 6 * (y - 100)
            right = 560 + 5 * (y - 100)
            mask[y, left : right + 1] = 1
        for y in range(113, 480):
            left = max(0, 428 - 2 * (y - 113))
            mask[y, left:640] = 1

        geometry = extract_mask_geometry(mask)

        self.assertEqual(geometry["trusted_trend"]["source"], "mask_centerline")
        self.assertGreaterEqual(geometry["trusted_trend"]["reliable_support_points"], 2)

    def test_control_support_stats_use_boundary_clipping_flags(self) -> None:
        geometry = {
            "centerline_analysis": {
                "samples": [
                    {
                        "y": float(y),
                        "touches_left": False,
                        "touches_right": False,
                        "span_ratio": 0.2,
                        "fill_ratio": 1.0,
                        "is_reliable": True,
                    }
                    for y in (100, 110, 120)
                ]
                + [
                    {
                        "y": 400.0,
                        "touches_left": True,
                        "touches_right": False,
                        "span_ratio": 0.7,
                        "fill_ratio": 1.0,
                        "is_reliable": False,
                    }
                ]
            }
        }

        stats = _far_two_side_support_stats(geometry, frame_height=480)

        self.assertTrue(stats["supported"])
        self.assertEqual(stats["row_count"], 3)
        self.assertEqual(stats["reliable_row_count"], 3)

    def test_reacquired_two_side_trend_is_not_blended_with_fallback(self) -> None:
        current = {
            "trusted_trend": _trend("mask_centerline", 220.0, reliable=2),
            "principal_direction": {"angle_deg": 75.0},
        }
        previous = {
            "trusted_trend": _trend("wide_single_side_centerline", 500.0, reliable=0),
            "principal_direction": {"angle_deg": 20.0},
        }

        stabilized = stabilize_video_geometry(current, previous)

        self.assertEqual(stabilized["trusted_trend"]["source"], "mask_centerline")
        self.assertEqual(stabilized["trusted_trend"]["ray_anchor"]["x"], 220.0)
        self.assertEqual(stabilized["trusted_trend"]["ray_end"]["x"], 220.0)


if __name__ == "__main__":
    unittest.main()

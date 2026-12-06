#!/usr/bin/env python3
from __future__ import annotations

import sys
import unittest
from collections import deque
from pathlib import Path

import numpy as np


BUNDLE = Path(__file__).resolve().parents[1] / "models" / "fixed_wing_vm_bundle"
sys.path.insert(0, str(BUNDLE))
from utils import extract_largest_connected_component  # noqa: E402


def reference(mask: np.ndarray) -> np.ndarray:
    binary = mask.astype(bool)
    visited = np.zeros_like(binary, dtype=bool)
    best: list[tuple[int, int]] = []
    height, width = binary.shape
    for y, x in np.argwhere(binary):
        if visited[y, x]:
            continue
        queue = deque([(int(y), int(x))])
        visited[y, x] = True
        component = []
        while queue:
            cy, cx = queue.popleft()
            component.append((cy, cx))
            for ny, nx in ((cy - 1, cx), (cy + 1, cx), (cy, cx - 1), (cy, cx + 1)):
                if 0 <= ny < height and 0 <= nx < width and binary[ny, nx] and not visited[ny, nx]:
                    visited[ny, nx] = True
                    queue.append((ny, nx))
        if len(component) > len(best):
            best = component
    result = np.zeros_like(binary, dtype=np.uint8)
    for y, x in best:
        result[y, x] = 1
    return result


class LargestConnectedComponentTest(unittest.TestCase):
    def test_matches_previous_four_connected_behavior(self) -> None:
        rng = np.random.default_rng(42)
        masks = [
            np.zeros((20, 30), np.uint8),
            np.ones((20, 30), np.uint8),
            np.eye(20, 30, dtype=np.uint8),
        ]
        masks.extend((rng.random((32, 48)) > 0.72).astype(np.uint8) for _ in range(20))
        for mask in masks:
            np.testing.assert_array_equal(extract_largest_connected_component(mask), reference(mask))

    def test_returns_binary_uint8(self) -> None:
        mask = np.zeros((12, 12), np.float32)
        mask[2:8, 3:9] = 7.5
        result = extract_largest_connected_component(mask)
        self.assertEqual(result.dtype, np.uint8)
        self.assertEqual(set(np.unique(result)), {0, 1})


if __name__ == "__main__":
    unittest.main()

#!/usr/bin/env python3

import importlib.util
import unittest
from pathlib import Path


SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "prepare_phase3_4x3_dataset_20260911.py"
SPEC = importlib.util.spec_from_file_location("phase3_prepare_20260911", SCRIPT)
MODULE = importlib.util.module_from_spec(SPEC)
assert SPEC.loader is not None
SPEC.loader.exec_module(MODULE)


class TemporallyStratifiedSplitTest(unittest.TestCase):
    def test_split_is_deterministic_disjoint_and_covers_every_time_bin(self):
        stems = [f"frame_{index:04d}" for index in range(210)]
        first, excluded_first = MODULE.assign_temporally_stratified_splits(stems)
        second, excluded_second = MODULE.assign_temporally_stratified_splits(stems)

        self.assertEqual(first, second)
        self.assertEqual(excluded_first, excluded_second)
        self.assertFalse(set(first).intersection(excluded_first))
        self.assertEqual(set(stems), set(first).union(excluded_first))
        self.assertEqual({"train", "val"}, set(first.values()))

        for bucket in MODULE.np.array_split(MODULE.np.arange(len(stems)), 10):
            bucket_splits = {first.get(stems[int(index)]) for index in bucket}
            self.assertIn("train", bucket_splits)
            self.assertIn("val", bucket_splits)

    def test_expected_counts_for_all_source_sizes(self):
        expected = {
            210: {"train": 150, "val": 40, "excluded": 20},
            310: {"train": 230, "val": 60, "excluded": 20},
            155: {"train": 105, "val": 30, "excluded": 20},
        }
        for size, counts in expected.items():
            with self.subTest(size=size):
                stems = [f"frame_{index:04d}" for index in range(size)]
                assignments, excluded = MODULE.assign_temporally_stratified_splits(stems)
                self.assertEqual(counts["train"], sum(value == "train" for value in assignments.values()))
                self.assertEqual(counts["val"], sum(value == "val" for value in assignments.values()))
                self.assertEqual(counts["excluded"], len(excluded))

    def test_validation_has_one_sample_guard_from_training(self):
        stems = [f"frame_{index:04d}" for index in range(210)]
        assignments, _ = MODULE.assign_temporally_stratified_splits(stems)
        train_indices = {index for index, stem in enumerate(stems) if assignments.get(stem) == "train"}
        val_indices = {index for index, stem in enumerate(stems) if assignments.get(stem) == "val"}
        self.assertTrue(all(abs(train - val) > 1 for train in train_indices for val in val_indices))


if __name__ == "__main__":
    unittest.main()

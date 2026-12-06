#!/usr/bin/env python3
"""Verify the generated Phase 3 dataset manifest and split artifact."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--dataset", type=Path, required=True)
    args = parser.parse_args()
    rows = list(csv.DictReader((args.dataset / "manifest.csv").open(encoding="utf-8")))
    summary = json.loads((args.dataset / "dataset_summary.json").read_text(encoding="utf-8"))
    guards = [
        Path(line).stem
        for line in (args.dataset / "excluded_temporal_guard.txt").read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]

    stems = [row["stem"] for row in rows]
    if len(stems) != len(set(stems)):
        raise RuntimeError("duplicate stems in manifest")
    if set(stems).intersection(guards):
        raise RuntimeError("guard samples leaked into manifest")

    image_hashes_by_split: dict[str, set[str]] = defaultdict(set)
    for row in rows:
        for relpath, expected_hash in (
            (row["image_relpath"], row["image_sha256"]),
            (row["mask_relpath"], row["mask_sha256"]),
        ):
            path = args.dataset / relpath
            if not path.is_file() or sha256(path) != expected_hash:
                raise RuntimeError(f"missing or hash-mismatched artifact: {path}")
        image_hashes_by_split[row["split"]].add(row["image_sha256"])
    if image_hashes_by_split["train"].intersection(image_hashes_by_split["val"]):
        raise RuntimeError("identical image content appears in train and val")

    counts = Counter((row["split"], row["kind"]) for row in rows)
    for split in ("train", "val"):
        for kind in ("positive", "negative"):
            if counts[(split, kind)] != int(summary[split][kind]):
                raise RuntimeError(f"summary count mismatch for {split}/{kind}")

    expected_total = int(summary["annotated_positive"]) + int(summary["retained_negative"])
    if len(rows) + len(guards) != expected_total:
        raise RuntimeError("manifest plus temporal guards does not conserve retained samples")

    source_by_prefix = {Path(row["source_video"]).stem: row["source_video"] for row in rows}
    timeline: dict[str, list[tuple[int, str]]] = defaultdict(list)
    for row in rows:
        timeline[row["source_video"]].append((int(row["source_frame_index"]), row["split"]))
    for stem in guards:
        matched = [video for prefix, video in source_by_prefix.items() if stem.startswith(prefix + "__")]
        if len(matched) != 1:
            raise RuntimeError(f"cannot map guard stem to source video: {stem}")
        marker = "__f"
        frame_index = int(stem.split(marker, 1)[1].split("__", 1)[0])
        timeline[matched[0]].append((frame_index, "guard"))

    time_bins = int(summary["split_configuration"]["time_bins"])
    coverage = {}
    for video, samples in sorted(timeline.items()):
        ordered = sorted(samples)
        bucket_counts = []
        for bucket in np.array_split(np.arange(len(ordered)), time_bins):
            bucket_splits = Counter(ordered[int(index)][1] for index in bucket)
            if not {"train", "val"}.issubset(bucket_splits):
                raise RuntimeError(f"missing train/val coverage in {video} bucket {len(bucket_counts)}")
            bucket_counts.append(dict(bucket_splits))
        coverage[video] = bucket_counts

    report = {
        "valid": True,
        "manifest_rows": len(rows),
        "temporal_guards": len(guards),
        "counts": {f"{split}_{kind}": count for (split, kind), count in sorted(counts.items())},
        "per_video_time_bin_coverage": coverage,
    }
    print(json.dumps(report, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()

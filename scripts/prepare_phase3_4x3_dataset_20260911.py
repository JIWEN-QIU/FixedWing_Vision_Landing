#!/usr/bin/env python3
"""Prepare the 2026-09-11 Phase 3 CVAT export for reproducible training."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import shutil
import zipfile
from pathlib import Path

import cv2
import numpy as np


RUNWAY_RGB = np.array([138, 179, 232], dtype=np.uint8)
POSITIVE_VIDEOS = {
    "phase3_corrected_20260911-181230.mp4",
    "phase3_corrected_20260911-181503.mp4",
}
NEGATIVE_VIDEO = "phase3_corrected_20260911-182025.mp4"


def assign_temporally_stratified_splits(
    stems: list[str],
    val_fraction: float = 0.20,
    time_bins: int = 10,
    guard_samples: int = 1,
) -> tuple[dict[str, str], list[str]]:
    """Assign train/val across the full ordered timeline with a purge guard.

    ``stems`` must already be ordered by source timestamp.  Each contiguous time
    bin contributes a centered validation block, training samples on both sides,
    and an explicit guard around validation to reduce adjacent-frame leakage.
    """
    if not 0.0 < val_fraction < 0.5:
        raise ValueError("val_fraction must be in (0, 0.5)")
    if time_bins < 1:
        raise ValueError("time_bins must be positive")
    if guard_samples < 0:
        raise ValueError("guard_samples must be non-negative")
    if len(stems) < 3:
        raise ValueError("at least three ordered samples are required")

    assignments: dict[str, str] = {}
    excluded: list[str] = []
    for indices in np.array_split(np.arange(len(stems)), min(time_bins, len(stems))):
        bucket = [int(index) for index in indices]
        if not bucket:
            continue
        val_count = max(1, int(round(len(bucket) * val_fraction)))
        max_val_count = max(1, len(bucket) - 2)
        val_count = min(val_count, max_val_count)
        val_start = bucket[0] + (len(bucket) - val_count) // 2
        val_indices = set(range(val_start, val_start + val_count))
        guard_indices = {
            index
            for val_index in val_indices
            for index in range(val_index - guard_samples, val_index + guard_samples + 1)
            if bucket[0] <= index <= bucket[-1] and index not in val_indices
        }
        for index in bucket:
            stem = stems[index]
            if index in val_indices:
                assignments[stem] = "val"
            elif index in guard_indices:
                excluded.append(stem)
            else:
                assignments[stem] = "train"

    if not {"train", "val"}.issubset(set(assignments.values())):
        raise RuntimeError("temporal split must contain both train and val samples")
    return assignments, excluded


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--source-dataset", type=Path, required=True)
    parser.add_argument("--cvat-zip", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--val-fraction", type=float, default=0.20)
    parser.add_argument("--time-bins", type=int, default=10)
    parser.add_argument("--guard-samples", type=int, default=1)
    args = parser.parse_args()

    if args.output_dir.exists():
        raise RuntimeError(f"refusing to overwrite existing output: {args.output_dir}")
    if not 0.0 < args.val_fraction < 0.5:
        raise ValueError("val-fraction must be in (0, 0.5)")

    source_manifest_rows = list(
        csv.DictReader((args.source_dataset / "manifest.csv").open(encoding="utf-8"))
    )
    source_manifest = {
        Path(row["image_relpath"]).stem: row for row in source_manifest_rows
    }
    positive_images = {
        path.stem: path
        for path in (args.source_dataset / "images" / "positive").glob("*.png")
    }
    negative_images = sorted(
        (args.source_dataset / "images" / "negative").glob("*.png"),
        key=lambda path: float(source_manifest[path.stem]["timestamp_sec"]),
    )

    extracted = args.output_dir / ".cvat"
    extracted.mkdir(parents=True)
    with zipfile.ZipFile(args.cvat_zip) as archive:
        archive.extractall(extracted)
    cvat_masks = {
        path.stem: path for path in (extracted / "SegmentationClass").glob("*.png")
    }

    missing = sorted(set(positive_images) - set(cvat_masks))
    extra = sorted(set(cvat_masks) - set(positive_images))
    if missing or extra:
        raise RuntimeError(
            f"CVAT/image mismatch: missing={missing[:5]} extra={extra[:5]}"
        )

    rows: list[dict[str, str]] = []
    invalid: list[str] = []

    def append_row(stem: str, split: str, kind: str, image_out: Path, mask_out: Path) -> None:
        metadata = source_manifest[stem]
        rows.append({
            "stem": stem,
            "split": split,
            "kind": kind,
            "source_video": metadata["source_video"],
            "source_frame_index": metadata["source_frame_index"],
            "timestamp_sec": metadata["timestamp_sec"],
            "image_relpath": str(image_out.relative_to(args.output_dir)),
            "mask_relpath": str(mask_out.relative_to(args.output_dir)),
            "image_sha256": sha256(image_out),
            "mask_sha256": sha256(mask_out),
        })

    positive_stems_by_video: dict[str, list[str]] = {video: [] for video in POSITIVE_VIDEOS}
    for stem in cvat_masks:
        source_video = source_manifest[stem]["source_video"]
        if source_video not in POSITIVE_VIDEOS:
            raise RuntimeError(f"unexpected positive source video: {source_video}")
        positive_stems_by_video[source_video].append(stem)
    positive_split: dict[str, str] = {}
    temporal_guard_stems: list[str] = []
    for source_video, stems in positive_stems_by_video.items():
        ordered = sorted(stems, key=lambda stem: float(source_manifest[stem]["timestamp_sec"]))
        split_map, excluded = assign_temporally_stratified_splits(
            ordered,
            val_fraction=args.val_fraction,
            time_bins=args.time_bins,
            guard_samples=args.guard_samples,
        )
        positive_split.update(split_map)
        temporal_guard_stems.extend(excluded)

    for stem in sorted(positive_split):
        image_path = positive_images[stem]
        image = cv2.imread(str(image_path), cv2.IMREAD_COLOR)
        bgr_mask = cv2.imread(str(cvat_masks[stem]), cv2.IMREAD_COLOR)
        if image is None or image.shape != (480, 640, 3):
            invalid.append(f"{stem}: invalid 640x480 source image")
            continue
        if bgr_mask is None or bgr_mask.shape != (480, 640, 3):
            invalid.append(f"{stem}: invalid 640x480 mask")
            continue
        rgb_mask = cv2.cvtColor(bgr_mask, cv2.COLOR_BGR2RGB)
        is_background = np.all(rgb_mask == 0, axis=2)
        is_runway = np.all(rgb_mask == RUNWAY_RGB, axis=2)
        unknown = int((~(is_background | is_runway)).sum())
        if unknown:
            invalid.append(f"{stem}: {unknown} pixels outside CVAT palette")
            continue
        binary = is_runway.astype(np.uint8) * 255
        if not binary.any():
            invalid.append(f"{stem}: empty positive mask")
            continue

        split = positive_split[stem]
        image_out = args.output_dir / "images" / split / f"{stem}.png"
        mask_out = args.output_dir / "masks" / split / f"{stem}.png"
        image_out.parent.mkdir(parents=True, exist_ok=True)
        mask_out.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(image_path, image_out)
        if not cv2.imwrite(str(mask_out), binary, [cv2.IMWRITE_PNG_COMPRESSION, 3]):
            raise RuntimeError(f"failed to write {mask_out}")
        append_row(stem, split, "positive", image_out, mask_out)

    if invalid:
        raise RuntimeError("invalid annotations:\n" + "\n".join(invalid))

    negative_split, excluded_negative = assign_temporally_stratified_splits(
        [path.stem for path in negative_images],
        val_fraction=args.val_fraction,
        time_bins=args.time_bins,
        guard_samples=args.guard_samples,
    )
    temporal_guard_stems.extend(excluded_negative)
    for image_path in negative_images:
        stem = image_path.stem
        if stem not in negative_split:
            continue
        metadata = source_manifest[stem]
        if metadata["source_video"] != NEGATIVE_VIDEO:
            raise RuntimeError(f"unexpected negative source video: {metadata['source_video']}")
        split = negative_split[stem]
        source_mask = args.source_dataset / "masks" / "negative" / image_path.name
        mask = cv2.imread(str(source_mask), cv2.IMREAD_GRAYSCALE)
        if mask is None or mask.shape != (480, 640) or np.any(mask):
            raise RuntimeError(f"negative mask must be all-black 640x480: {source_mask}")
        image = cv2.imread(str(image_path), cv2.IMREAD_COLOR)
        if image is None or image.shape != (480, 640, 3):
            raise RuntimeError(f"invalid negative image: {image_path}")
        image_out = args.output_dir / "images" / split / image_path.name
        mask_out = args.output_dir / "masks" / split / image_path.name
        image_out.parent.mkdir(parents=True, exist_ok=True)
        mask_out.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(image_path, image_out)
        shutil.copy2(source_mask, mask_out)
        append_row(stem, split, "negative", image_out, mask_out)

    shutil.rmtree(extracted)
    fields = list(rows[0])
    with (args.output_dir / "manifest.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fields)
        writer.writeheader()
        writer.writerows(sorted(rows, key=lambda row: (row["split"], row["kind"], row["stem"])))

    all_negative_stems = {
        Path(row["image_relpath"]).stem
        for row in source_manifest_rows
        if row["class"] == "negative"
    }
    retained_negative_stems = {path.stem for path in negative_images}
    removed_negatives = sorted(all_negative_stems - retained_negative_stems)
    (args.output_dir / "excluded_by_user.txt").write_text(
        "\n".join(f"{stem}.png" for stem in removed_negatives) + "\n",
        encoding="utf-8",
    )
    (args.output_dir / "excluded_temporal_guard.txt").write_text(
        "\n".join(f"{stem}.png" for stem in sorted(temporal_guard_stems)) + "\n",
        encoding="utf-8",
    )

    counts = {
        split: {
            kind: sum(row["split"] == split and row["kind"] == kind for row in rows)
            for kind in ("positive", "negative")
        }
        for split in ("train", "val")
    }
    summary = {
        "native_geometry": [640, 480],
        "native_aspect_ratio": "4:3",
        "training_geometry": [320, 240],
        "training_aspect_ratio": "4:3",
        "annotated_positive": len(cvat_masks),
        "retained_negative": len(negative_images),
        "excluded_by_user": len(removed_negatives),
        "excluded_temporal_guard": len(temporal_guard_stems),
        "split_configuration": {
            "method": (
                f"per-video {args.time_bins}-bin centered temporal validation with purge guard"
            ),
            "val_fraction": args.val_fraction,
            "time_bins": args.time_bins,
            "guard_samples": args.guard_samples,
        },
        "train": {
            **counts["train"],
            "source_policy": "all three videos contribute training samples across every time bin",
        },
        "val": {
            **counts["val"],
            "source_policy": "all three videos contribute centered validation blocks across every time bin",
        },
        "limitations": [
            "Validation is a purged temporal development monitor drawn from the same videos as training.",
            "It is intentionally distributed across each timeline and is not an independent scene test.",
            "This is a model-candidate validation set, not independent real-flight safety evidence.",
        ],
    }
    (args.output_dir / "dataset_summary.json").write_text(
        json.dumps(summary, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )
    print(json.dumps(summary, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()

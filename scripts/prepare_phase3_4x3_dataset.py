#!/usr/bin/env python3
"""Prepare the CVAT Phase 3 export without modifying the source dataset."""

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
TRAIN_VIDEO = "phase3_corrected_20260904-161834.mp4"
VAL_VIDEO = "phase3_corrected_20260904-161638.mp4"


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
    args = parser.parse_args()

    if args.output_dir.exists():
        raise RuntimeError(f"refusing to overwrite existing output: {args.output_dir}")

    source_images = {
        path.stem: path for path in (args.source_dataset / "images" / "positive").glob("*.png")
    }
    source_manifest = {
        Path(row["image_relpath"]).stem: row
        for row in csv.DictReader((args.source_dataset / "manifest.csv").open())
    }

    extracted = args.output_dir / ".cvat"
    extracted.mkdir(parents=True)
    with zipfile.ZipFile(args.cvat_zip) as archive:
        archive.extractall(extracted)
    cvat_masks = {path.stem: path for path in (extracted / "SegmentationClass").glob("*.png")}

    missing = sorted(set(source_images) - set(cvat_masks))
    extra = sorted(set(cvat_masks) - set(source_images))
    if extra:
        raise RuntimeError(f"CVAT export contains unknown masks: {extra[:5]}")

    rows: list[dict[str, str]] = []
    invalid: list[str] = []
    for stem in sorted(cvat_masks):
        image_path = source_images[stem]
        rgb_mask = cv2.cvtColor(cv2.imread(str(cvat_masks[stem])), cv2.COLOR_BGR2RGB)
        image = cv2.imread(str(image_path), cv2.IMREAD_COLOR)
        if image is None or image.shape != (480, 640, 3):
            invalid.append(f"{stem}: invalid source image")
            continue
        if rgb_mask is None or rgb_mask.shape != (480, 640, 3):
            invalid.append(f"{stem}: invalid mask")
            continue
        is_background = np.all(rgb_mask == 0, axis=2)
        is_runway = np.all(rgb_mask == RUNWAY_RGB, axis=2)
        unknown = int((~(is_background | is_runway)).sum())
        if unknown:
            invalid.append(f"{stem}: {unknown} pixels outside CVAT palette")
            continue
        binary = (is_runway.astype(np.uint8) * 255)
        if not binary.any():
            invalid.append(f"{stem}: empty positive mask")
            continue

        metadata = source_manifest[stem]
        source_video = metadata["source_video"]
        if source_video == TRAIN_VIDEO:
            split = "train"
        elif source_video == VAL_VIDEO:
            split = "val"
        else:
            raise RuntimeError(f"unexpected positive source video: {source_video}")

        image_out = args.output_dir / "images" / split / f"{stem}.png"
        mask_out = args.output_dir / "masks" / split / f"{stem}.png"
        image_out.parent.mkdir(parents=True, exist_ok=True)
        mask_out.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(image_path, image_out)
        if not cv2.imwrite(str(mask_out), binary, [cv2.IMWRITE_PNG_COMPRESSION, 3]):
            raise RuntimeError(f"failed to write {mask_out}")
        rows.append({
            "stem": stem,
            "split": split,
            "kind": "positive",
            "source_video": source_video,
            "timestamp_sec": metadata["timestamp_sec"],
            "image_relpath": str(image_out.relative_to(args.output_dir)),
            "mask_relpath": str(mask_out.relative_to(args.output_dir)),
            "image_sha256": sha256(image_out),
            "mask_sha256": sha256(mask_out),
        })

    if invalid:
        raise RuntimeError("invalid annotations:\n" + "\n".join(invalid))

    negatives = sorted((args.source_dataset / "images" / "negative").glob("*.png"))
    for index, image_path in enumerate(negatives):
        split = "train" if index < 6 else "val"
        stem = image_path.stem
        mask_path = args.source_dataset / "masks" / "negative" / image_path.name
        image_out = args.output_dir / "images" / split / image_path.name
        mask_out = args.output_dir / "masks" / split / image_path.name
        image_out.parent.mkdir(parents=True, exist_ok=True)
        mask_out.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(image_path, image_out)
        shutil.copy2(mask_path, mask_out)
        metadata = source_manifest[stem]
        rows.append({
            "stem": stem,
            "split": split,
            "kind": "negative",
            "source_video": metadata["source_video"],
            "timestamp_sec": metadata["timestamp_sec"],
            "image_relpath": str(image_out.relative_to(args.output_dir)),
            "mask_relpath": str(mask_out.relative_to(args.output_dir)),
            "image_sha256": sha256(image_out),
            "mask_sha256": sha256(mask_out),
        })

    shutil.rmtree(extracted)
    fields = list(rows[0])
    with (args.output_dir / "manifest.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fields)
        writer.writeheader()
        writer.writerows(sorted(rows, key=lambda row: (row["split"], row["kind"], row["stem"])))

    (args.output_dir / "excluded_unannotated.txt").write_text(
        "\n".join(f"{stem}.png" for stem in missing) + "\n", encoding="utf-8"
    )
    summary = {
        "native_geometry": [640, 480],
        "training_geometry": [320, 240],
        "annotated_positive": len(cvat_masks),
        "negative": len(negatives),
        "excluded_unannotated": len(missing),
        "train": {
            "positive": sum(row["split"] == "train" and row["kind"] == "positive" for row in rows),
            "negative": sum(row["split"] == "train" and row["kind"] == "negative" for row in rows),
            "source_policy": "positive video 161834; first 6 chronological smoke negatives",
        },
        "val": {
            "positive": sum(row["split"] == "val" and row["kind"] == "positive" for row in rows),
            "negative": sum(row["split"] == "val" and row["kind"] == "negative" for row in rows),
            "source_policy": "positive video 161638; last 2 chronological smoke negatives",
        },
        "limitations": [
            "Validation positives are source-video separated but were recorded in the same site/session family.",
            "All eight negative frames come from one short indoor smoke video.",
            "This dataset supports a fast candidate model, not an independent safety/generalization claim.",
        ],
    }
    (args.output_dir / "dataset_summary.json").write_text(
        json.dumps(summary, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )
    print(json.dumps(summary, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()

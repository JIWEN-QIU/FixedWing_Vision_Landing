#!/usr/bin/env python3
"""Compare candidate checkpoints on far-field runway coverage.

The aggregate runway mask is dominated by near-field pixels.  This evaluator
therefore reports recall in the upper 35 percent of each annotated runway's
vertical span and the top-edge error of the mask that Phase 3 geometry uses.
"""

from __future__ import annotations

import argparse
import csv
import importlib.util
import json
import statistics
import sys
from pathlib import Path

import cv2
import numpy as np
import torch


ROOT = Path(__file__).resolve().parents[1]
INFERENCE_PATH = ROOT / "ros_ws/src/runway_vision/scripts/runway_inference.py"
SPEC = importlib.util.spec_from_file_location("phase3_far_field_inference", INFERENCE_PATH)
MODULE = importlib.util.module_from_spec(SPEC)
assert SPEC and SPEC.loader
sys.modules[SPEC.name] = MODULE
SPEC.loader.exec_module(MODULE)


def safe_mean(values: list[float]) -> float:
    return float(statistics.mean(values)) if values else 0.0


def safe_median(values: list[float]) -> float:
    return float(statistics.median(values)) if values else 0.0


def evaluate_checkpoint(
    dataset: Path,
    checkpoint: Path,
    thresholds: list[float],
) -> dict:
    engine = MODULE.RunwayInferenceEngine(MODULE.RunwayInferenceConfig(
        checkpoint_path=str(checkpoint),
        device="cpu",
        threshold=thresholds[0],
        mask_cleaning="off",
        temporal_smoothing=False,
        build_overlay=False,
        return_mask=False,
        inference_width=320,
        inference_height=240,
    ))
    rows = list(csv.DictReader((dataset / "manifest.csv").open(encoding="utf-8")))
    records: dict[float, list[dict[str, float | str]]] = {value: [] for value in thresholds}

    for row in rows:
        frame = cv2.imread(str(dataset / row["image_relpath"]), cv2.IMREAD_COLOR)
        truth = cv2.imread(str(dataset / row["mask_relpath"]), cv2.IMREAD_GRAYSCALE) >= 128
        probability = engine.infer(frame)["prob_map"]

        for threshold in thresholds:
            raw_small = (probability >= threshold).astype(np.uint8)
            raw = cv2.resize(raw_small, (frame.shape[1], frame.shape[0]), interpolation=cv2.INTER_NEAREST)
            clean = MODULE.clean_mask_by_bottom_anchor(raw)
            record: dict[str, float | str] = {
                "kind": row["kind"],
                "split": row["split"],
                "source_video": row["source_video"],
                "raw_fp_ratio": float(raw.mean()) if row["kind"] == "negative" else 0.0,
                "clean_fp_ratio": float(clean.mean()) if row["kind"] == "negative" else 0.0,
            }
            if row["kind"] == "positive":
                ys = np.flatnonzero(truth.any(axis=1))
                if ys.size == 0:
                    raise RuntimeError(f"positive row has empty mask: {row['stem']}")
                truth_top, truth_bottom = int(ys[0]), int(ys[-1])
                far_bottom = truth_top + max(1, int(round(0.35 * (truth_bottom - truth_top + 1))))
                far_truth = truth.copy()
                far_truth[far_bottom + 1 :] = False
                far_pixels = max(1, int(far_truth.sum()))
                pred_ys = np.flatnonzero(clean.any(axis=1))
                record.update({
                    "full_raw_recall": float((raw.astype(bool) & truth).sum() / max(1, truth.sum())),
                    "full_clean_recall": float((clean.astype(bool) & truth).sum() / max(1, truth.sum())),
                    "far_raw_recall": float((raw.astype(bool) & far_truth).sum() / far_pixels),
                    "far_clean_recall": float((clean.astype(bool) & far_truth).sum() / far_pixels),
                    "clean_top_error_px": float(frame.shape[0] if pred_ys.size == 0 else int(pred_ys[0]) - truth_top),
                })
            records[threshold].append(record)

    summaries = []
    for threshold, threshold_records in records.items():
        positives = [item for item in threshold_records if item["kind"] == "positive"]
        negatives = [item for item in threshold_records if item["kind"] == "negative"]
        for scope, scoped in (
            ("all", positives),
            ("train", [item for item in positives if item["split"] == "train"]),
            ("val", [item for item in positives if item["split"] == "val"]),
        ):
            summaries.append({
                "threshold": threshold,
                "scope": scope,
                "positive_frames": len(scoped),
                "full_raw_recall_mean": safe_mean([float(item["full_raw_recall"]) for item in scoped]),
                "full_clean_recall_mean": safe_mean([float(item["full_clean_recall"]) for item in scoped]),
                "far_raw_recall_mean": safe_mean([float(item["far_raw_recall"]) for item in scoped]),
                "far_clean_recall_mean": safe_mean([float(item["far_clean_recall"]) for item in scoped]),
                "clean_top_error_px_median": safe_median([float(item["clean_top_error_px"]) for item in scoped]),
                "negative_frames": len(negatives) if scope == "all" else 0,
                "negative_raw_fp_ratio_max": max(
                    [float(item["raw_fp_ratio"]) for item in negatives], default=0.0
                ) if scope == "all" else 0.0,
                "negative_clean_fp_ratio_max": max(
                    [float(item["clean_fp_ratio"]) for item in negatives], default=0.0
                ) if scope == "all" else 0.0,
            })
    return {"checkpoint": str(checkpoint), "summaries": summaries}


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--dataset", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--threads", type=int, default=8)
    parser.add_argument("--threshold", action="append", type=float, required=True)
    parser.add_argument("checkpoints", nargs="+", type=Path)
    args = parser.parse_args()
    torch.set_num_threads(args.threads)

    report = {
        "metric_definition": {
            "far_field": "upper 35 percent of each annotated runway vertical span",
            "clean_mask": "the bottom-anchor connected mask used by Phase 3 geometry",
            "top_error_px": "predicted top row minus annotated top row; positive means missed far end",
        },
        "results": [
            evaluate_checkpoint(args.dataset, checkpoint, args.threshold)
            for checkpoint in args.checkpoints
        ],
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()

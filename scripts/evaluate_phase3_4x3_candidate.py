#!/usr/bin/env python3
"""Evaluate a candidate through the actual Phase 3 inference/control engine."""

from __future__ import annotations

import argparse
import csv
import importlib.util
import json
import statistics
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import torch


ROOT = Path(__file__).resolve().parents[1]
INFERENCE_PATH = ROOT / "ros_ws/src/runway_vision/scripts/runway_inference.py"
SPEC = importlib.util.spec_from_file_location("phase3_runway_inference", INFERENCE_PATH)
MODULE = importlib.util.module_from_spec(SPEC)
assert SPEC and SPEC.loader
sys.modules[SPEC.name] = MODULE
SPEC.loader.exec_module(MODULE)


def percentile(values: list[float], q: float) -> float:
    return float(np.percentile(np.asarray(values, dtype=np.float64), q))


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--dataset", type=Path, required=True)
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--threads", type=int, default=4)
    parser.add_argument("--threshold", type=float, default=None)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)
    torch.set_num_threads(args.threads)

    engine = MODULE.RunwayInferenceEngine(MODULE.RunwayInferenceConfig(
        checkpoint_path=str(args.checkpoint),
        device="cpu",
        threshold=args.threshold,
        mask_cleaning="bottom_anchor",
        temporal_smoothing=False,
        build_overlay=True,
        return_mask=True,
        inference_width=320,
        inference_height=240,
    ))
    rows = [row for row in csv.DictReader((args.dataset / "manifest.csv").open()) if row["split"] == "val"]
    positives = [row for row in rows if row["kind"] == "positive"]
    negatives = [row for row in rows if row["kind"] == "negative"]
    selected = [positives[index] for index in np.linspace(0, len(positives) - 1, 16).round().astype(int)] + negatives

    records = []
    overlays = []
    # Warm up kernels and allocator before timing.
    warmup = cv2.imread(str(args.dataset / selected[0]["image_relpath"]))
    for _ in range(3):
        engine.infer(warmup)
    for row in selected:
        frame = cv2.imread(str(args.dataset / row["image_relpath"]))
        started = time.perf_counter()
        result = engine.infer(frame)
        wall_ms = (time.perf_counter() - started) * 1000.0
        control = result["control"]
        records.append({
            "stem": row["stem"],
            "kind": row["kind"],
            "interface_valid": bool(control["interface_valid"]),
            "confidence": float(control["confidence"]),
            "heading_error_deg": control["heading_error_deg"],
            "lateral_error_runway_half_width": control["lateral_error_runway_half_width"],
            "mask_ratio": float((result["mask"] > 0).mean()),
            "engine_ms": float(result["timing"]["inference_ms"]),
            "wall_ms": wall_ms,
        })
        overlay = cv2.resize(result["overlay_bgr"], (320, 240), interpolation=cv2.INTER_AREA)
        cv2.putText(overlay, row["kind"], (220, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (0, 0, 255) if row["kind"] == "negative" else (255, 255, 255), 1, cv2.LINE_AA)
        overlays.append(overlay)

    columns = 3
    canvas = np.zeros((((len(overlays) + columns - 1) // columns) * 240, columns * 320, 3), np.uint8)
    for index, overlay in enumerate(overlays):
        row_index, column_index = divmod(index, columns)
        canvas[row_index * 240:(row_index + 1) * 240, column_index * 320:(column_index + 1) * 320] = overlay
    cv2.imwrite(str(args.output_dir / "phase3_interface_contact_sheet.jpg"), canvas, [cv2.IMWRITE_JPEG_QUALITY, 92])

    positive_results = [row for row in records if row["kind"] == "positive"]
    negative_results = [row for row in records if row["kind"] == "negative"]
    times = [row["engine_ms"] for row in records]
    report = {
        "checkpoint_loaded_by_actual_phase3_engine": True,
        "runtime_input_geometry": [320, 240],
        "runtime_threshold": engine.threshold,
        "source_geometry": [640, 480],
        "positive_samples": len(positive_results),
        "positive_interface_valid_rate": statistics.mean(row["interface_valid"] for row in positive_results),
        "positive_confidence_min": min(row["confidence"] for row in positive_results),
        "positive_confidence_median": statistics.median(row["confidence"] for row in positive_results),
        "negative_samples": len(negative_results),
        "negative_interface_valid_count": sum(row["interface_valid"] for row in negative_results),
        "negative_mask_ratio_max": max(row["mask_ratio"] for row in negative_results),
        "cpu_threads": args.threads,
        "engine_ms_median": statistics.median(times),
        "engine_ms_p95": percentile(times, 95),
        "engine_ms_max": max(times),
        "records": records,
        "limitations": [
            "Latency is measured on this VM host, not on the N150 aircraft computer.",
            f"Only 16 positive monitor frames and {len(negative_results)} negative monitor frames are passed through the full control interface here.",
            "A receive-only N150 runway replay is required before changing the active real-hardware launch.",
        ],
    }
    (args.output_dir / "phase3_interface_report.json").write_text(
        json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )
    print(json.dumps({key: value for key, value in report.items() if key != "records"}, indent=2))


if __name__ == "__main__":
    main()

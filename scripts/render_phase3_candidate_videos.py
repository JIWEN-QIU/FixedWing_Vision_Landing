#!/usr/bin/env python3
"""Render full videos through the actual Phase 3 inference/control pipeline."""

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
SPEC = importlib.util.spec_from_file_location("phase3_video_inference", INFERENCE_PATH)
MODULE = importlib.util.module_from_spec(SPEC)
assert SPEC and SPEC.loader
sys.modules[SPEC.name] = MODULE
SPEC.loader.exec_module(MODULE)


def draw_runtime_label(frame: np.ndarray, frame_index: int, fps: float, latency_ms: float) -> None:
    timestamp_s = frame_index / fps
    text = f"frame={frame_index}  t={timestamp_s:7.2f}s  pipeline={latency_ms:6.1f}ms"
    (width, height), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.48, 1)
    x = max(4, frame.shape[1] - width - 10)
    cv2.rectangle(frame, (x - 4, 4), (x + width + 4, 10 + height), (0, 0, 0), -1)
    cv2.putText(frame, text, (x, 7 + height), cv2.FONT_HERSHEY_SIMPLEX, 0.48,
                (255, 255, 255), 1, cv2.LINE_AA)


def process_video(engine, source: Path, output_dir: Path, expected: str) -> dict:
    capture = cv2.VideoCapture(str(source))
    if not capture.isOpened():
        raise RuntimeError(f"cannot open {source}")
    fps = float(capture.get(cv2.CAP_PROP_FPS))
    frame_count = int(capture.get(cv2.CAP_PROP_FRAME_COUNT))
    width = int(capture.get(cv2.CAP_PROP_FRAME_WIDTH))
    height = int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT))
    if (width, height) != (640, 480):
        raise RuntimeError(f"unexpected dimensions for {source.name}: {width}x{height}")

    output_path = output_dir / f"{source.stem}__phase3_4x3_inference.mp4"
    writer = cv2.VideoWriter(
        str(output_path), cv2.VideoWriter_fourcc(*"mp4v"), fps, (width, height)
    )
    if not writer.isOpened():
        raise RuntimeError(f"cannot create {output_path}")

    engine.reset_temporal_state()
    records = []
    started = time.perf_counter()
    frame_index = 0
    while True:
        ok, frame = capture.read()
        if not ok:
            break
        result = engine.infer(frame)
        control = result["control"]
        latency_ms = float(result["timing"]["inference_ms"])
        overlay = result["overlay_bgr"]
        draw_runtime_label(overlay, frame_index, fps, latency_ms)
        writer.write(overlay)
        records.append({
            "frame": frame_index,
            "timestamp_sec": frame_index / fps,
            "expected": expected,
            "interface_valid": int(bool(control["interface_valid"])),
            "confidence": float(control["confidence"]),
            "heading_error_deg": control["heading_error_deg"],
            "lateral_error_runway_half_width": control["lateral_error_runway_half_width"],
            "mask_ratio": float((result["mask"] > 0).mean()),
            "pipeline_ms": latency_ms,
        })
        frame_index += 1
        if frame_index % 100 == 0 or frame_index == frame_count:
            elapsed = time.perf_counter() - started
            print(
                f"{source.name}: {frame_index}/{frame_count} "
                f"({100.0 * frame_index / max(frame_count, 1):.1f}%) "
                f"elapsed={elapsed:.1f}s",
                flush=True,
            )

    capture.release()
    writer.release()
    if frame_index != frame_count:
        raise RuntimeError(f"decoded {frame_index}/{frame_count} frames from {source.name}")

    csv_path = output_dir / f"{source.stem}__phase3_4x3_inference.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as stream:
        writer_csv = csv.DictWriter(stream, fieldnames=list(records[0]))
        writer_csv.writeheader()
        writer_csv.writerows(records)

    latencies = [record["pipeline_ms"] for record in records]
    valid_count = sum(record["interface_valid"] for record in records)
    return {
        "source": str(source),
        "output": str(output_path),
        "csv": str(csv_path),
        "expected": expected,
        "frames": frame_index,
        "fps": fps,
        "duration_sec": frame_index / fps,
        "valid_frames": valid_count,
        "valid_rate": valid_count / frame_index,
        "mask_ratio_mean": statistics.mean(record["mask_ratio"] for record in records),
        "mask_ratio_max": max(record["mask_ratio"] for record in records),
        "pipeline_ms_median": statistics.median(latencies),
        "pipeline_ms_p95": float(np.percentile(latencies, 95)),
        "pipeline_ms_max": max(latencies),
        "wall_seconds": time.perf_counter() - started,
    }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--threads", type=int, default=4)
    parser.add_argument("--threshold", type=float, default=None)
    parser.add_argument(
        "--negative-video",
        action="append",
        default=[],
        help="Filename or stem of a negative source video; repeat as needed.",
    )
    parser.add_argument("videos", nargs="+", type=Path)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)
    torch.set_num_threads(args.threads)

    engine = MODULE.RunwayInferenceEngine(MODULE.RunwayInferenceConfig(
        checkpoint_path=str(args.checkpoint),
        device="cpu",
        threshold=args.threshold,
        mask_cleaning="bottom_anchor",
        temporal_smoothing=True,
        build_overlay=True,
        return_mask=True,
        inference_width=320,
        inference_height=240,
    ))
    reports = []
    negative_names = set(args.negative_video)
    for source in args.videos:
        expected = "negative" if source.name in negative_names or source.stem in negative_names else "positive"
        reports.append(process_video(engine, source, args.output_dir, expected))
    report_path = args.output_dir / "full_video_inference_report.json"
    report_path.write_text(json.dumps(reports, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(json.dumps(reports, indent=2, ensure_ascii=False), flush=True)


if __name__ == "__main__":
    main()

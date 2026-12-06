#!/usr/bin/env python3
"""Build an adaptively sampled Phase 3 segmentation annotation dataset.

Frames are decoded at their native resolution and written as lossless PNG files.
No crop, resize, rotation, color conversion, or image enhancement is applied.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, List

import cv2
import numpy as np


@dataclass(frozen=True)
class Segment:
    start_s: float
    end_s: float
    rate_hz: float
    name: str


@dataclass(frozen=True)
class VideoPlan:
    filename: str
    label: str
    segments: tuple[Segment, ...]


PLANS = (
    VideoPlan(
        "phase3_corrected_20260904-161638.mp4",
        "positive",
        (
            Segment(1.0, 15.0, 1.25, "steady_initial"),
            Segment(15.0, 25.0, 7.0, "viewpoint_transition"),
            Segment(25.0, 28.8, 2.0, "steady_final"),
        ),
    ),
    VideoPlan(
        "phase3_corrected_20260904-161834.mp4",
        "positive",
        (
            Segment(1.0, 19.5, 1.25, "steady_initial"),
            Segment(19.5, 23.5, 4.0, "pedestrian_occlusion"),
            Segment(23.5, 33.0, 1.5, "steady_middle"),
            Segment(33.0, 79.0, 6.0, "viewpoint_transition"),
            Segment(79.0, 87.4, 3.0, "transition_settling"),
        ),
    ),
    VideoPlan(
        "phase3_corrected_20260904-154228.mp4",
        "negative",
        (Segment(1.0, 4.8, 2.0, "indoor_no_runway"),),
    ),
)


def requested_times(segments: Iterable[Segment]) -> List[tuple[float, Segment]]:
    result: list[tuple[float, Segment]] = []
    seen_ms: set[int] = set()
    for segment in segments:
        step = 1.0 / segment.rate_hz
        for value in np.arange(segment.start_s, segment.end_s, step):
            timestamp_ms = int(round(float(value) * 1000.0))
            if timestamp_ms not in seen_ms:
                result.append((timestamp_ms / 1000.0, segment))
                seen_ms.add(timestamp_ms)
    return result


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def magenta_score(frame: np.ndarray) -> float:
    b, g, r = (float(v) for v in frame.mean(axis=(0, 1)))
    return ((r + b) / 2.0 - g) / 255.0


def extract_video(source: Path, output_root: Path, plan: VideoPlan) -> list[dict]:
    capture = cv2.VideoCapture(str(source))
    if not capture.isOpened():
        raise RuntimeError(f"cannot open video: {source}")

    width = int(capture.get(cv2.CAP_PROP_FRAME_WIDTH))
    height = int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT))
    fps = float(capture.get(cv2.CAP_PROP_FPS))
    frame_count = int(capture.get(cv2.CAP_PROP_FRAME_COUNT))
    if (width, height) != (640, 480):
        raise RuntimeError(f"unexpected native size for {source.name}: {width}x{height}")

    image_dir = output_root / "images" / plan.label
    image_dir.mkdir(parents=True, exist_ok=True)
    mask_dir = output_root / "masks" / ("negative" if plan.label == "negative" else "positive_to_annotate")
    mask_dir.mkdir(parents=True, exist_ok=True)

    rows: list[dict] = []
    for sequence, (timestamp_s, segment) in enumerate(requested_times(plan.segments), start=1):
        if timestamp_s < 1.0:
            raise RuntimeError("startup exclusion invariant violated")
        capture.set(cv2.CAP_PROP_POS_MSEC, timestamp_s * 1000.0)
        ok, frame = capture.read()
        if not ok or frame is None:
            raise RuntimeError(f"decode failed: {source.name} at {timestamp_s:.3f}s")
        if frame.shape[:2] != (height, width):
            raise RuntimeError(f"decoder changed dimensions: {frame.shape}")

        stem = f"{source.stem}__t{int(round(timestamp_s * 1000)):06d}ms"
        image_path = image_dir / f"{stem}.png"
        if not cv2.imwrite(str(image_path), frame, [cv2.IMWRITE_PNG_COMPRESSION, 3]):
            raise RuntimeError(f"failed to write {image_path}")

        mask_path = ""
        if plan.label == "negative":
            absolute_mask_path = mask_dir / f"{stem}.png"
            black_mask = np.zeros((height, width), dtype=np.uint8)
            if not cv2.imwrite(str(absolute_mask_path), black_mask, [cv2.IMWRITE_PNG_COMPRESSION, 3]):
                raise RuntimeError(f"failed to write {absolute_mask_path}")
            mask_path = str(absolute_mask_path.relative_to(output_root))

        mean_b, mean_g, mean_r = (float(v) for v in frame.mean(axis=(0, 1)))
        rows.append(
            {
                "image_relpath": str(image_path.relative_to(output_root)),
                "mask_relpath": mask_path,
                "class": plan.label,
                "source_video": source.name,
                "timestamp_sec": f"{timestamp_s:.3f}",
                "sampling_segment": segment.name,
                "requested_rate_hz": f"{segment.rate_hz:.2f}",
                "native_width": width,
                "native_height": height,
                "source_fps": f"{fps:.3f}",
                "source_frame_count": frame_count,
                "mean_b": f"{mean_b:.3f}",
                "mean_g": f"{mean_g:.3f}",
                "mean_r": f"{mean_r:.3f}",
                "magenta_score": f"{magenta_score(frame):.6f}",
                "sha256": sha256(image_path),
                "sequence": sequence,
            }
        )

    capture.release()
    return rows


def write_readme(output_root: Path, rows: list[dict]) -> None:
    counts: dict[str, int] = {}
    segment_counts: dict[str, int] = {}
    for row in rows:
        counts[row["class"]] = counts.get(row["class"], 0) + 1
        key = f'{row["source_video"]} / {row["sampling_segment"]}'
        segment_counts[key] = segment_counts.get(key, 0) + 1

    breakdown = "\n".join(f"- `{key}`：{value} 张" for key, value in segment_counts.items())
    text = f"""# Phase 3 跑道分割标注集

本数据集从三段机载视频自适应采帧，共 {len(rows)} 张（正样本 {counts.get('positive', 0)}，负样本 {counts.get('negative', 0)}）。

## 图像完整性

- 每张图保持源视频原始 `640x480`、`4:3` 比例。
- 不裁剪、不缩放、不旋转、不拉伸，不进行曝光、颜色或锐度增强。
- 图像保存为无损 PNG；视频本身已有的编码损失无法逆转。
- 所有视频的前 1.0 秒均被排除，未采集启动阶段粉色画面。
- 当前实机 Phase 3 接收这类 `640x480` 图像后，会在模型预处理阶段一次性缩放为 `384x168`；原模型训练配置为同一比例的 `1024x448`。
- 因此不要提前把标注图裁剪或缩放成推理尺寸。训练加载器必须对图像和掩膜使用完全相同的 resize，且全流程只缩放一次。
- 若重新训练面向该相机的新模型，建议先用 `320x240` 同时作为训练和推理尺寸，以保持 4:3 且控制 N150 延迟；必须与现有 16:7 `best.pt` 分开验收。

## 标注规范

- 正样本图位于 `images/positive/`，请在 `masks/positive_to_annotate/` 创建同名、单通道、640x480 PNG 掩膜。
- 跑道或目标可行驶表面标为白色 `255`；其余所有区域标为黑色 `0`。
- 机头、螺旋桨、人物及其他遮挡物均视为背景；不要凭空补全其后被遮挡的跑道。
- 负样本图位于 `images/negative/`，同名全黑掩膜已生成在 `masks/negative/`。
- `manifest.csv` 保存来源视频、准确时间戳、采样区段、原始尺寸、颜色统计和 SHA-256。

## 自适应采样分布

{breakdown}

静止视角采用低频采样，视角转换采用高频采样；人物遮挡区段单独提高采样密度，以覆盖真实遮挡变化。

## 训练注意事项

- 不要把相邻帧随机拆到训练集和验证集，否则会产生严重时序泄漏。
- 当前正样本来自同一次跑道/天气/相机安装，负样本仅来自一段静态实验室视频。它适合快速 smoke training，但不足以单独证明可安全替换现有 `best.pt`。
- 后续应按“整段视频/整次采集”划分数据，并补充不同光照、距离、偏航角、无跑道环境和易混淆地面纹理。
"""
    (output_root / "README.md").write_text(text, encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--input-dir", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()

    if args.output_dir.exists():
        raise RuntimeError(f"refusing to overwrite existing output: {args.output_dir}")
    args.output_dir.mkdir(parents=True)

    missing = [plan.filename for plan in PLANS if not (args.input_dir / plan.filename).is_file()]
    if missing:
        raise RuntimeError(f"missing source videos: {missing}")

    rows: list[dict] = []
    for plan in PLANS:
        rows.extend(extract_video(args.input_dir / plan.filename, args.output_dir, plan))

    if len(rows) > 500:
        raise RuntimeError(f"frame budget exceeded: {len(rows)}")

    fieldnames = list(rows[0].keys())
    with (args.output_dir / "manifest.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)

    plan_json = {
        "startup_exclusion_seconds": 1.0,
        "native_geometry": {"width": 640, "height": 480, "aspect_ratio": "4:3"},
        "phase3_runtime_tensor_geometry": {"width": 384, "height": 168, "aspect_ratio": "16:7"},
        "baseline_training_geometry": {"width": 1024, "height": 448, "aspect_ratio": "16:7"},
        "recommended_new_model_geometry": {"width": 320, "height": 240, "aspect_ratio": "4:3"},
        "transformations": [],
        "plans": [
            {
                "filename": plan.filename,
                "label": plan.label,
                "segments": [segment.__dict__ for segment in plan.segments],
            }
            for plan in PLANS
        ],
    }
    (args.output_dir / "sampling_plan.json").write_text(
        json.dumps(plan_json, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    write_readme(args.output_dir, rows)
    print(json.dumps({"output": str(args.output_dir), "frames": len(rows)}, ensure_ascii=False))


if __name__ == "__main__":
    main()

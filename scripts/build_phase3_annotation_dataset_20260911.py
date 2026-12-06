#!/usr/bin/env python3
"""Extract the 2026-09-11 Phase 3 annotation campaign.

Frames are decoded sequentially at native resolution and stored as lossless PNG.
No crop, resize, rotation, color conversion, or image enhancement is applied.
"""

from __future__ import annotations

import csv
import hashlib
import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path

import cv2
import numpy as np


@dataclass(frozen=True)
class VideoPlan:
    filename: str
    label: str
    sample_count: int


PLANS = (
    VideoPlan("phase3_corrected_20260911-181230.mp4", "positive", 210),
    VideoPlan("phase3_corrected_20260911-181503.mp4", "positive", 310),
    VideoPlan("phase3_corrected_20260911-182025.mp4", "negative", 160),
)

STARTUP_EXCLUSION_S = 1.5
END_MARGIN_S = 0.25
EXPECTED_SIZE = (640, 480)


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def selected_indices(frame_count: int, fps: float, count: int) -> list[int]:
    first = int(math.ceil(STARTUP_EXCLUSION_S * fps))
    last = min(frame_count - 1, int(math.floor(frame_count - END_MARGIN_S * fps - 1)))
    if last <= first:
        raise RuntimeError("video is too short after startup and end exclusions")
    indices = np.rint(np.linspace(first, last, count)).astype(int).tolist()
    if len(set(indices)) != count:
        raise RuntimeError("requested sampling density produced duplicate source frames")
    return indices


def write_contact_sheet(output: Path, frames: list[tuple[np.ndarray, str]]) -> None:
    columns = 6
    thumb_width, thumb_height = 320, 240
    rows = math.ceil(len(frames) / columns)
    sheet = np.zeros((rows * thumb_height, columns * thumb_width, 3), dtype=np.uint8)
    for index, (frame, label) in enumerate(frames):
        thumb = cv2.resize(frame, (thumb_width, thumb_height), interpolation=cv2.INTER_AREA)
        cv2.putText(
            thumb,
            label,
            (8, 24),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.62,
            (0, 255, 255),
            2,
            cv2.LINE_AA,
        )
        row, column = divmod(index, columns)
        sheet[
            row * thumb_height : (row + 1) * thumb_height,
            column * thumb_width : (column + 1) * thumb_width,
        ] = thumb
    if not cv2.imwrite(str(output), sheet, [cv2.IMWRITE_JPEG_QUALITY, 92]):
        raise RuntimeError(f"failed to write contact sheet: {output}")


def extract_video(source: Path, output_root: Path, plan: VideoPlan) -> list[dict[str, object]]:
    capture = cv2.VideoCapture(str(source))
    if not capture.isOpened():
        raise RuntimeError(f"cannot open video: {source}")

    width = int(capture.get(cv2.CAP_PROP_FRAME_WIDTH))
    height = int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT))
    fps = float(capture.get(cv2.CAP_PROP_FPS))
    frame_count = int(capture.get(cv2.CAP_PROP_FRAME_COUNT))
    if (width, height) != EXPECTED_SIZE:
        raise RuntimeError(f"unexpected native size for {source.name}: {width}x{height}")
    if fps <= 0 or frame_count <= 0:
        raise RuntimeError(f"invalid video metadata for {source.name}")

    indices = selected_indices(frame_count, fps, plan.sample_count)
    requested = set(indices)
    image_dir = output_root / "images" / plan.label
    image_dir.mkdir(parents=True, exist_ok=True)
    if plan.label == "negative":
        mask_dir = output_root / "masks" / "negative"
    else:
        mask_dir = output_root / "masks" / "positive_to_annotate"
    mask_dir.mkdir(parents=True, exist_ok=True)

    rows: list[dict[str, object]] = []
    qc_candidates: list[tuple[np.ndarray, str]] = []
    frame_index = 0
    while True:
        ok, frame = capture.read()
        if not ok:
            break
        if frame_index in requested:
            if frame.shape[:2] != (height, width):
                raise RuntimeError(f"decoder changed dimensions at frame {frame_index}: {frame.shape}")
            timestamp_s = frame_index / fps
            stem = f"{source.stem}__f{frame_index:06d}__t{int(round(timestamp_s * 1000)):06d}ms"
            image_path = image_dir / f"{stem}.png"
            if not cv2.imwrite(str(image_path), frame, [cv2.IMWRITE_PNG_COMPRESSION, 3]):
                raise RuntimeError(f"failed to write {image_path}")

            mask_relpath = ""
            if plan.label == "negative":
                mask_path = mask_dir / f"{stem}.png"
                if not cv2.imwrite(
                    str(mask_path),
                    np.zeros((height, width), dtype=np.uint8),
                    [cv2.IMWRITE_PNG_COMPRESSION, 3],
                ):
                    raise RuntimeError(f"failed to write {mask_path}")
                mask_relpath = str(mask_path.relative_to(output_root))

            mean_b, mean_g, mean_r = (float(value) for value in frame.mean(axis=(0, 1)))
            rows.append(
                {
                    "image_relpath": str(image_path.relative_to(output_root)),
                    "mask_relpath": mask_relpath,
                    "class": plan.label,
                    "source_video": source.name,
                    "source_frame_index": frame_index,
                    "timestamp_sec": f"{timestamp_s:.6f}",
                    "native_width": width,
                    "native_height": height,
                    "source_fps": f"{fps:.6f}",
                    "source_frame_count": frame_count,
                    "mean_b": f"{mean_b:.3f}",
                    "mean_g": f"{mean_g:.3f}",
                    "mean_r": f"{mean_r:.3f}",
                    "sha256": sha256(image_path),
                }
            )
            qc_candidates.append((frame.copy(), f"{timestamp_s:.1f}s"))
        frame_index += 1

    capture.release()
    if len(rows) != plan.sample_count:
        raise RuntimeError(f"decoded {len(rows)} requested frames from {source.name}, expected {plan.sample_count}")

    qc_indices = np.rint(np.linspace(0, len(qc_candidates) - 1, 24)).astype(int)
    qc_frames = [qc_candidates[index] for index in qc_indices]
    write_contact_sheet(output_root / "qc" / f"{source.stem}_contact.jpg", qc_frames)
    return rows


def write_readme(output_root: Path, rows: list[dict[str, object]]) -> None:
    positive_count = sum(row["class"] == "positive" for row in rows)
    negative_count = sum(row["class"] == "negative" for row in rows)
    text = f"""# Phase 3 跑道分割标注集（2026-09-11）

本数据集共 {len(rows)} 张：正样本 {positive_count} 张，负样本 {negative_count} 张。

## 图像与采样

- 三段视频均排除开头 {STARTUP_EXCLUSION_S:.1f} 秒，避开启动粉色画面。
- 两段正样本按有效时长比例均匀采样；负样本也覆盖其完整有效时段。
- 每张图保持源视频原始 640x480、4:3 比例，保存为无损 PNG。
- 未裁剪、缩放、旋转、拉伸或改变曝光、亮度、颜色、对比度和锐度。
- `manifest.csv` 记录源视频、源帧编号、时间戳、颜色统计和图像 SHA-256。

## 标注原则

- 正样本位于 `images/positive/`；请为保留的正样本制作同名、单通道、640x480 PNG 掩膜。
- 跑道/目标可行驶表面标为白色 255，其余区域标为黑色 0。
- 按本轮约定：若机头或螺旋桨遮挡位置下方在空间上明确属于跑道，可将遮挡区域连续标为跑道；不确定时不要凭空补全。
- 最新时间戳视频 `phase3_corrected_20260911-182025.mp4` 被定义为负样本；同名全黑掩膜已生成在 `masks/negative/`。
- 不要把相邻帧随机拆分到训练集和验证集；后续应按整段视频或整次采集分组拆分，避免时序泄漏。

## 关于更强日照（未实施）

本次没有生成任何提亮或其他增强图。训练阶段可考虑对训练集在线随机使用小幅亮度/曝光、gamma、对比度和色温扰动，但验证集必须保持原图；增强范围应先依据中午实拍样本统计确定，不能仅靠统一提亮替代真实强光数据。
"""
    (output_root / "README.md").write_text(text, encoding="utf-8")


def main() -> None:
    import argparse

    parser = argparse.ArgumentParser()
    parser.add_argument("--input-dir", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()

    if args.output_dir.exists():
        raise RuntimeError(f"refusing to overwrite existing output: {args.output_dir}")
    args.output_dir.mkdir(parents=True)
    (args.output_dir / "qc").mkdir()

    missing = [plan.filename for plan in PLANS if not (args.input_dir / plan.filename).is_file()]
    if missing:
        raise RuntimeError(f"missing source videos: {missing}")

    rows: list[dict[str, object]] = []
    for plan in PLANS:
        rows.extend(extract_video(args.input_dir / plan.filename, args.output_dir, plan))

    with (args.output_dir / "manifest.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

    plan = {
        "startup_exclusion_seconds": STARTUP_EXCLUSION_S,
        "end_margin_seconds": END_MARGIN_S,
        "native_geometry": {"width": 640, "height": 480, "aspect_ratio": "4:3"},
        "transformations": [],
        "videos": [asdict(item) for item in PLANS],
    }
    (args.output_dir / "sampling_plan.json").write_text(
        json.dumps(plan, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    write_readme(args.output_dir, rows)
    print(json.dumps({"output": str(args.output_dir), "frames": len(rows)}, ensure_ascii=False))


if __name__ == "__main__":
    main()

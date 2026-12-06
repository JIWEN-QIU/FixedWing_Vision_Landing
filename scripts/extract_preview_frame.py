#!/usr/bin/env python3
from pathlib import Path
import cv2

video = Path(__file__).resolve().parents[1] / "outputs/test_videos/6da06dc2a30585ee7c748229a241ac19/annotated_centerline.mp4"
out = video.with_name("annotated_centerline_preview.png")
cap = cv2.VideoCapture(str(video))
if not cap.isOpened():
    raise RuntimeError(f"cannot open {video}")
cap.set(cv2.CAP_PROP_POS_FRAMES, 140)
ok, frame = cap.read()
cap.release()
if not ok:
    raise RuntimeError("cannot read representative frame")
if not cv2.imwrite(str(out), frame):
    raise RuntimeError(f"cannot write {out}")
print(out)

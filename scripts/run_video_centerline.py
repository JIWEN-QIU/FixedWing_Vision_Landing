#!/usr/bin/env python3
import sys
from pathlib import Path
import cv2

project = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(project / "ros_ws/src/runway_vision/scripts"))
from runway_inference import RunwayInferenceConfig, RunwayInferenceEngine

video = Path(sys.argv[1])
checkpoint = project / "ros_ws/src/runway_vision/models/fixed_wing_vm_bundle/models/best.pt"
out_dir = project / "outputs/test_videos" / video.stem
out_dir.mkdir(parents=True, exist_ok=True)
out_path = out_dir / "annotated_centerline.mp4"

cap = cv2.VideoCapture(str(video))
if not cap.isOpened():
    raise RuntimeError(f"cannot open video: {video}")
fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
frames = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
writer = cv2.VideoWriter(str(out_path), cv2.VideoWriter_fourcc(*"mp4v"), fps, (width, height))
if not writer.isOpened():
    raise RuntimeError(f"cannot create output: {out_path}")

engine = RunwayInferenceEngine(RunwayInferenceConfig(
    checkpoint_path=str(checkpoint), temporal_smoothing=True, build_overlay=True,
    mask_cleaning="bottom_anchor", device="cpu"))
idx = 0
valid = 0
while True:
    ok, frame = cap.read()
    if not ok:
        break
    result = engine.infer(frame)
    writer.write(result["overlay_bgr"])
    valid += int(bool(result["control"].get("interface_valid")))
    idx += 1
    if idx % 25 == 0:
        print(f"processed {idx}/{frames}", flush=True)
cap.release()
writer.release()
print(f"output={out_path}")
print(f"frames={idx} valid={valid}")

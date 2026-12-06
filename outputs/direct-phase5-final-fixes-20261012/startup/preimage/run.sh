#!/usr/bin/env bash
set -euo pipefail

RUN_DIR="${1:-/tmp/phase4-p0-run-001}"
TIMEOUT="${2:-300}"

cd ~/FixedWing_Vision_Landing
source /opt/ros/noetic/setup.bash
source ros_ws/devel/setup.bash

# Start roscore
roscore &
sleep 3

# Start recorder + oracle (background)
mkdir -p "$RUN_DIR"
rosrun bringup phase4_p0_recorder.py \
    --output-dir "$RUN_DIR" \
    --timeout-seconds "$TIMEOUT" \
    --stream-loss-seconds 0.5 &
rosrun bringup phase3_alignment_oracle.py \
    --require-nonzero-initial-yaw \
    --timeout-seconds 60 \
    --output "$RUN_DIR/phase3_oracle.json" &

# roslaunch last — owns terminal
exec roslaunch --wait bringup phase3_ground_alignment_sitl.launch \
    gui:=true \
    calibrated_yaw_sign:=1 \
    spawn_x:=0.0 \
    spawn_y:=1.0 \
    spawn_z:=0.2 \
    spawn_yaw_rad:=-0.35

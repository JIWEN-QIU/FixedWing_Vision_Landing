#!/usr/bin/env bash
set -euo pipefail

phase3_only=false
if [[ "${1:-}" == --phase3-only ]]; then
    phase3_only=true
    shift
fi
RUN_DIR="${1:-/tmp/phase4-p0-run-001}"
TIMEOUT="${2:-300}"
PHASE5_CONFIG="${3:-${PHASE5_SITL_CONFIG:-}}"
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$PROJECT_ROOT"

# Validate before starting roscore, recorders, Gazebo or PX4. Runway and
# measured abort bounds are operator inputs, never silently invented defaults.
if ! "$phase3_only"; then
    [[ -n "$PHASE5_CONFIG" ]] || {
        echo 'Phase5 requires a config path as argument 3 or PHASE5_SITL_CONFIG; use --phase3-only for the original flow.' >&2
        exit 2
    }
    python3 ros_ws/src/bringup/scripts/start_phase5_full_sitl.py --config "$PHASE5_CONFIG" --check
fi
source /opt/ros/noetic/setup.bash
source ros_ws/devel/setup.bash

roscore &
sleep 3
mkdir -p "$RUN_DIR"
rosrun bringup phase4_p0_recorder.py \
    --output-dir "$RUN_DIR" \
    --timeout-seconds "$TIMEOUT" \
    --stream-loss-seconds 0.5 &
rosrun bringup phase3_alignment_oracle.py \
    --require-nonzero-initial-yaw \
    --timeout-seconds 60 \
    --output "$RUN_DIR/phase3_oracle.json" &

launch=phase3_ground_alignment_sitl.launch
extra_args=()
if ! "$phase3_only"; then
    launch=phase5_full_sitl.launch
    extra_args+=("phase5_config:=$PHASE5_CONFIG")
fi
exec roslaunch --wait bringup "$launch" \
    gui:=true \
    calibrated_yaw_sign:=1 \
    spawn_x:=0.0 \
    spawn_y:=1.0 \
    spawn_z:=0.2 \
    spawn_yaw_rad:=-0.35 "${extra_args[@]}"

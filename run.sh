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
    if [[ -z "$PHASE5_CONFIG" ]]; then
        config_dir="$(mktemp -d /tmp/phase5-normal-sitl-XXXXXX)"
        PHASE5_CONFIG="$config_dir/config.json"
        python3 ros_ws/src/bringup/scripts/generate_phase5_sitl_geometry.py \
            --profile normal-simulation --config-output "$PHASE5_CONFIG" \
            --evidence-output "$config_dir/source-evidence.json"
    fi
    python3 ros_ws/src/bringup/scripts/start_phase5_full_sitl.py --config "$PHASE5_CONFIG" --check
fi
source /opt/ros/noetic/setup.bash
source ros_ws/devel/setup.bash

roscore &
sleep 3
# Legacy Phase3/Phase4 analysis is disabled for the default Phase5 run.
# Keep it available only for the explicit --phase3-only workflow.
if "$phase3_only"; then
    mkdir -p "$RUN_DIR"
    rosrun bringup phase4_p0_recorder.py \
        --output-dir "$RUN_DIR" \
        --timeout-seconds "$TIMEOUT" \
        --stream-loss-seconds 0.5 &
    rosrun bringup phase3_alignment_oracle.py \
        --require-nonzero-initial-yaw \
        --timeout-seconds 60 \
        --output "$RUN_DIR/phase3_oracle.json" &
fi

launch=phase3_ground_alignment_sitl.launch
extra_args=()
if ! "$phase3_only"; then
    launch=phase5_full_sitl.launch
    extra_args+=("phase5_config:=$PHASE5_CONFIG")
fi
exec roslaunch --wait bringup "$launch" \
    gui:=true \
    calibrated_yaw_sign:=1 \
    spawn_x:=-100.0 \
    spawn_y:=1.0 \
    spawn_z:=0.2 \
    spawn_yaw_rad:=-0.35 "${extra_args[@]}"

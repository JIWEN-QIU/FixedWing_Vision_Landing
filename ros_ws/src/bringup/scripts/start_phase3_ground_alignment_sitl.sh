#!/usr/bin/env bash
# Start the isolated Phase 3 PX4/Gazebo Classic instance.  It deliberately
# contains no ROS vehicle-control, MAVROS, RC, Offboard, PWM, or truth path.
set -euo pipefail

usage() {
  echo "usage: $0 [--check] [--gui true|false] [--spawn-x meters] [--spawn-y meters] [--spawn-z meters] [--spawn-yaw-rad radians]" >&2
}

check_only=false
gui=true
spawn_x="${PHASE3_GROUND_SPAWN_X:-0.0}"
spawn_y="${PHASE3_GROUND_SPAWN_Y:-1.0}"
spawn_z="${PHASE3_GROUND_SPAWN_Z:-0.2}"
spawn_yaw_rad="${PHASE3_GROUND_SPAWN_YAW_RAD:--0.7853981633974483}"
while [[ $# -gt 0 ]]; do
  case "$1" in
    --check) check_only=true ;;
    --gui)
      [[ $# -ge 2 ]] || { usage; exit 2; }
      gui="$2"
      shift
      ;;
    --spawn-x)
      [[ $# -ge 2 ]] || { usage; exit 2; }
      spawn_x="$2"
      shift
      ;;
    --spawn-y)
      [[ $# -ge 2 ]] || { usage; exit 2; }
      spawn_y="$2"
      shift
      ;;
    --spawn-z)
      [[ $# -ge 2 ]] || { usage; exit 2; }
      spawn_z="$2"
      shift
      ;;
    --spawn-yaw-rad)
      [[ $# -ge 2 ]] || { usage; exit 2; }
      spawn_yaw_rad="$2"
      shift
      ;;
    *) usage; exit 2 ;;
  esac
  shift
done

case "$gui" in true|false) ;; *) usage; exit 2 ;; esac
# Keep the test case deterministic and fail before `make` for malformed
# launcher input. The wrapper consumes each value only once as Gazebo's spawn pose.
finite_decimal='^[-+]?[0-9]+([.][0-9]*)?([eE][-+]?[0-9]+)?$|^[-+]?[.][0-9]+([eE][-+]?[0-9]+)?$'
for spawn_value in "$spawn_x" "$spawn_y" "$spawn_z" "$spawn_yaw_rad"; do
  [[ "$spawn_value" =~ $finite_decimal ]] || {
    echo "Phase 3 spawn pose values must be finite decimal numbers" >&2
    exit 2
  }
done

script_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../../.." && pwd)"
project_root="${FIXEDWING_PROJECT_ROOT:-$script_root}"
px4_dir="$project_root/PX4-Autopilot"
build_dir="$px4_dir/build/px4_sitl_mavlink-dev"
world="$project_root/ros_ws/src/fixedwing_sim/worlds/phase3_grass_runway_3m.world"
model_dir="$px4_dir/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/phase3_steerable_plane"
model_sdf="$model_dir/phase3_steerable_plane.sdf"
airframe="$px4_dir/ROMFS/px4fmu_common/init.d-posix/airframes/22000_gazebo-classic_phase3_steerable_plane"

for required in "$px4_dir/Makefile" "$build_dir/build.ninja" "$world" "$model_sdf" "$airframe"; do
  [[ -f "$required" ]] || { echo "Phase 3 SITL prerequisite missing: $required" >&2; exit 2; }
done
# This launcher is also run directly from a normal desktop shell, where the
# development-only ripgrep binary is not guaranteed to be on PATH.
grep -Fq 'front_camera_controller' "$model_sdf" || { echo "Phase 3 camera plugin missing" >&2; exit 2; }
grep -Fq 'front_steer_joint' "$model_sdf" || { echo "Phase 3 steering joint missing" >&2; exit 2; }
grep -Fq 'PWM_MAIN_FUNC10 440' "$airframe" || { echo "Phase 3 wheel mapping missing" >&2; exit 2; }

if "$check_only"; then
  echo "Phase 3 SITL launcher prerequisites are valid"
  exit 0
fi

export PX4_SITL_WORLD="$world"
export PHASE3_GROUND_SPAWN_X="$spawn_x"
export PHASE3_GROUND_SPAWN_Y="$spawn_y"
export PHASE3_GROUND_SPAWN_Z="$spawn_z"
export PHASE3_GROUND_SPAWN_YAW_RAD="$spawn_yaw_rad"
if [[ "$gui" == false ]]; then
  export HEADLESS=1
fi

# gazebo_ros_camera links against Gazebo Classic's CameraPlugin.  The PX4
# setup script adds PX4 and ROS libraries but not this system plugin directory.
# Keep the adjustment local to the isolated Phase 3 launcher.
gazebo_classic_plugin_dir="/usr/lib/x86_64-linux-gnu/gazebo-11/plugins"
if [[ -d "$gazebo_classic_plugin_dir" ]]; then
  export LD_LIBRARY_PATH="$gazebo_classic_plugin_dir${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi

# The dedicated PX4 target starts the ROS 1 API system plugin before the
# Phase 3 camera plugin.  Keep the generic PX4 target and baseline world pure.
exec make -C "$px4_dir" px4_sitl_mavlink-dev gazebo-classic_phase3_steerable_plane_ros1

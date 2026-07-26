#!/usr/bin/env bash
set -euo pipefail

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PX4_DIR="$PROJECT_ROOT/PX4-Autopilot"
SIM_PKG="$PROJECT_ROOT/ros_ws/src/fixedwing_sim"
MODELS_DIR="$SIM_PKG/models"
WORLD="$SIM_PKG/worlds/grass_runway_3m.world"
SDF="$SIM_PKG/models/plane/plane.sdf"

if [[ ! -d "$PX4_DIR" ]]; then
  echo "PX4 submodule missing: $PX4_DIR" >&2
  exit 2
fi
if [[ ! -d "$PX4_DIR/build/px4_sitl_default" ]]; then
  echo "PX4 SITL build missing: $PX4_DIR/build/px4_sitl_default" >&2
  exit 2
fi

if [[ ! -f "$WORLD" || ! -f "$SDF" ]]; then
  echo "Phase 1 world or SDF missing" >&2
  exit 2
fi

export GAZEBO_MODEL_PATH="$MODELS_DIR${GAZEBO_MODEL_PATH:+:$GAZEBO_MODEL_PATH}"
case "$GAZEBO_MODEL_PATH" in
  "$MODELS_DIR"|"$MODELS_DIR":*) ;;
  *) echo "fixedwing_sim/models is not first in GAZEBO_MODEL_PATH: $GAZEBO_MODEL_PATH" >&2; exit 2 ;;
esac

if [[ -f /opt/ros/noetic/setup.bash ]]; then
  # shellcheck disable=SC1091
  source /opt/ros/noetic/setup.bash
fi
if [[ -f "$PROJECT_ROOT/ros_ws/devel/setup.bash" ]]; then
  # shellcheck disable=SC1091
  source "$PROJECT_ROOT/ros_ws/devel/setup.bash"
fi
GAZEBO_SETUP="$PX4_DIR/Tools/simulation/gazebo-classic/setup_gazebo.bash"
if [[ ! -f "$GAZEBO_SETUP" ]]; then
  echo "PX4 Gazebo Classic setup script missing: $GAZEBO_SETUP" >&2
  exit 2
fi
# shellcheck disable=SC1090
source "$GAZEBO_SETUP" "$PX4_DIR" "$PX4_DIR/build/px4_sitl_default"
export ROS_HOME="$PX4_DIR/build/px4_sitl_default"
export ROS_PACKAGE_PATH="$PX4_DIR:$PX4_DIR/Tools/simulation/gazebo-classic/sitl_gazebo-classic${ROS_PACKAGE_PATH:+:$ROS_PACKAGE_PATH}"

exec roslaunch px4 mavros_posix_sitl.launch \
  vehicle:=plane \
  world:="$WORLD" \
  sdf:="$SDF" \
  x:=0 y:=0 z:=0.2 R:=0 P:=0 Y:=0 gui:=true

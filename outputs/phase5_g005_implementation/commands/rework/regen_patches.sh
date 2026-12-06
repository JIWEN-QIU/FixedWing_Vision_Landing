set -euo pipefail
ROOT=/home/raychill/FixedWing_Vision_Landing
BASE="$ROOT/outputs/phase5_g005_implementation/baseline"
FILES=(
  PX4-Autopilot/msg/LandingGearWheel.msg
  PX4-Autopilot/msg/Phase5RolloutStatus.msg
  PX4-Autopilot/src/modules/fw_att_control/FixedwingAttitudeControl.cpp
  PX4-Autopilot/src/modules/fw_att_control/FixedwingAttitudeControl.hpp
  PX4-Autopilot/src/modules/fw_att_control/fw_wheel_controller.h
  PX4-Autopilot/src/modules/fw_mode_manager/FixedWingModeManager.cpp
  PX4-Autopilot/src/modules/fw_mode_manager/FixedWingModeManager.hpp
  PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/Phase5Rollout.cpp
  PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/Phase5Rollout.h
  PX4-Autopilot/test/phase5_landing_full_chain_test.py
  PX4-Autopilot/test/phase5_navigator_landing_binding_harness.cpp
)
: > "$ROOT/outputs/phase5_g005_implementation/patches/forward.patch"
: > "$ROOT/outputs/phase5_g005_implementation/patches/reverse.patch"
for f in "${FILES[@]}"; do
  diff -u -L "a/$f" -L "b/$f" "$BASE/$f" "$ROOT/$f" >> "$ROOT/outputs/phase5_g005_implementation/patches/forward.patch" || true
  diff -u -L "b/$f" -L "a/$f" "$ROOT/$f" "$BASE/$f" >> "$ROOT/outputs/phase5_g005_implementation/patches/reverse.patch" || true
done

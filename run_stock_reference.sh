#!/usr/bin/env bash
set -euo pipefail

# Stock reference SITL run — stock-plane-manual-20260729T034000Z
# Generated 2026-07-28 — execute manually if classifier is unavailable

cd /home/raychill/FixedWing_Vision_Landing

echo "=== Preflight: verify clean ports and no residual processes ==="
ss -tlnp | grep -E "1455[0-9]|14580|18570|11311" && { echo "FATAL: ports occupied"; exit 1; } || echo "Ports clean"
pgrep -f "px4|gzserver|gzclient|rosmaster" && { echo "FATAL: residual processes"; exit 1; } || echo "No residual processes"

echo "=== Preflight: verify frozen triad ==="
TRIAD_DIR="PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/phase3_steerable_plane"
JINJA_HASH=$(sha256sum "$TRIAD_DIR/phase3_steerable_plane.sdf.jinja" | cut -d' ' -f1)
GEN_HASH=$(sha256sum "$TRIAD_DIR/phase3_steerable_plane.sdf" | cut -d' ' -f1)
LASTGEN_HASH=$(sha256sum "$TRIAD_DIR/phase3_steerable_plane.sdf.last_generated" | cut -d' ' -f1)

if [ "$JINJA_HASH" != "0567539ca941cd1f7a2d0965d9950c731d9f7775ff7ab21e28a10a48572c544f" ]; then
  echo "FATAL: jinja hash mismatch: $JINJA_HASH"
  exit 1
fi
if [ "$GEN_HASH" != "f495eb4e00aea92a0815f2e0f6a79c3198e81f64b0b9fc69daeb95f19228bd37" ]; then
  echo "FATAL: sdf hash mismatch: $GEN_HASH"
  exit 1
fi
if [ "$LASTGEN_HASH" != "f495eb4e00aea92a0815f2e0f6a79c3198e81f64b0b9fc69daeb95f19228bd37" ]; then
  echo "FATAL: last_generated hash mismatch: $LASTGEN_HASH"
  exit 1
fi
echo "Frozen triad hashes verified OK"

echo "=== Preflight: verify source plan hash ==="
SOURCE_HASH=$(sha256sum scripts/fixtures/native_takeoff_automation_1.plan | cut -d' ' -f1)
if [ "$SOURCE_HASH" != "1688e9b6f503bef3a61d63c66d555f6683af22ffcd40e080613ff0131eca3229" ]; then
  echo "FATAL: source plan hash mismatch: $SOURCE_HASH"
  exit 1
fi
echo "Source plan hash verified OK"

echo "=== Stock entitlement index check ==="
ENTITLEMENT_PATH="/home/raychill/.local/state/fixedwing-native-sdf-recovery/stock-entitlements/774467ec64d94e70968f21f186640b53d97b421a9c251c213247e8380cf9ea2b-1688e9b6f503bef3a61d63c66d555f6683af22ffcd40e080613ff0131eca3229.json"
if [ -f "$ENTITLEMENT_PATH" ]; then
  echo "FATAL: stock entitlement already exists at $ENTITLEMENT_PATH"
  exit 1
fi
echo "Stock entitlement index is free"

echo "=== Launching conductor ==="
exec python3 scripts/native_sdf_recovery_run.py \
  --fixture scripts/fixtures/native_takeoff_automation_1.plan \
  --evidence-dir /home/raychill/FixedWing_Vision_Landing/.omx/evidence/native-sdf-recovery/stock-plane-manual-20260729T034000Z \
  --run-id stock-plane-manual-20260729T034000Z \
  --execute-live \
  --run-kind stock \
  --triad-sha256 228fd1e45b26f0f68b306056f679e69b47db9f13bc4bf9482713ad4c77a5952e \
  --launch-cwd /home/raychill/FixedWing_Vision_Landing/PX4-Autopilot \
  --px4-command make px4_sitl gazebo-classic_plane \
  --px4-rootfs /home/raychill/FixedWing_Vision_Landing/PX4-Autopilot/build/px4_sitl_default/rootfs \
  --rootfs-journal /home/raychill/FixedWing_Vision_Landing/.omx/evidence/native-sdf-recovery/stock-plane-manual-20260729T034000Z/rootfs-recovery-journal.json \
  --run-rootfs-archive /home/raychill/FixedWing_Vision_Landing/.omx/evidence/native-sdf-recovery/stock-plane-manual-20260729T034000Z/rootfs-archive \
  --px4-sys-autostart 1030 \
  --px4-sim-model gazebo-classic_plane \
  --mission-manifest scripts/fixtures/native_takeoff_automation_1.manifest.json \
  --evidence-config scripts/fixtures/native_sdf_recovery_evidence_budget.json \
  --monitor-config scripts/fixtures/native_sdf_recovery_monitor_budget.json \
  --mavlink-endpoint udpin:127.0.0.1:14550 \
  --expanded-sha256 48c417bd28fd18c3878e2ff25900e5c4f9d174d06e5b87b2c41abfc8f904722d \
  --observer-max-wall-seconds 150 \
  --gzserver /usr/bin/gzserver-11.15.1 \
  --ros-api-plugin /opt/ros/noetic/lib/libgazebo_ros_api_plugin.so \
  --roscore /opt/ros/noetic/bin/roscore \
  --observer-python /usr/bin/python3 \
  --launch-shim-dir /tmp/fixedwing-launch-shim-stock-plane-manual-20260729T034000Z \
  --repository-id git@github.com:JIWEN-QIU/FixedWing_Vision_Landing.git \
  --stock-entitlement-index "$ENTITLEMENT_PATH" \
  2>&1

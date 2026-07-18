# Phase 1 Simulation Runbook

## Scope

This runbook is for Phase 1 baseline preservation only. It keeps the accepted runtime topics and Gazebo-only adapter so the migrated layout can be compared against the old baseline.

## Build

```sh
cd ~/FixedWing_Vision_Landing
source /opt/ros/noetic/setup.bash
cd ros_ws
catkin_make
```

PX4 SITL build gate:

```sh
cd ~/FixedWing_Vision_Landing/PX4-Autopilot
make px4_sitl_default
```

## Terminal 1

```sh
cd ~/FixedWing_Vision_Landing
./scripts/start_px4_runway_sitl.sh
```

This starts the equivalent Phase 1 chain using `roslaunch px4 mavros_posix_sitl.launch` with `vehicle:=plane`, the `fixedwing_sim` custom runway world, and the migrated `fixedwing_sim/models/plane/plane.sdf`.

## Terminal 2

```sh
cd ~/FixedWing_Vision_Landing
source ros_ws/devel/setup.bash
roslaunch bringup align_baseline.launch
```

`align_baseline.launch` includes `runway_vision/launch/vision.launch`, `fixedwing_visual_guidance/launch/takeoff_heading_baseline.launch`, and `fixedwing_sim/launch/gazebo_adapter.launch`. It can optionally record the manifest rosbag topic contract with `record_rosbag:=true`.

## Baseline Pose

The Phase 1 baseline pose is:

```yaml
model_name: plane
position: {x: 0.0, y: 1.0, z: 0.2}
orientation: {x: 0.0, y: 0.0, z: -0.382683, w: 0.923880}
twist:
  linear: {x: 0.0, y: 0.0, z: 0.0}
  angular: {x: 0.0, y: 0.0, z: 0.0}
reference_frame: world
```

Check it during smoke testing with:

```sh
python3 scripts/check_plane_pose.py \
  --topic /gazebo/model_states \
  --model plane \
  --x 0.0 --y 1.0 --z 0.2 \
  --qx 0.0 --qy 0.0 --qz -0.382683 --qw 0.923880 \
  --vx 0.0 --vy 0.0 --vz 0.0 \
  --wx 0.0 --wy 0.0 --wz 0.0
```

## Adapter Parameters

The accepted Phase 1 adapter parameters are recorded in `configs/phase1_baseline_manifest.yaml` and launched under `/runway_ground_motion_assist`:

```yaml
speed_override_mps: 0.5
acquire_speed_override_mps: 0.1
acquire_yaw_rate_scale: 2.5
parallel_hold_speed_override_mps: 0.2
parallel_hold_speed_duration_sec: 5.0
```

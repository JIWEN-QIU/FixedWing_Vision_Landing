# FixedWing Vision Landing

Phase 1 is a baseline-preservation migration of the accepted PX4 runway takeoff-heading alignment simulation. It does not implement landing guidance, real PX4 guidance command conversion, full autonomous takeoff, or aircraft readiness.

Run Terminal 1 from this repository:

```sh
./scripts/start_px4_runway_sitl.sh
```

Run Terminal 2 after the ROS workspace is built:

```sh
source ros_ws/devel/setup.bash
roslaunch bringup align_baseline.launch
```

The Gazebo-only compatibility adapter remains in `fixedwing_sim/compat`. `px4_interface` and `mission_manager` are Phase 1 placeholders.

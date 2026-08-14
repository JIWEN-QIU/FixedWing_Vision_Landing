# Native SDF recovery automation runbook

This is a branch-local native PX4 fixture. It does not replace the manual Phase
3/Phase 4 runbooks.

Before any live run, G0 must prove the frozen SDF triad and G1/G2 must pass all
static and fake-MAVLink/process gates. The conductor then accepts only the
versioned `native_takeoff_automation_1` fixture, uses direct native PX4 targets,
and permits only heartbeat, fixed Mission protocol, Arm/Disarm, `AUTO.MISSION`,
and one terminal `HOLD`.

Do not use Offboard, MAVROS control, RC/PWM overrides, Gazebo truth control,
dynamic mission geometry, `roslaunch`, or broad process cleanup. The stock
`plane` reference has a one-time entitlement immediately before its first Arm
byte. Every run requires a complete immutable evidence bundle with ULog and
usable Gazebo read-only trajectory; missing identity, clock mapping, stop
reason, or either source is a hard stop.

The executable entry point and exact invocation are intentionally unavailable
until G2 certifies the conductor. This prevents an unsafe partial implementation
from starting SITL.

# Phase5 simulation startup profiles

## Normal existing simulation (user explicitly confirmed)

`./run.sh` automatically derives a private configuration from the unchanged
Phase3 grass-runway world and actual GPS origin/environment before any process
is started. No manual safety-only inputs are needed for this normal profile.
Original Phase3 startup remains `./run.sh --phase3-only`.
Direct full launch accepts `phase5_full_sitl.launch phase5_config:=CONFIG_PATH`.
The plain original Phase3 launch remains unchanged.

The known world has a150m x2.8m visual runway, centre at world(0,0), +X heading90
degrees; reverse direction270 degrees. GPS source defaults47.397742N,8.545594E,
488m apply unless PX4_HOME_LAT/LON/ALT or world/model references override them.
Source hashes and environment are recorded, and checked again before startup.
A changed world requires fresh review or an explicit strict configuration.

Normal-simulation additional protection values explicitly omit engineering
extra margins: lateral/longitudinal margin0m, reserved extra rollout0m,
extra clearance0m, excluded touchdown zone0m, minimum capture separation0m.
The100000m approach ceiling is the parameter's declared maximum, NOT a measured
aircraft capability. Terrain reference comes from the verified flat world's
ground collision top0m plus GPS reference elevation. This is not an obstacle
certificate outside that world or an aircraft acceptance statement.
Abort watchdog0 remains unresolved: a warning is printed; existing PX4 fault,
alarm and operator-required transition observation logic remain active.
No timer-based confirmation is invented. A positive watchdog requires an actual
nonempty measurement file; file existence is not proof of measured latency.
All TTL, boot/flight identity, post-takeoff landed, lifecycle clearing and single
PX4 control-owner gates are unchanged.

## Strict explicit configuration / aircraft preparation

Pass the third run.sh argument or PHASE5_SITL_CONFIG. The supplied template is
the strict profile and deliberately contains null until operator declarations
are provided. Required fields: P5G_RWY_LAT/LON integers(deg x1e7), HDG degrees,
LEN/WID metres, LMAR/LOMAR metres, positive reserved ROLL metres, CLR_ELEV metres,
CLR_ZONE/CLR_REQ metres, LIM_SEP metres, positive LIM_APPR metres, positive measured
ABRT_WDOG seconds(0,60], and abort_watchdog_evidence path. Relative evidence paths
resolve relative to configuration JSON. Neither profile qualifies real flight.
No unknown parameter, duplicate JSON key or malformed numeric value is allowed.

Run the source extractor with `--profile normal-simulation`(default), or
`--profile strict` to leave operational values unspecified for manual completion.
It never starts ROS, PX4 or Gazebo. Phase5 autosave and backup files live in its
private hook directory, leaving original Phase3 rootfs parameter files unchanged.
Hook directories/evidence remain for audit; no cleanup of old state is automatic.

# Phase5 full SITL configuration

The template is intentionally invalid until the operator fills every field.
There are no guessed runway coordinates or certified abort latency defaults.

Run `./run.sh OUTPUT_DIR TIMEOUT_SECONDS /absolute/path/config.json`, or set
`PHASE5_SITL_CONFIG`. The old path is explicit: `./run.sh --phase3-only`.
Direct full launch is `roslaunch --wait bringup phase5_full_sitl.launch
phase5_config:=/absolute/path/config.json calibrated_yaw_sign:=1` plus the
same gui/spawn arguments as Phase3. The original Phase3 launch remains unchanged.

Required parameters (PX4 performs the final geometry acceptance):
- P5G_RWY_LAT / LON: runway centre latitude / longitude integers scaled by 1e7.
- P5G_RWY_HDG: runway length direction, true heading degrees [0,360].
- P5G_RWY_LEN / WID: runway rectangle dimensions metres; positive.
- P5G_RWY_LMAR / LOMAR: lateral / longitudinal safety margins metres.
- P5G_RWY_ROLL: required remaining rollout metres; positive.
- P5G_CLR_ELEV: highest declared approach terrain/obstacle elevation metres.
- P5G_CLR_ZONE: excluded final corridor length metres.
- P5G_CLR_REQ: required terrain clearance metres.
- P5G_LIM_SEP: minimum capture separation metres.
- P5G_LIM_APPR: maximum hosted approach length metres; positive.
- P5G_ABRT_WDOG: measured abort transition bound seconds (0,60].
- abort_watchdog_evidence: nonempty measurement evidence file path; relative
  paths resolve relative to the JSON file. Existence is not a qualification:
  the operator must verify that its measured latency supports the configured bound.

No optional production parameters are accepted. Enable/declaration flags are
owned by the dedicated launch hook and enabled only after all params/streams
are configured. No raw PARAM_SET authority is exposed to the camera chain.
No simulator was run to generate this template. The actual full simulation and
aircraft migration remain separate validation steps.

Phase5 parameter autosave and backup are redirected to its private temporary hook
directory before applying Phase5 flags. Original Phase3 rootfs parameter files
are not selected as Phase5 save destinations. Hook directories are retained for
audit; no automatic deletion of old state is performed.

## Source-derived runway geometry

`generate_phase5_sitl_geometry.py --config-output NEW_CONFIG.json
--evidence-output NEW_EVIDENCE.json` parses the current world and GPS sources,
records their SHA256 and environment overrides, and only fills verified geometry.
For the current world this is 150m length, 2.8m visual width (the filename's 3m
is not substituted), zero local centre, +X axis true heading90 degrees. Its
opposite direction is270 degrees; operator must confirm the landing direction.
Without PX4_HOME_* overrides, GPS source defaults are47.397742N,8.545594E,488m.
Latitude/longitude params use degrees scaled by1e7. Subsequent startup must use
the same environment; the artifact is a recorded derivation, not a live-frame
acceptance proof. Margins, rollout, corridor clearance, approach limits and
measured watchdog remain null because the world does not define them.
The generated configuration is therefore intentionally rejected by startup
until those distinct operational declarations are provided.

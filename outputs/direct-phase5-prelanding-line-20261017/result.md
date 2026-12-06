# Ready for manual simulation

Five production files modified incrementally. Final LAND now prepares the same-flight PX4 locked heading before the low-speed landed report; lateral correction starts only after the actual landed flag. Airborne accepted LINE frames reset wheel integral each cycle. No visual early authority, no global land-detector changes, no rudder/yaw/throttle change, no Phase3 protected-file changes. Existing Phase5 full launcher already enables P5R_LINE_EN; run.sh requires no new arguments.

New prelanding policy checks: 19 passed. Existing line geometry: 2933 assertions; arbitration: 24 checks; rollout: 19 tests; prelanding neutral: 1 test; visual admission: 34 tests, all passed. Actual manager and wheel-consumer execution passed early-heading/visual isolation, stale-position cleanup, no airborne windup, landed continuity and frame-bound cleanup. Independent source review reported no blocking finding. Seven protected hashes and both diff checks passed. Firmware build exited 0; binary is newer than changed production sources.

No simulation or aircraft process started. This closes a demonstrated control gap; it does not establish the initial physical yaw-disturbance source or prove flight performance. Compare next manual flight using ULog phase5_rollout_status/phase5_rollout_line_status and wheel/actuator topics.

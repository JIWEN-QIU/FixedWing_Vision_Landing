# Direct Phase5 fault fix and Commander coverage audit

## Changes and evidence

Four changed files only:
- PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/Phase5LandingFault.h
- PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/Phase5LandingFault.cpp
- PX4-Autopilot/test/phase5_landing_fault_snapshot_harness.cpp
- PX4-Autopilot/test/phase5_landing_fault_snapshot_test.py

Phase5LandingFault.cpp:137-160 closes the automated command boundary irreversibly on a Flaring observation within the flight. Original fault cause, initial fault phase, attempt count and transition remain auditable. A delayed ACK, rejection, timeout, bounce or phase regression cannot re-enable HOLD/GO_AROUND retries. Native landing continues and critical operator-required status remains. No Phase3 production code was edited.

Evidence: test.log contains 16 Python unittest passes. harness-current.log contains 37 checks, zero failures. harness-preimage-counterexample.log executes the NEW harness against the preserved OLD production cpp in an isolated host compilation and fails the exact late-flare regression. verification.json records hashes and outcomes. preimages.json and preimages/ preserve original bytes. git -C PX4-Autopilot diff --check passed.

Limitation: this prevents new policy publications and retries after flare is observed. It does not revoke a native vehicle command already published before flare; manual operator go-around remains unaffected. Consumer-time cancellation would require a separately identified automated-command authority design, not blanket modification of operator go-around.

## Unmeasured abort watchdog

fw_mode_manager_params.c:945 ships P5G_ABRT_WDOG=0.0. This is explicitly unresolved, not a certified deadline. The value is in seconds and Mission converts it to microseconds. Phase5LandingFault reports critical/operator-required while the transition remains unobserved. No production parameter was changed and no measured latency was invented. The synthetic harness bound is test input, not airframe measurement. A certified configured bound still requires authorized developmental SITL measurements of command-to-abort-status and actual transition, with raw evidence. No SITL or firmware rebuild was performed here.

## Read-only Commander mission-completion ordering audit

Commander.cpp:1960-1961 computes _mission_in_progress from actual AUTO_MISSION and !mission_result.finished every loop. Commander.cpp:2836 gates auto_disarm_land_enabled with !_mission_in_progress. Both stock landing dwell and Phase5 stop-approved disarm pass through this production gate. A policy test without mission input cannot establish this ordering.

phase5_commander_disarm_integration_test.py and Phase5CommanderDisarmTest.cpp explicitly exclude _mission_in_progress. Existing Aircraft fixture publishes land, arm, alignment, geometry, handshake and rollout but has no mission_result publisher and does not assert actual AUTO_MISSION. Its current 18 scenarios therefore do not prove these orderings:
1. Stop approved before mission finishes: remain armed while mission in progress; after finish, disarm only with still-fresh identity/transaction/generation-bound stop evidence.
2. Mission finished before stop approval: remain armed through ongoing rollout/unknown or stale evidence; fresh stop approval then authorizes disarm.
3. Previously approved stop goes stale before mission finishes: mission completion must not revive it.
4. No accepted Phase5 session: original stock landing dwell after completion remains unchanged.

FixedWingModeManager.cpp:4141-4163 deliberately preserves the session for nominal mission-finished -> AUTO_LOITER. Ending or invalidating a simulated session is not an equivalent nominal completion test.

Feasible fixture extension, not yet implemented: publish valid mission_result plus necessary positioning/home/health inputs and request AUTO_MISSION through public VEHICLE_CMD_DO_SET_MODE; assert Commander-published nav_state actually reaches and remains AUTO_MISSION, then drive finished ordering and observe armed/disarm reason. UserModeIntention::change permits mode selection while disarmed, but arming/failsafe checks may subsequently replace it. A mode executor physically flying a mission is not proven necessary by this source; a proper healthy uORB fixture is necessary. Do not write private _mission_in_progress, spoof Commander output, disable production gates or claim coverage before an actual functional run.

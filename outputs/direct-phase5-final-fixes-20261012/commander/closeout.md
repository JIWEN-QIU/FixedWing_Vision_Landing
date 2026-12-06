# Real Commander mission-completion gate coverage

Only test files changed: src/modules/commander/Phase5CommanderDisarmTest.cpp and test/phase5_commander_disarm_integration_test.py. Original bytes/hashes are preserved under preimages/ and preimages.json.

Production navigation-health gates remain active. The fixture supplies synthetic but valid mission_result, local/global position, attitude, angular velocity, RC and GCS input topics. It establishes home and observes actual failsafe_flags validity before requesting the built-in AUTO_MISSION through vehicle_command, then observes actual Commander-published nav_state. It never writes private _mission_in_progress or Commander output topics. Forced arming uses the existing fixture's internal arm entry point, as all original 18 scenarios did; sensor preflight certification and physical flight are not claimed.

Four additional production handleAutoDisarm scenarios passed:
1. Fresh stop approved while AUTO_MISSION unfinished does not disarm; mission completion then permits the still-fresh stop approval.
2. Mission completes before stop: ongoing rollout holds through multiple stock dwell windows; fresh bound stop then disarms.
3. An old stop approval goes stale before mission completion and cannot be revived by completion; fresh evidence afterward disarms.
4. With no accepted Phase5 session, actual AUTO_MISSION holds stock dwell until completion, then normal landing disarm occurs.

Final build: ninja -C PX4-Autopilot/build/px4_sitl_test functional-Phase5CommanderDisarm, exit 0. Final wrapper: 4 tests OK; all 22 real Commander scenarios individually pass with logs in scenarios-final/. Logs include actual nav/health checks and normal landing-disarm reasons. No SITL/Gazebo/aircraft startup occurred.

Earlier probe failures remain preserved: mission-first.log exposed forced arm before the estimator's one-second health probation (actual DESCEND); mission-health-wait.log exposed home establishment attempted after entering mission (production deliberately prevents automatic home changes there). Correct fixture order is home/health -> observed mission -> arm. integration.log contains all 22 behavior passes but an order mismatch between wrapper declaration and C++ gtest registration; declaration order was corrected without relaxing the exact-list integrity guard, and integration-final.log passes every check.

Coverage limit: this proves Commander branch ordering under truthful public uORB mission-result inputs; it does not prove Navigator physically flying the mission, the full Manager-to-Commander nominal mission-end chain, or a measured airframe stop/abort timing. Those remain simulation/flight-validation scope.

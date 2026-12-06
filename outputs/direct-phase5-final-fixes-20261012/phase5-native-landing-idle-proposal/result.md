# Applied Phase5 native LAND zero-throttle repair

Explicit user authorization: 控制器油门改动是指油门归零吗？如果是的话，批准。

The current flight recorded a sustained 0.05 motor command despite native LAND publishing min/max=0. The downstream general FW_THR_MIN floor raised TECS limits to 0.05. The repair supplies native zero limits to TECS only when the current Phase5 session/rollout identities agree, the vehicle is armed in automatic control, landed is confirmed with a post-arm transition, the native configuration explicitly requests zero and no direct throttle override is present. Inputs must be fresh. One-Hz native configuration/land-state publication receives a 1.5-second age budget, cyclic flight records retain 0.5-second freshness. Stale, future, missing or prior-arm identities cannot retain authority.

The global FW_THR_MIN, Phase3 vision/alignment code, takeoff/airborne limits, and manual throttle are unchanged. No companion visual decision controls throttle. Native nonzero idle requests remain nonzero.

Verification: 23 checks on applied production gate passed; actual px4_sitl_mavlink-dev build exit 0; persistent regression test added; diff check passed. No simulation or real-aircraft operation was started. Actual zero motor output and stop distance require the user's next flight log.

Visual target/image-time misbinding remains a separate unresolved issue; this throttle repair does not claim to fix yaw oscillation.

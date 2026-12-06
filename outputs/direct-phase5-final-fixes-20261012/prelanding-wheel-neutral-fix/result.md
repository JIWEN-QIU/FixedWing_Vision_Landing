# Phase5 pre-landing wheel neutral

Only a valid armed automatic Phase5 session, observed airborne in the same session, with current LAND setpoint and LAND publisher, may continuously publish the existing neutral wheel command before landed. Manual yaw override is excluded. The native LAND frame remains the sole publisher; throttle and longitudinal control are unchanged. This branch grants no vision authority or disarm approval and does not settle registry cleanup obligations. Existing post-landed admission resumes after landed.

This addresses cached native wheel yaw and integrator accumulating before physical contact while the land detector is still false. It does not prove actual nose-wheel contact dynamics or guarantee touchdown position; a new user-run flight is required. No flight was launched by this change.

Model loading remains at takeoff handoff: the geometry transport copies the fault supervisor landing phase without independently validating its identity/freshness; it is not used as a trusted model-start boundary in this change.

Validation: new production-arbiter window matrix passed; original 19 rollout tests passed; firmware px4_sitl_mavlink-dev build exit 0; git diff --check exit 0. Raw build receipt/log and original file backups are in this directory.

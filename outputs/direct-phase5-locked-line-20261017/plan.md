# Pure PX4 locked-line rollout baseline

Authorized: follow the offset line through the effective LAND point along the completed handoff heading; never force runway centerline. Vision observes and records only. No SITL, arming or aircraft operation.

Add bounded pure local position/velocity line guidance, opt-in P5R_LINE_EN and distinct PX4_LINE owner/purpose. Use WGS84 target reprojected into the current estimator origin and require matching current boot/session/handoff/mission, actual post-takeoff landed eligibility and fresh data. Preserve the registry, frame binding, lease expiry, neutral/receipt cleanup, manual override and native zero-throttle repair. Initial generic guidance defaults: 3s speed-scaled lookahead with 3m floor, half-lookahead cross-velocity damping, 10deg maximum correction. These are bounded engineering defaults, not per-flight position offsets or validated aircraft tuning.

Full Phase5 simulation enables line mode and disables visual TX without stopping inference/recording. Regression covers offset/rotated lines, deterministic response replay, stale/wrong identity/reset/override rejection, original consumers, launch expansion, firmware build and diff checks. Protected Phase3 source hashes remain unchanged. Actual trajectory and stopping performance require a later user-run flight.

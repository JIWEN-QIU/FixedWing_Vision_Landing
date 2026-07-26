# Ralplan Consensus Handoff：Phase 3 Fixed-Wing Guidance

## Terminal state

- status: `complete`
- consensus gate: `complete: true`
- runtime recovery status: `waiting_for_explicit_execution_handoff`
- runtime note: the current App session cannot persist the normal native-subagent tracker record; this artifact is the conservative terminal marker. Do not implement until the user explicitly invokes `$ultragoal`, `$team`, or the explicit `$ralph` fallback.
- planning artifacts:
  - `.omx/plans/prd-phase3-fixedwing-guidance.md`
  - `.omx/plans/test-spec-phase3-fixedwing-guidance.md`
- requirements source:
  - `.omx/specs/deep-interview-phase3-fixedwing-guidancecommand-px4-integration.md`

## Architect review

- verdict: `APPROVE`
- required order: Architect before Critic: satisfied.
- conclusion: the plan defines PX4-owned `DISABLED/WAIT/ACTIVE/ABORTED/THROTTLE_RAMP` behavior, local authorization, nonce/session replay prevention, calibrated NED semantic transform, steerable-wheel prerequisite and stop gate.
- residual risk: actual current PX4 attach point may prove unsafe; stop gate then requires replanning rather than virtual RC/Offboard fallback.

## Critic review

- verdict: `APPROVE`
- conclusion: replay protection, Phase 3-only steerable model/mapping, deterministic transitions, no-direct-degree schema, truth-independent runtime and QGC deferral are all concrete and testable.

## Binding handoff constraints

1. Phase 2 contract remains unchanged.
2. QGC mission start/route integration is deferred.
3. Phase 3 ends at PX4 entry into native `THROTTLE_RAMP`; native auto-takeoff design/tuning/debugging remains out of scope.
4. No virtual RC, Offboard, direct PWM, RC override or motion-helper execution path.
5. If the PX4 stop gate fails, do not silently downgrade the goal; record evidence and return to planning.

## Recommended next lane

`$ultragoal` is the default durable execution lane. Use `$team` under Ultragoal only after the sequential stop-gate confirms a safe PX4 integration path. No implementation is authorized by this planning artifact alone.

# Phase 4 Native Handoff Recovery

Build and execute the approved `phase4-native-handoff-recovery` plan only from these authorities:

- `.omx/specs/deep-interview-phase4-native-handoff-heading.md`
- `.omx/plans/ralplan-consensus-phase4-native-handoff-recovery.md`
- `.omx/plans/prd-phase4-native-handoff-recovery.md`
- `.omx/plans/test-spec-phase4-native-handoff-recovery.md`
- `.omx/drafts/ralplan-phase4-native-handoff-recovery-v1.md`
- `docs/phase3_completion_handoff.md`
- `SIMULATION_RUNBOOK.md` (mandatory exact baseline before any SITL)

The files listed above are the complete Phase 4 authority set. Do not substitute any other Phase 4 planning artifact.

## Required dependency graph and hard stops

1. **P4-0 — reproduce, instrument, and classify; this is a hard stop.**
   - **P4-0A:** freeze the exact non-zero-yaw Phase 3 fixture, pre-run manifest, bounce signature, read-only recorder/reducer, and evidence schema.
   - **P4-0B:** add only diagnostic, non-controlling PX4/Gazebo instrumentation: atomic single-lock actuator snapshot, applied-command sequence trace, passive post-physics trace, required 20 ms ULog registrations, SDF/provenance synchronization, and calibration gates.
   - **P4-0C:** run the exact `SIMULATION_RUNBOOK.md` fixture with manual QGC Arm/Mission, archive same-run calibrated evidence, and issue exactly one evidence-backed cause classification.
   - P4-0C must reject missing/gapped/uncalibrated evidence as `insufficient_evidence`. In that result, append only the minimum read-only observability work and repeat P4-0; P4-1 and P4-2 are blocked.
2. **P4-1 — repair only the classified anomaly.** Select the smallest repair surface solely from the P4-0 category; rerun the identical fixture and prove the bounce signature is gone and sustained native forward ground motion occurs before liftoff. It must not use the P4-2 bearing feature to hide the fault.
3. **P4-2 — PX4-internal session-scoped handoff bearing.** Only after P4-1 passes, add the completed-handoff latch at the stable `Active -> ThrottleRamp` transition and use it only after `RunwayTakeoff::update()` in `control_auto_takeoff()` for native states 0/1/2. On the first same-cycle state 3 (`FLYING`), immediately return to the stock Mission bearing/path. Preserve no-handoff byte-equivalent AUTO_MISSION behavior and all reset paths. Add the versioned PX4-only diagnostic and compiled component tests.
4. **P4-3 — regression and acceptance.** Run no-handoff, matching-TAKEOFF, and conflicting-TAKEOFF fixtures; prove the `0.046 rad` heading tolerance through clearance altitude, state progression, same-cycle stock restoration, final ordinary waypoint `MissionResult.seq_reached`, Phase 1–3 non-regression, builds, and generated-SDF sync.
5. **P4-review — independent final review.** Require a fresh code-reviewer `APPROVE` and fresh architect `CLEAR` after P4-3 evidence. A non-clean review creates a blocker story; no final completion before it is clean.

Strict dependency order: P4-0A and P4-0B may proceed independently; P4-0C depends on both; P4-1 depends on a non-`insufficient_evidence` P4-0C classification; P4-2 depends on P4-1; P4-3 depends on P4-2; P4-review depends on P4-3. No downstream implementation may start early.

## Non-negotiable boundaries

- Phase 3 is frozen through the accepted PX4-owned `THROTTLE_RAMP` boundary. Preserve Phase 1/2 contracts and all audit history.
- After handoff, PX4 is the only flight-control owner. Diagnostic recorder/reducer and Gazebo trace are read-only and never command joints, flight controls, services, parameters, or MAVLink.
- Prohibit Offboard, MAVROS control, virtual RC, `MANUAL_CONTROL`, PWM/RC override, Gazebo-truth control, and automatic QGC upload/Arm/Mission actions.
- QGC is a manual SITL fixture only; operator manually Arms and starts Mission, and manually selects Hold on failure.
- Every SITL run must use the exact Phase 3 launch from `SIMULATION_RUNBOOK.md`: `phase3_ground_alignment_sitl.launch`, `gui:=true`, `calibrated_yaw_sign:=-1`, `spawn_x:=0.0`, `spawn_y:=1.0`, `spawn_z:=0.2`, `spawn_yaw_rad:=0.35`.
- Stop Phase 4 scoring at the final ordinary waypoint; LAND/touchdown are outside scope.

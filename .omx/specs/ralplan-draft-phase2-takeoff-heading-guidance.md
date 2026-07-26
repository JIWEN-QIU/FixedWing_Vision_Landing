# RALPLAN Consensus Plan: Phase 2 Guidance Abstraction

## Requirements and evidence

Phase 2 refactors the already-validated Phase 1 heading-correction logic into `GuidanceCommand`, the Phase 3 PX4-integration input. It must not re-validate vision or flight effects, modify the Phase 1 baseline, select PX4/MAVROS transport, or allow lateral data to change heading correction.

Evidence: the existing controller subscribes to heading, lateral, confidence, and validity input and publishes `steer_cmd` ([controller:24-45,157-182](../../ros_ws/src/fixedwing_visual_guidance/scripts/runway_clean_controller.py)); its heading-first behavior includes freshness/validity gates ([controller:334-370](../../ros_ws/src/fixedwing_visual_guidance/scripts/runway_clean_controller.py)), heading terms and lateral boundary terms combined into one command ([controller:372-498](../../ros_ws/src/fixedwing_visual_guidance/scripts/runway_clean_controller.py)). The adapter consumes that command directly ([adapter:3-15](../../ros_ws/src/fixedwing_sim/launch/gazebo_adapter.launch)). The manifest hashes the Phase 1 controller/adapter and records their topic contract ([manifest:6-14,99-120](../../configs/phase1_baseline_manifest.yaml)). The target state-estimator and PX4-interface packages are placeholders ([state README:1-3](../../ros_ws/src/runway_state_estimator/README.md); [PX4 README:1-3](../../ros_ws/src/px4_interface/README.md)).

## RALPLAN-DR summary

### Principles

1. Preserve the Phase 1 baseline unchanged and independently regressable.
2. Retain heading-error, sign, availability, and continuity concepts; remove Gazebo-motion semantics and tuning.
3. Make lateral state a risk annotation only, never an input to heading correction.
4. Produce a stable Phase 3 input contract without selecting a PX4/MAVROS execution path.
5. Put pure semantic logic behind unit tests, separate from ROS/Gazebo side effects.

### Decision drivers

1. A real fixed-wing-compatible input for Phase 3.
2. Hard separation from `steer_cmd` and `runway_ground_motion_assist`.
3. Regression protection for the accepted Phase 1 configuration.

### Viable options

| Option | Benefits | Costs / reason not chosen |
| --- | --- | --- |
| A. Change `runway_clean_controller.py` in place | Smallest code delta. | Breaks the manifest-backed baseline and keeps old/Gazebo semantics entangled. |
| B. Add independent Phase 2 state + guidance path | Preserves baseline, isolates semantics, gives Phase 3 a clean contract. | Adds focused modules, tests, and launch files. **Recommended.** |
| C. Add PX4/MAVROS output now | Earlier end-to-end demonstration. | Prematurely chooses a transport and violates Phase 2 scope. |

## Implementation plan

1. **Freeze the Phase 1 boundary.** Leave `runway_clean_controller.py`, `takeoff_heading_baseline.launch`, `align_baseline.launch`, `gazebo_adapter.launch`, and `phase1_baseline_manifest.yaml` untouched. Add a Phase 2 static separation check and run `scripts/validate_phase1_manifest.py` before/after integration.
2. **Extract pure semantic models.** Add an immutable `RunwayState` model in `runway_state_estimator` and a pure `GuidanceCommand` calculation core in `fixedwing_visual_guidance`. They carry image-relative signed heading error, a signed bounded *visual angular* correction recommendation, source/quality/freshness/stability, validity reason, and lateral-edge-risk annotation. The contract must state units (degrees), reference frame (image/runway-relative, not a body or world frame), positive-direction convention, and invalid-command behavior. Preserve current visual sign semantics, freshness/invalidity handling, source qualification, continuity, angular bounds, and smoothing concepts; do not claim aircraft-body/PX4 sign compatibility or copy adapter scales/numerical tuning. Phase 3 owns the body-axis/PX4 transform.
3. **Implement the state boundary.** Add a Phase 2 state-estimator node that consumes the existing Phase 1-proven visual topics and publishes/serializes only a qualified runway state. It must have no steering, Gazebo, or PX4 dependency. Update its package install configuration only for its added scripts.
4. **Implement the guidance boundary.** Add a `takeoff_heading_guidance` node that consumes RunwayState and emits GuidanceCommand. Its correction calculation accepts only heading/error-quality inputs. Lateral information is attached afterward as risk, so a risk change cannot change correction value, target, or sign. Update `fixedwing_visual_guidance` package install configuration only for added scripts.
5. **Define the internal Phase 2 contract and isolated launch path.** Add a Phase 2 contract document and state/guidance/bringup launch files. The path may connect existing vision output to Phase 2 state and guidance nodes, but may not include the Gazebo adapter, `steer_cmd`, model-state topics, or a PX4/MAVROS command endpoint. Give Phase 2 nodes and output topics their own names/namespace so they cannot collide with, replace, or be launched as the Phase 1 baseline. Document that GuidanceCommand is Phase 3 input; Phase 3 selects transport/mode/setpoint, body-axis transforms, and conflict arbitration.
6. **Test semantics and isolation.** Unit-test signed visual-angle mapping, its reference frame/units/positive-direction contract, staleness/missing/invalid/source-loss/unstable invalidation, stable evidence qualification, smoothing/bounds, lateral-risk invariance, and the edge-risk/outward-correction conflict. Add static/runtime-dependency tests that Phase 2 code and launch endpoints do not use adapter, `steer_cmd`, Gazebo model-motion, or PX4/MAVROS execution dependencies; allow Phase 3 contract documentation references. Test that Phase 2 names/topics do not collide with the Phase 1 baseline. Maintain a baseline-manifest regression test.
7. **Verify and hand off.** Run focused tests, Python compilation for new scripts, `catkin_make`, manifest validation, and (when the runtime is available) the unchanged Phase 1 smoke test. Deliver the contract and a Phase 3 decision ledger listing interfaces deliberately not selected.

## Acceptance criteria

1. Phase 2 produces a documented GuidanceCommand with image-relative signed heading error, signed bounded visual-angular correction recommendation, availability/quality, and separate lateral risk. The contract specifies degrees, reference frame, positive direction, and invalid-command behavior; it does not claim a body-axis, world-frame, or PX4 sign convention.
2. Phase 2 files have no dependency on `steer_cmd`, `runway_ground_motion_assist`, Gazebo model motion, or a PX4/MAVROS execution API.
3. Lateral-risk-only tests demonstrate no change to correction value, sign, or target, including the outward-correction edge case.
4. Unstable, stale, missing, invalid, or source-lost direction input makes GuidanceCommand unavailable.
5. Phase 1 manifest validation and its runnable baseline path remain unchanged; Phase 2 node/output names are isolated so the two paths cannot collide or replace one another.
6. No Phase 2 artifact selects a PX4/MAVROS topic, mode, setpoint type, or actuator behavior.

## Risks and mitigation

- **Accidental tuning inheritance:** use new semantic parameter names and assert no legacy adapter/steer scale names occur in Phase 2 files.
- **Lateral coupling reintroduced:** keep risk annotation out of the correction-core input signature and enforce invariance tests.
- **Baseline drift:** do not edit hashed baseline files; validate the manifest before and after.
- **Premature Phase 3 coupling:** static review prohibits PX4/MAVROS execution imports and launch bindings.

## ADR: Phase 2 Guidance Abstraction

- **Decision:** add an independent `RunwayState -> GuidanceCommand` Phase 2 path; preserve Phase 1 code, launch, manifest, and Gazebo adapter as an unchanged regression baseline.
- **Drivers:** preserve proven controller concepts while removing Gazebo-only `steer_cmd` semantics; provide Phase 3 a portable input; prevent lateral-risk information from becoming centerline tracking.
- **Alternatives considered:**
  - Modify `runway_clean_controller.py` in place — rejected because it would alter the hashed/runnable Phase 1 baseline and retain mixed semantics.
  - Emit only heading error and defer all correction-angle generation to Phase 3 — rejected because it defers the agreed Phase 2 migration of error-to-correction logic.
  - Send PX4/MAVROS commands now — rejected because it prematurely selects the Phase 3 execution interface.
- **Why chosen:** the independent path is the only option that preserves regression integrity while making the desired guidance semantics explicit and testable.
- **Consequences:** new state, guidance, launch, contract, and test artifacts are required; Phase 2 parameters must be newly named and calibrated as visual-angle semantics.
- **Follow-ups:** Phase 3 decides body-axis conversion, PX4/MAVROS transport/mode/setpoint, and arbitration between heading recommendation and lateral risk.

## Consensus evidence

### Architect review — APPROVED after revision

The initial architecture review required the final contract to specify image-relative reference frame, degree units, positive-direction convention, invalid-command behavior, portable correction mapping, and Phase 1/Phase 2 namespace isolation. These requirements were incorporated into steps 2, 5, and 6 and acceptance criteria 1 and 5.

### Critic review — APPROVE

The Critic approved the revised plan because it keeps the contract image/runway-relative rather than claiming body/world/PX4 compatibility; protects the baseline and launch namespace; separates lateral annotation from correction calculation; limits dependency checks to executable bindings; and supplies concrete semantic, isolation, manifest, compilation, build, and smoke verification. Residual implementation caution: the eventual contract must name the exact positive-direction convention.

## Durable handoff record

```yaml
planning_artifacts:
  requirements_spec: .omx/specs/deep-interview-phase2-takeoff-heading-guidance.md
  consensus_plan: .omx/specs/ralplan-draft-phase2-takeoff-heading-guidance.md
ralplan_architect_review:
  verdict: APPROVED_AFTER_REVISION
  order: 1
ralplan_critic_review:
  verdict: APPROVE
  order: 2
ralplan_consensus_gate:
  complete: true
  execution_authorized: true
```

## Available agent types and follow-up staffing

Available relevant roles: `architect`, `critic`, `explore`, `executor`, `test-engineer`, `verifier`, `code-reviewer`, `writer`, and `dependency-expert`.

If implementation is approved through `$ultragoal`, use a sequential ledger with: one `executor` for the state/guidance path, one `test-engineer` for semantic and isolation tests, then one `verifier` for manifest/build evidence. Use high reasoning for the verifier and standard reasoning for the implementation/test lanes.

If parallel work is later warranted, use `$ultragoal` as the durable ledger owner plus `$team` with three non-overlapping lanes: (1) `executor` owns state/guidance core and package configuration, (2) `executor` or `writer` owns launch/contract documentation, and (3) `test-engineer` owns tests and baseline-separation checks. A `verifier` integrates only after these lanes finish. Do not allow multiple lanes to edit the same package configuration file concurrently.

`$ralph` remains an explicit fallback only for a deliberately chosen single-owner implementation/verification loop; it is not the default.

## Team launch and verification path

After an explicit execution approval, the intended launch context is:

```text
$ultragoal create-goals --brief-file .omx/specs/ralplan-draft-phase2-takeoff-heading-guidance.md
$team .omx/specs/ralplan-draft-phase2-takeoff-heading-guidance.md
```

Team must prove: focused tests pass; Phase 2 executable bindings do not use adapter/`steer_cmd`/Gazebo/PX4 execution endpoints; baseline-manifest validation passes; new scripts compile; and the ROS build passes. Ultragoal then checkpoints these artifacts as durable completion evidence.

## Goal-mode follow-up suggestions

- **Recommended:** `$ultragoal` for durable, sequential implementation tracking.
- **When parallelizing:** `$ultragoal` + `$team`, using the staffing and verification path above.
- **Not applicable as the primary follow-up:** `$autoresearch-goal` and `$performance-goal`; this is an implementation/refactor plan, not a research or performance-evaluator mission.

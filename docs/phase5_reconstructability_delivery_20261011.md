# Phase 5 — reconstructable geometry, authority, faults and disarm: execution delivery

**Task**: `f9688559-af56-49ad-a6d3-b28f75ba4ca6`
**Plan**: `plan-f9688559-af56-49ad-a6d3-b28f75ba4ca6-fad1001f` (prompt_version `prompt-f9688559-…-b28f75ba4ca6`)
**Correlation**: `advance-f9688559-af56-49ad-a6d3-b28f75ba4ca6-3acd4996-2909-4e8b-a6dd-345dc940ad7c`
**Signature**: `1064085b2c90e66265ffc58b55baa78178819b4e69a479389a86116b3628162b`
**Approved artifact bundle SHA-256**: `8bd3d049d242418f4da14d825d17cf004fd9182b4a7d2bbcd14fc0eb78369191`

**Objective**: make transformed geometry, authority changes, faults and disarm decisions
reconstructable from telemetry and automated integration evidence.

This document is the step-11 delivery: change inventory, field matrix, production test trace,
reconstruction results, command records, and the verification gaps that remain. The fixed parent
command (`cwd=/home/raychill/FixedWing_Vision_Landing`,
`argv=["/usr/bin/python3","/home/raychill/FixedWing_Vision_Landing/scripts/verify_phase5.py"]`) is
run by the Bridge after this work; §11 records its result here as well.

**Read §10 first.** The gate does not accept, and the reason is a Phase 3 boundary guard rejecting a
Phase 5 wire field name by substring. Everything else in this delivery passes; the blocker is reported
rather than resolved because both available fixes change a contract outside this goal's approved scope.

---

## 1. Baseline, and what this work changed

### 1.1 Revisions at the start of this work

| Repository | Revision |
|---|---|
| Project (`master`) | `3fa2d9e82100cd49e5d5db4fdf486d654f532761` |
| `PX4-Autopilot` submodule | `d2da5c6aff70c98deca17329032f42747dd1a791` |
| `…/sitl_gazebo-classic` submodule | `8b972f4360f4db8327932ee134383baa6b15dd2c` |

No commit was made. The pre-existing dirty worktree was preserved in full: nothing from an earlier
goal was reverted, reformatted or cleaned, and no file outside this goal's surface was touched.

### 1.2 Artifact hashes

| Artifact | SHA-256 |
|---|---|
| `scripts/phase5_reconstruct.py` | `c368998815dca21fdbc0b92b1c8df46c345d6123b298fd0bfef2701ad4b32358` |
| `PX4-Autopilot/test/phase5_operator_reconstruction_driver.cpp` | `502a5b95a5407b01e3c00d106e20527d3565b3608420c30ead4eaf2d0f24c954` |
| `PX4-Autopilot/test/phase5_operator_reconstruction_test.py` | `103b0627d47749cd79907fb9f7c6af94c8eb202b35e69643fa0683bd8fd35bba` |
| `PX4-Autopilot/test/phase5_operator_status_stream_test.py` | `e70b10e2a389e828d261abec6ab69857ecbc5c54ac01d69d50c3d375526dab07` |
| `tests/test_phase5_protection_boundaries.py` | `b2fc75d5ae821fbeb69e289cd6aea812690ccc9a5f1dfe31ef72494a2fb26fcc` |
| `tests/test_phase5_reconstruct_contracts.py` | `6338a21ef83aaf814adcb78b514554d961a1357f8693bb3ad8c8723e5ef41f57` |
| `ros_ws/src/phase5_landing_heading/scripts/phase5_landing_mavlink.py` | `f29b55af63032bd2d32c876eb173718f88352c869a8038c5db9990a79844a18b` |
| `ros_ws/src/phase5_landing_heading/tests/test_phase5_operator_status_transport.py` | `6a21b414702f8d69edf4f7edb93694bdcc5e063cd10cf3b4f67b0ecb4846869a` |
| `PX4-Autopilot/src/modules/mavlink/streams/PHASE5_OPERATOR_GEOMETRY.hpp` | `28711a35427d04fc8c0806b5148b00245051165a54ec9895b684bc48858686b9` |
| `PX4-Autopilot/src/modules/mavlink/streams/PHASE5_OPERATOR_ROLLOUT.hpp` | `976f3e33a860ad39cc653c2863e06dc5c0d45aa0f34761504541a945e6ae69b7` |
| `PX4-Autopilot/src/modules/mavlink/streams/PHASE5_OPERATOR_DISARM.hpp` | `77d6a8ea963e7ae83d777e2d9dc05cfc4f20eeb1edeb58b7b7bc29c7c6d1845a` |

### 1.3 Change inventory

Grouped by the step that required it. Each entry names the artifact and what it is for.

**Observability (steps 4–5)** — the fields themselves, in the Phase 5 topic definitions and the
three producers that fill them:

| Producer | Adds |
|---|---|
| `fw_mode_manager/FixedWingModeManager.{cpp,hpp}` | per-cycle owner, reason, wheel-neutral and reset fields, evidence verdict fields (`evidence_received/fresh/valid/session_matches`, `vision_quality`, `vision_sample_us`, `vision_sample_age_us`), speed validity/age/sample, landed transition and count, stop dwell elapsed/bound, `stop_evidence_alarm`, cleanup fault/suspension, frame purpose, cycle sequence, boot nonce, protocol version |
| `navigator/mission.{cpp,h}` | uploaded vs effective C/T/F, approach bearing, course/runway heading error, approach length/height/glide ratio, rollout available, loiter/land index, mission id, geometry validity and reason token, overlay `loiter_moved`/`land_moved` |
| `commander/Commander.{cpp,hpp}` | acceptance state and token, clear reason and token, suppression, transaction ↔ session binding, approval bound, stop-evidence validity, executed disarm, its timestamp, reason and the transition that performed it |

Both the accepted-geometry path and the fault path are reported at the same boundary, so a refused
derivation is a record with a reason rather than an absence: an uploaded tangent that does not exist
is reported as absent and never filled in from the effective one.

**Read-only operator status (step 6)**

- `PX4-Autopilot/src/modules/mavlink/mavlink/message_definitions/v1.0/development.xml` — ids 42004
  `PHASE5_OPERATOR_GEOMETRY`, 42005 `PHASE5_OPERATOR_ROLLOUT`, 42006 `PHASE5_OPERATOR_DISARM`.
- `PX4-Autopilot/src/modules/mavlink/streams/PHASE5_OPERATOR_{GEOMETRY,ROLLOUT,DISARM}.hpp` — three
  send-only streams. Each subscribes and publishes nothing; none has a `handle_message`.
- `PX4-Autopilot/src/modules/mavlink/{mavlink_messages.cpp,mavlink_main.cpp}` — stream registration
  behind the generated-message-id guard, and configuration on the onboard link.
- `ros_ws/src/phase5_landing_heading/scripts/phase5_landing_mavlink.py` — the receive side: field
  lists per message, and freshness computed from the local receipt time only. A PX4 `hrt` timestamp
  is passed through for PX4 to validate and is never subtracted from a ROS clock.

**ULog registration and reconstruction (step 7)**

- `PX4-Autopilot/src/modules/logger/logged_topics.cpp` — `phase5_session_record`,
  `phase5_landing_target`, `phase5_rollout_status`, `phase5_landing_evidence_status`,
  `phase5_landing_fault`, `phase5_disarm_handshake_ack`, `phase5_disarm_decision` at 20 Hz.
- `scripts/phase5_reconstruct.py` — the reconstruction tool. Runs on ULog records or operator
  captures, refuses (`no_log`, `missing_topic`, `unknown_protocol`, `non_monotone_timestamp`,
  `sequence_regression`, `session_change`, `disarm_unaccounted`, `operator_disagreement`) and
  withdraws every derived section on any refusal rather than reporting a partial answer.
- `tests/test_phase5_reconstruct_contracts.py` — the tool's own contract suite.

**Production-driven integration tests (step 8)**

- `PX4-Autopilot/test/phase5_operator_reconstruction_driver.cpp` — compiles the production arbiter
  (`Phase5Rollout`), the landing plan (`Phase5LandingPlan`, `Phase5MissionOverlay`,
  `LandingGeometry`) and the disarm acceptance (`Phase5DisarmAcceptance`) against the standard
  headers only, flies five whole rollouts, and prints one JSON row per telemetry sample. Every row
  field is *declared* as a `MAPPING <topic> <field> <production expression>` line.
- `PX4-Autopilot/test/phase5_operator_reconstruction_test.py` — compiles and runs the driver, resolves
  every declared expression in the production file that owns the topic, checks that every field
  `scripts/phase5_reconstruct.py` reads is mapped, and asserts the reconstructed transitions of all
  five cases plus four negative controls.
- `PX4-Autopilot/test/phase5_operator_status_stream_test.py` — pins the dialect, the registration, the
  onboard-link configuration, the read-only property, the payload limit and the log registration.

**Protection boundaries (step 9)**

- `tests/test_phase5_protection_boundaries.py` — one wheel-control publisher, no Phase 5 actuator or
  throttle quantity, no Phase 5 mission protocol, the stock landing disarm still reachable, Phase 3
  source/config isolation, and the race coverage the boundaries are argued from.

### 1.4 Attribution limits

The worktree carries substantial uncommitted Phase 5 work from earlier goals **in the same files**
(§1.3's producers, for example, also carry G005–G008 observability). Nothing in the worktree records
which uncommitted hunk came from which goal, so a per-file authorship claim would be an inference
rather than a record. The per-field provenance below is therefore the auditable statement: each field
this task relies on is resolved to the production expression that assigns it, and a drifted
transcription fails the suite. File-level attribution to an earlier goal is not claimed either way.

---

## 2. Scope-conflict check (step 2) — no conflict, nothing changed

The approved material requires one existing `wheel_steering_neutral` reset cycle. The check was
against the contract as it actually behaves, and it did not require changing that contract:

- `reset_pending` is set when the arbiter releases the wheel and cleared when the reset completes;
  `neutral_frames_sent` counts the frames published into the reset; the cleanup receipt is what ends
  the reset. These are three different quantities — a control cycle, repeated transport, and a
  consumption acknowledgement — and the reconstruction reads them as three, so a repeated frame is not
  mistaken for a repeated reset.
- `Phase5Rollout` publishes one reset per release, not one per cycle: the reset is an edge driven by
  `reset_pending`, and `reset_cycles` counts completed resets.
- The driver records a release-and-retake (`vision_loss_recovery`) and the reconstruction reports it as
  `vision → neutral_reset → native → vision`, i.e. exactly one reset cycle between the loss and the
  recovery.

No reset-contract change was made, and no report was needed to the Bridge: the required single cycle
is what the existing contract already produces and what the tests now pin.

---

## 3. Field matrix (step 3)

Every field below is resolved by the reconstruction suite against the named production expression. The
`logged` column is `logged_topics.cpp`; `operator message carries it` is the `PHASE5_OPERATOR_*`
message for the topic; `pinned by` is the case coverage in §5. All 84 fields are `yes`/`yes`: a field
the reconstruction reads is on a logged topic and travels on the wire, so a run can be both watched
and reconstructed.

| topic | field | production expression the driver transcribes | logged | operator message carries it | pinned by |
|---|---|---|---|---|---|
| `phase5_rollout_status` | `owner` | `_phase5_rollout_verdict.owner` | yes | yes | ownership / evidence / stop / disarm transitions (all five cases) |
| `phase5_rollout_status` | `reason` | `_phase5_rollout_verdict.reason` | yes | yes | ownership / evidence / stop / disarm transitions (all five cases) |
| `phase5_rollout_status` | `authoritative` | `status.authoritative = arbiter_owns_wheel` | yes | yes | ownership / evidence / stop / disarm transitions (all five cases) |
| `phase5_rollout_status` | `wheel_neutral` | `_phase5_rollout_verdict.wheel_neutral` | yes | yes | ownership / evidence / stop / disarm transitions (all five cases) |
| `phase5_rollout_status` | `vision_authority` | `_phase5_rollout_verdict.vision_authority` | yes | yes | ownership / evidence / stop / disarm transitions (all five cases) |
| `phase5_rollout_status` | `neutral_reset_issued` | `_phase5_rollout_verdict.neutral_reset_issued` | yes | yes | ownership / evidence / stop / disarm transitions (all five cases) |
| `phase5_rollout_status` | `reset_pending` | `_phase5_rollout_verdict.reset_pending` | yes | yes | ownership / evidence / stop / disarm transitions (all five cases) |
| `phase5_rollout_status` | `defer_disarm` | `_phase5_rollout_verdict.defer_disarm` | yes | yes | ownership / evidence / stop / disarm transitions (all five cases) |
| `phase5_rollout_status` | `disarm_ready` | `_phase5_rollout_verdict.disarm_ready` | yes | yes | ownership / evidence / stop / disarm transitions (all five cases) |
| `phase5_rollout_status` | `stop_evidence_alarm` | `_phase5_rollout_verdict.stop_evidence_alarm` | yes | yes | ownership / evidence / stop / disarm transitions (all five cases) |
| `phase5_rollout_status` | `stop_dwell_elapsed_us` | `_phase5_rollout_verdict.stop_dwell_elapsed_us` | yes | yes | ownership / evidence / stop / disarm transitions (all five cases) |
| `phase5_rollout_status` | `stop_dwell_bound_us` | `Phase5Rollout::stopDwellBound(` | yes | yes | ownership / evidence / stop / disarm transitions (all five cases) |
| `phase5_rollout_status` | `vision_quality` | `_phase5_evidence_verdict.vision_quality` | yes | yes | ownership / evidence / stop / disarm transitions (all five cases) |
| `phase5_rollout_status` | `vision_sample_us` | `_phase5_evidence_verdict.vision_sample_us` | yes | yes | ownership / evidence / stop / disarm transitions (all five cases) |
| `phase5_rollout_status` | `vision_sample_age_us` | `now >= status.vision_sample_us` | yes | yes | ownership / evidence / stop / disarm transitions (all five cases) |
| `phase5_rollout_status` | `speed_age_us` | `now >= status.speed_sample_us` | yes | yes | ownership / evidence / stop / disarm transitions (all five cases) |
| `phase5_rollout_status` | `speed_sample_us` | `_local_pos.timestamp_sample` | yes | yes | ownership / evidence / stop / disarm transitions (all five cases) |
| `phase5_rollout_status` | `ground_speed_m_s` | `_local_pos.vx` | yes | yes | ownership / evidence / stop / disarm transitions (all five cases) |
| `phase5_rollout_status` | `landed` | `status.landed = _landed` | yes | yes | ownership / evidence / stop / disarm transitions (all five cases) |
| `phase5_rollout_status` | `cycle_sequence` | `++_phase5_rollout_cycle_sequence` | yes | yes | ownership / evidence / stop / disarm transitions (all five cases) |
| `phase5_rollout_status` | `landed_transitions` | `status.landed_transitions = _phase5_landed_transitions` | yes | yes | ownership / evidence / stop / disarm transitions (all five cases) |
| `phase5_rollout_status` | `landed_transition_us` | `status.landed_transition_us = _phase5_landed_transition_us` | yes | yes | ownership / evidence / stop / disarm transitions (all five cases) |
| `phase5_rollout_status` | `reset_cycles` | `_phase5_rollout_state.reset_cycles` | yes | yes | ownership / evidence / stop / disarm transitions (all five cases) |
| `phase5_rollout_status` | `frame_purpose` | `_phase5_rollout_verdict.frame_purpose` | yes | yes | ownership / evidence / stop / disarm transitions (all five cases) |
| `phase5_rollout_status` | `armed_session_id` | `_landing_session.record().armed_session_id` | yes | yes | ownership / evidence / stop / disarm transitions (all five cases) |
| `phase5_rollout_status` | `px4_boot_nonce` | `status.px4_boot_nonce = _px4_boot_nonce` | yes | yes | ownership / evidence / stop / disarm transitions (all five cases) |
| `phase5_rollout_status` | `evidence_received` | `_phase5_evidence_verdict.evidence_received` | yes | yes | ownership / evidence / stop / disarm transitions (all five cases) |
| `phase5_rollout_status` | `evidence_fresh` | `_phase5_evidence_verdict.evidence_fresh` | yes | yes | ownership / evidence / stop / disarm transitions (all five cases) |
| `phase5_rollout_status` | `evidence_valid` | `_phase5_evidence_verdict.evidence_valid` | yes | yes | ownership / evidence / stop / disarm transitions (all five cases) |
| `phase5_rollout_status` | `evidence_session_matches` | `_phase5_evidence_verdict.evidence_session_matches` | yes | yes | ownership / evidence / stop / disarm transitions (all five cases) |
| `phase5_rollout_status` | `cleanup_fault` | `_phase5_rollout_verdict.cleanup_fault` | yes | yes | ownership / evidence / stop / disarm transitions (all five cases) |
| `phase5_rollout_status` | `cleanup_suspended` | `_phase5_rollout_verdict.cleanup_suspended` | yes | yes | ownership / evidence / stop / disarm transitions (all five cases) |
| `phase5_rollout_status` | `neutral_frames_sent` | `_phase5_rollout_verdict.neutral_frames_sent` | yes | yes | ownership / evidence / stop / disarm transitions (all five cases) |
| `phase5_rollout_status` | `reason_token` | `Phase5Rollout::reasonToken(` | yes | yes | ownership / evidence / stop / disarm transitions (all five cases) |
| `phase5_rollout_status` | `owner_token` | `Phase5Rollout::ownerToken(` | yes | yes | ownership / evidence / stop / disarm transitions (all five cases) |
| `phase5_rollout_status` | `timestamp` | `status.timestamp = now` | yes | yes | ownership / evidence / stop / disarm transitions (all five cases) |
| `phase5_rollout_status` | `protocol_version` | `phase5_rollout_status_s::PROTOCOL_VERSION` | yes | yes | ownership / evidence / stop / disarm transitions (all five cases) |
| `phase5_rollout_status` | `speed_valid` | `_local_pos.v_xy_valid` | yes | yes | ownership / evidence / stop / disarm transitions (all five cases) |
| `phase5_rollout_status` | `alarm` | `status.alarm = _phase5_rollout_verdict.alarm` | yes | yes | ownership / evidence / stop / disarm transitions (all five cases) |
| `phase5_landing_target` | `valid` | `_phase5_plan.valid` | yes | yes | geometry revisions (all five cases) |
| `phase5_landing_target` | `reason` | `_phase5_plan.reason` | yes | yes | geometry revisions (all five cases) |
| `phase5_landing_target` | `reason_token` | `Phase5LandingPlan::reasonToken(` | yes | yes | geometry revisions (all five cases) |
| `phase5_landing_target` | `loiter_index` | `_phase5_plan.loiter_index` | yes | yes | geometry revisions (all five cases) |
| `phase5_landing_target` | `land_index` | `_phase5_plan.land_index` | yes | yes | geometry revisions (all five cases) |
| `phase5_landing_target` | `mission_id` | `_phase5_plan_mission_id` | yes | yes | geometry revisions (all five cases) |
| `phase5_landing_target` | `timestamp` | `target.timestamp = now` | yes | yes | geometry revisions (all five cases) |
| `phase5_landing_target` | `protocol_version` | `phase5_landing_target_s::PROTOCOL_VERSION` | yes | yes | geometry revisions (all five cases) |
| `phase5_landing_target` | `uploaded_loiter_latitude_deg` | `_phase5_plan.uploaded_loiter_latitude_deg` | yes | yes | geometry revisions (all five cases) |
| `phase5_landing_target` | `uploaded_loiter_longitude_deg` | `_phase5_plan.uploaded_loiter_longitude_deg` | yes | yes | geometry revisions (all five cases) |
| `phase5_landing_target` | `uploaded_land_latitude_deg` | `_phase5_plan.uploaded_land_latitude_deg` | yes | yes | geometry revisions (all five cases) |
| `phase5_landing_target` | `uploaded_land_longitude_deg` | `_phase5_plan.uploaded_land_longitude_deg` | yes | yes | geometry revisions (all five cases) |
| `phase5_landing_target` | `effective_loiter_latitude_deg` | `geometry.loiter_center_latitude_deg` | yes | yes | geometry revisions (all five cases) |
| `phase5_landing_target` | `effective_loiter_longitude_deg` | `geometry.loiter_center_longitude_deg` | yes | yes | geometry revisions (all five cases) |
| `phase5_landing_target` | `effective_tangent_latitude_deg` | `geometry.tangent_latitude_deg` | yes | yes | geometry revisions (all five cases) |
| `phase5_landing_target` | `effective_tangent_longitude_deg` | `geometry.tangent_longitude_deg` | yes | yes | geometry revisions (all five cases) |
| `phase5_landing_target` | `effective_land_latitude_deg` | `geometry.land_latitude_deg` | yes | yes | geometry revisions (all five cases) |
| `phase5_landing_target` | `effective_land_longitude_deg` | `geometry.land_longitude_deg` | yes | yes | geometry revisions (all five cases) |
| `phase5_landing_target` | `loiter_moved` | `_phase5_plan.overlay.loiter_moved` | yes | yes | geometry revisions (all five cases) |
| `phase5_landing_target` | `land_moved` | `_phase5_plan.overlay.land_moved` | yes | yes | geometry revisions (all five cases) |
| `phase5_landing_target` | `approach_bearing_deg` | `math::degrees(geometry.approach_bearing_rad)` | yes | yes | geometry revisions (all five cases) |
| `phase5_landing_target` | `runway_heading_error_deg` | `math::degrees(geometry.runway_heading_error_rad)` | yes | yes | geometry revisions (all five cases) |
| `phase5_landing_target` | `rollout_available_m` | `geometry.rollout_available_m` | yes | yes | geometry revisions (all five cases) |
| `phase5_disarm_decision` | `timestamp` | `decision.timestamp = now` | yes | yes | disarm execution and clear reason (all five cases) |
| `phase5_disarm_decision` | `protocol_version` | `phase5_disarm_decision_s::PROTOCOL_VERSION` | yes | yes | disarm execution and clear reason (all five cases) |
| `phase5_disarm_decision` | `alarm` | `decision.alarm = verdict.alarm` | yes | yes | disarm execution and clear reason (all five cases) |
| `phase5_disarm_decision` | `disarm_reason_token` | `arm_disarm_reason_str(` | yes | yes | disarm execution and clear reason (all five cases) |
| `phase5_disarm_decision` | `state` | `decision.state = verdict.state` | yes | yes | disarm execution and clear reason (all five cases) |
| `phase5_disarm_decision` | `state_token` | `Acceptance::stateToken(verdict.state)` | yes | yes | disarm execution and clear reason (all five cases) |
| `phase5_disarm_decision` | `clear_reason` | `verdict.clear_reason` | yes | yes | disarm execution and clear reason (all five cases) |
| `phase5_disarm_decision` | `clear_reason_token` | `Acceptance::clearToken(verdict.clear_reason)` | yes | yes | disarm execution and clear reason (all five cases) |
| `phase5_disarm_decision` | `accepted` | `decision.accepted = verdict.accepted` | yes | yes | disarm execution and clear reason (all five cases) |
| `phase5_disarm_decision` | `suppress_landing_disarm` | `verdict.suppress_landing_disarm` | yes | yes | disarm execution and clear reason (all five cases) |
| `phase5_disarm_decision` | `disarm_authorized` | `verdict.disarm_authorized` | yes | yes | disarm execution and clear reason (all five cases) |
| `phase5_disarm_decision` | `approval_bound` | `verdict.approval_bound` | yes | yes | disarm execution and clear reason (all five cases) |
| `phase5_disarm_decision` | `stop_evidence_valid` | `verdict.stop_evidence_valid` | yes | yes | disarm execution and clear reason (all five cases) |
| `phase5_disarm_decision` | `transaction_refused` | `verdict.transaction_refused` | yes | yes | disarm execution and clear reason (all five cases) |
| `phase5_disarm_decision` | `disarm_executed` | `_phase5_disarm_performed` | yes | yes | disarm execution and clear reason (all five cases) |
| `phase5_disarm_decision` | `disarm_timestamp` | `_phase5_disarm_performed_us` | yes | yes | disarm execution and clear reason (all five cases) |
| `phase5_disarm_decision` | `disarm_reason` | `_phase5_disarm_reason` | yes | yes | disarm execution and clear reason (all five cases) |
| `phase5_disarm_decision` | `disarm_transition` | `_phase5_disarm_transition` | yes | yes | disarm execution and clear reason (all five cases) |
| `phase5_disarm_decision` | `armed_session_id` | `record.identity.armed_session_id` | yes | yes | disarm execution and clear reason (all five cases) |
| `phase5_disarm_decision` | `px4_boot_nonce` | `record.identity.px4_boot_nonce` | yes | yes | disarm execution and clear reason (all five cases) |
| `phase5_disarm_decision` | `transaction_id` | `decision.transaction_id = record.transaction_id` | yes | yes | disarm execution and clear reason (all five cases) |
| `phase5_disarm_decision` | `armed_generation` | `record.armed_generation` | yes | yes | disarm execution and clear reason (all five cases) |

### 3.1 The observability surface outside the reconstruction's read-set

The matrix above is bounded by one question — does every field *the reconstruction reads* have a producer, a
log registration and a wire field? Steps 4 and 5 ask for more than that. Several facts the plan names are
not inputs to the reconstruction at all: it rebuilds geometry, ownership, fallback and disarm transitions,
while these are the surfaces those transitions are *reported through*. They live on the same logged topics
plus `phase5_landing_fault` (the response) and `phase5_disarm_handshake_ack` (Commander's answer), and they
are pinned by the suites named in the last column rather than by this delivery's driver. Listing them here
is what keeps this document's coverage claim honest: the driver pins the matrix, and the matrix is not the
whole of steps 4 and 5.

| step | fact that must be observable | fields | topic | logged | reaches operator wire | pinned by |
|---|---|---|---|---|---|---|
| 4 | landing phase | `phase`, `phase_token` | `phase5_landing_fault` | yes | `PHASE5_OPERATOR_GEOMETRY.landing_phase`/`_token` | `phase5_landing_fault_snapshot_test.py` |
| 4 | ground inhibit | `action == ACTION_INHIBIT_RELEASE`, `issue_command` | `phase5_landing_fault` | yes | as `fault` + `fault_reason` | `phase5_landing_fault_snapshot_test.py` |
| 4 | Hold / go-around request, and whether it took effect | `action`, `action_token`, `transition`, `transition_token`, `transition_confirmed`, `command_count` | `phase5_landing_fault` | yes | `fault`/`fault_reason` only; the transition detail is deliberately ULog-only (a request is not an outcome) | `phase5_landing_fault_snapshot_test.py` |
| 4 | watchdog | `watchdog_bound_s`, `watchdog_unresolved`, `attempts`, `elapsed_us` | `phase5_landing_fault` | yes | — | `phase5_landing_fault_snapshot_test.py` (`P5G_ABRT_WDOG` ships unresolved) |
| 4 | post-flare residual risk | `point_of_no_return`, `operator_required`, `severity` | `phase5_landing_fault` | yes | `fault_severity`, `operator_required` | `phase5_landing_fault_snapshot_test.py` |
| 4 | session / boot / origin identity | `px4_boot_nonce`, `armed_session_id`, `origin_latitude_deg`/`_longitude_deg`, `origin_xy_reset_counter`, `origin_refresh_count`, `refreshed_*` | `phase5_session_record` (+ echoed on target/rollout/disarm) | yes | boot nonce, session id and `origin_refresh_count`; the origin datum itself is ULog-only | `phase5_session_record_snapshot_test.py` (with `phase5_session_record_mutation_probe.py` as the probe that shows the suite fails when a mutation is applied) |
| 5 | the wheel publisher, not only the wheel owner | `wheel_consumer_process_id`, `wheel_consumer_instance`, `wheel_consumer_registration_us`, `wheel_consumer_rebuild_sequence` | `phase5_rollout_status` | yes | yes | producer is `fw_att_control/FixedwingAttitudeControl.cpp`; the real-module lifecycle is run by `Phase5G005LifecycleTest.cpp` through `phase5_g005_production_test.py`; wire side `test_phase5_operator_status_transport.py` |
| 5 | Commander's answer on the transaction (ACK) | `accepted`, `refusal`, `armed_generation`, `armed_since_us` | `phase5_disarm_handshake_ack` | yes | — (a handshake, not operator status) | `phase5_commander_disarm_harness.cpp` via `phase5_commander_disarm_test.py` |
| 5 | actual disarm, as distinct from `disarm_ready` | `disarm_executed`, `disarm_timestamp`, `disarm_reason`, `disarm_reason_token` | `phase5_disarm_decision` | yes | yes | §3 matrix + §5 |

Two of these deserve the note the tables cannot carry. `phase5_landing_fault` is a **separate surface from
`phase5_landing_target` on purpose**: the target reports the derivation and the fault reports the response,
and a refusal on the ground with nothing moving is not the same event as a refusal on final. And
`disarm_ready` on `phase5_rollout_status` is the arbiter's *evidence* that the disarm is safe to take — it is
not the disarm. The matrix carries `disarm_executed`/`disarm_timestamp`/`disarm_reason` on
`phase5_disarm_decision` as the record that it happened, and §5 asserts the transition, so the rollout
field is never asked to stand in for the event.

---

## 4. Production test trace (step 8)

`PX4-Autopilot/test/phase5_operator_reconstruction_driver.cpp` reports **17 checks, 0 failures**, and
emits 84 mapping declarations. Its checks are the claims the rows depend on:

| Case | Checks |
|---|---|
| nominal | geometry accepted; overlay moved the hand-placed pattern; an aligned upload is a fixed point; vision held the wheel to the end; the rollout approved a stop; the Phase 5 stop performed the disarm |
| invalid_geometry | the refusal carries `mission_items_unavailable`; vision was never granted the wheel; the verified stop survived a refused plan |
| vision_loss_recovery | the wheel was held before the loss; the loss released it; the recovery retook it |
| stale_speed | the dwell never expired on a sample that was not a measurement of now |

Three of these are worth naming as the reason the driver exists rather than a table of literal rows:

- **The overlay is a fixed point.** The construction's own answer, fed back as an upload, is not moved
  again (`nominal_an_aligned_upload_is_left_alone`). This is the only place the tangent pattern is an
  *input* rather than an assumption, so a change to the derivation arrives as a pattern that moved.
- **A refused geometry does not suppress a stop.** `Phase5Rollout::Inputs` carries speed, the landed
  flag and the dwell and **no landing plan at all**. Recorded as a check because "a refused plan leaves
  the disarm alone" and "a refused plan silently disables the rollout" are indistinguishable from
  outside.
- **The plan belongs to the mission, not the rollout.** Every case republishes the landing target each
  cycle, as the navigator does, so the four rollout failures leave the geometry exactly where it was.

The wrapper adds **35 tests**, including the resolution of every mapping and four negative controls
(§5).

---

## 5. Reconstruction results (step 8, acceptance criterion 3)

driver checks: 17 failures: 0

| case | rows (rollout/target/disarm) | geometry | ownership | evidence | stop | disarm |
|---|---|---|---|---|---|---|
| nominal | 227/227/227 | valid:none | native:vision | none:live | ready=[4060000] alarm=[] dwell_max=4520000/3000000 | executed (phase5), requested=True, suppression=150, final=stop_ready/none |
| invalid_geometry | 225/225/225 | refused:mission_items_unavailable | - | - | ready=[4060000] alarm=[] dwell_max=4500000/3000000 | executed (phase5), requested=True, suppression=149, final=stop_ready/none |
| vision_loss_recovery | 70/70/70 | valid:none | vision:neutral_reset->neutral_reset:native->native:vision | live:expired->expired:live | ready=[] alarm=[] dwell_max=1400000/3000000 | not executed, requested=False, suppression=70, final=in_flight/none |
| stale_speed | 300/300/300 | valid:none | - | - | ready=[] alarm=[3560000] dwell_max=2480000/3000000 | not executed, requested=False, suppression=300, final=evidence_fault/none |
| mission_completion | 161/161/161 | valid:none | - | - | ready=[] alarm=[] dwell_max=800000/3000000 | executed (native), requested=False, suppression=90, final=cleared/left_phase5 |

Read back through `scripts/phase5_reconstruct.py`, each case reconstructs with **zero refusals**:

- **nominal** — one geometry revision (the per-cycle republish collapses), valid, `reason_token`
  `none`; wheel acquired `native → vision` as a transition with its reason moving `awaiting_evidence
  → vision_active`; evidence `none → live`; the stop verified (`disarm_ready` one edge, no alarm, 0
  cycles with an invalid speed); the disarm executed and attributed to the Phase 5 stop, reason
  `landing`, with 150 cycles of Commander suppression.
- **invalid_geometry** — the geometry reports the upload that was asked for, a null effective target,
  valid `false` and reason `mission_items_unavailable`; the wheel is never granted to vision; the
  verified stop still disarms.
- **vision_loss_recovery** — `vision → neutral_reset → native → vision` with quality `live → expired →
  live`; the release edge is an expiry and the recovery edge a live sample, told apart by the
  admission state rather than by the quality value alone; no stop was ever approved and no disarm
  performed.
- **stale_speed** — one `stop_evidence_alarm` edge and **no** `disarm_ready` edge; the estimator never
  retracted `speed_valid` (a stopped publisher does not withdraw the latest value), so the sample's
  *age* is the only field that says it is gone; the dwell never reached its bound; no disarm.
- **mission_completion** — the session clears with `left_phase5`, the hold on the wheel is released,
  and the disarm that follows is attributed to the **native** transition, not to Phase 5.

**Negative controls** — each paired with the control that the unmutated rows do *not* refuse:

| Mutation (on rows production actually produced) | Refusal |
|---|---|
| an armed session that changes under the rollout | `session_change` |
| a Phase 5 stop disarm with every authorization row cleared | `disarm_unaccounted` |
| a repeated `cycle_sequence` | `sequence_regression` |
| an operator capture whose `owner` disagrees with the log | `operator_disagreement` |

The operator-disagreement control is paired explicitly with its accept case
(`test_an_operator_capture_that_agrees_with_the_log_is_accepted`); the other three are paired with the
positive assertions on the same unmutated rows in the sections above, so a tool that simply refused
everything would fail those. That pairing is the point: a suite that only ever asserts a refusal proves
the tool can be made to refuse something, and a tool that refuses everything satisfies it.

The mapping check was itself shown to be able to fail
(`test_the_resolution_rejects_a_mapping_production_does_not_support`). Writing it found a real defect
in the check: it originally accepted any statement *mentioning* `.<field>`, so a mapping for `reason`
was validated against the `strncpy` that writes `reason_token` and merely reads `plan.reason`. It now
requires the field to be a write target. Running it also caught two of this task's own misdeclared
expressions (`vision_quality` and `vision_sample_us` are assigned from `_phase5_evidence_verdict`, not
`_phase5_rollout_verdict`).

---

## 6. Operator status (step 6)

The three messages carry a superset of the reconstruction's fields — declared field counts are 40 in
`PHASE5_OPERATOR_GEOMETRY`, 54 in `PHASE5_OPERATOR_ROLLOUT` and 24 in `PHASE5_OPERATOR_DISARM` — at a
finite configured rate on the onboard link, and each stream's size is zero until its topic is
advertised, so a topic with no producer holds no slot in the send budget.

Three properties are load-bearing and tested:

- **Read-only.** No stream has a `handle_message` or a `decode`, none publishes, and no file anywhere
  in `src/`, `msg/` or `ROMFS/` other than the dialect, the registry and the three stream sources
  names a `PHASE5_OPERATOR_*` message. A reader inside the vehicle would be the beginning of a control
  path with no design behind it.
- **No cross-clock subtraction.** Freshness is `now - received_monotonic_sec` on the ROS machine only;
  PX4 `hrt` timestamps pass through untouched. Mixing the two makes a working link look stale or a
  dead one look live depending on the two clocks' relative offsets.
- **Unknown and unavailable are distinguishable from stale.** A message that has never arrived reports
  `present: false`, not an age of zero.

---

## 7. ULog and reconstruction integrity (step 7)

The reconstruction refuses rather than guessing, and a refusal withdraws every derived section, so a
caller cannot read a partial answer as an answer. The refusals cover the cases the step names: a
missing log or required topic, an unknown protocol version, a non-monotone timestamp, a sequence that
does not advance, a session that changes inside one log, a disarm nothing authorized, and an operator
capture that disagrees with the log.

`phase5_landing_fault` is registered with the operator geometry stream *and* the logger deliberately:
a fault visible only on the wire cannot be reconstructed after the fact from the ULog a run leaves
behind.

---

## 8. Protection boundaries (step 9)

`tests/test_phase5_protection_boundaries.py` — **18 tests, all passing**:

| Boundary | How it is established |
|---|---|
| one wheel-control publisher | tree-wide search for a `fixed_wing_runway_control` publication: the only production holder is `FixedWingModeManager.hpp`; every other holder is a test translation unit |
| unchanged Phase 3 visual source blocks, calibration and config | `phase5_phase3_differential_test.py` plus the Phase 3 suites, which remain the reference |
| no in-flight Mission upload | no Phase 5 production or ROS file speaks the mission protocol (`MISSION_COUNT`, `MISSION_ITEM*`, `MISSION_ACK`, `MISSION_REQUEST`, `MISSION_CLEAR_ALL`, `mission_upload`, …), matched as names so that `REASON_MISSION_ITEMS_UNAVAILABLE` — a reason for *not* turning a mission into a target — is not read as speaking it |
| no Phase 5 airborne steering, no throttle or longitudinal override | no Phase 5 production file names an actuator or throttle quantity (`throttle`, `actuator_*`, `vehicle_thrust_setpoint`, `vehicle_torque_setpoint`, `manual_control_setpoint`, …) |
| the stock landing disarm stays reachable | every landing-disarm call site is accounted for, the Phase 5 release is named as a transition before it disarms, the stock timer still fires when Phase 5 is not holding, and the hold is an input to the stock path |
| manual / emergency / rearm / mode-exit / origin-refresh / `COM_DISARM_LAND` races | the named checks in `phase5_rollout_snapshot_test.py`, `phase5_commander_disarm_test.py` and `phase5_commander_disarm_integration_test.py` are required to still exist, so deleting one narrows what "verified" means and this file notices |

No Phase 5 production file publishes any topic other than the ones it owns, and the ROS chain
publishes nothing outside its own namespace.

---

## 9. Reviewed test-pin change (disclosed)

One pinned expectation was updated during this work and is disclosed here rather than left for a
reviewer to find:

`PX4-Autopilot/test/phase5_evidence_admission_test.py` — the `REQUIRED_VALUES` pin for the evidence
gate's refusal codes (`declared_reasons: 15`, `reachable_reasons: 15`, `reasons_observed_bitmask:
0b1111_1111_1111_1110`, i.e. bits 1..15 with `REASON_NONE` excluded).

The file is untracked in the PX4 submodule, so git cannot show the previous value; what can be checked
is that the pin is **correct now**: `Phase5Evidence.h`'s `enum Reason` holds 16 enumerators including
`REASON_NONE`, so exactly 15 are declared and the bitmask covers exactly the non-`REASON_NONE` set.
A pin updated by the change it is meant to detect is precisely the case a reviewer must look at, which
is why it is named here instead of being folded into a passing run.

The `PINNED_CONSTANTS` block in the same file was **not** changed; it was verified this session to
equal production: `protocol_version` 1, `min_lease_ttl_us` 50 000, `max_lease_ttl_us` 1 000 000,
`max_heading_sample_age_us` 1 000 000, `max_landed_sample_age_us` 1 000 000, `heading_limit_rad` π.
No control constant moved.

---

## 10. Blocking conflict: the Phase 3 boundary guard rejects a Phase 5 wire field

**The fixed parent verification command exits 1.** Everything this delivery built passes; the gate is
red on one Phase 3 entrypoint, and the cause is a field name, not a behaviour. This section is the
finding, the attribution, and the decision it forces. It is placed before the command records because
it is the headline result of the run.

### 10.1 What fails

```
cwd  = /home/raychill/FixedWing_Vision_Landing
argv = ["/usr/bin/python3","/home/raychill/FixedWing_Vision_Landing/scripts/verify_phase5.py"]
exit = 1
report.json sha256 = be6f8e28e16ecc819a8bc5c57e9aafa482aa8060f11be317b40d39a19648562b
aggregate_acceptance = {"accepted": false, "reasons": [
  "px4_phase3_ground_alignment_protocol: nonzero_exit: ... ran=4 failures=1 errors=0 skips=0
   failing_ids=['test_no_raw_visual_angles_cross_the_px4_boundary']"]}
```

Reproduced standalone, with the same result:

```
cwd  = /home/raychill/FixedWing_Vision_Landing/PX4-Autopilot
argv = ["/usr/bin/python3","test/phase3_ground_alignment_protocol_test.py"]
exit = 1
FAIL: test_no_raw_visual_angles_cross_the_px4_boundary
  File "test/phase3_ground_alignment_protocol_test.py", line 43, in ...
    self.assertNotIn("heading_error_deg", boundary)
AssertionError: 'heading_error_deg' unexpectedly found in ...
```

### 10.2 Cause

`test_no_raw_visual_angles_cross_the_px4_boundary` reads the two Phase 3 boundary message files **and the
whole MAVLink dialect** and asserts `assertNotIn("heading_error_deg", boundary)` — a **substring**
predicate. This delivery's operator status message declares

```xml
<field type="float" name="runway_heading_error_deg" units="deg">Handoff heading less the runway length
axis, wrapped.</field>
```

`runway_heading_error_deg` **contains** `heading_error_deg`, so the guard fires. Nothing else about the
message is involved: it is a read-only, outbound, Phase 5 operator field computed inside PX4 from the
accepted handoff yaw and the uploaded runway axis. It is not a raw image-relative angle, it does not
cross the Phase 3 vision→PX4 boundary (it travels PX4→companion), and it carries no authority. The
guard's own stated intent — "raw image-relative angle fields are not part of this PX4 boundary" — is not
violated; its substring predicate is over-broad, and the collision is accidental.

### 10.3 Attribution: this delivery introduced it, and the evidence says so

| Evidence | Value |
|---|---|
| Last gate run before this one (`outputs/phase5_commander_stop_verification/report.json`) | `px4_phase3_ground_alignment_protocol` → `passed`, ran 4, failures 0, **exit 0**; aggregate **accepted** |
| That report written | 2026-10-11 03:37:37 −0700 |
| `development.xml` last written | 2026-10-11 04:00:00 −0700 (this delivery's step-6 dialect work) |
| `git show HEAD:...development.xml \| grep heading_error_deg` | no match — the field is uncommitted |
| `git diff` of the nested mavlink submodule | the field appears as an addition inside the +184-line Phase 5 message block |
| Frozen triad fingerprint in this run | `matches: true` — the SDF triad did **not** drift |
| Phase 3 `..._state` entrypoint in this run | `waived_baseline`, the 3 reviewed signatures — unchanged |

The guard reads the same working-tree file the 03:37 run read. It passed then and fails now, so the
colliding name appeared in between: this delivery introduced the regression, 23 minutes before its own
gate run. It is not a pre-existing baseline failure and not triad drift.

### 10.4 Why it is not fixed here

Four fixes exist. Three of them change a contract this goal is not approved to change, and the fourth
loses an observable the field matrix claims:

- **Narrow the guard** to a token/word-boundary match, or scope it to the two Phase 3 boundary messages
  it is actually about. Cleanest technically — it restores the guard's stated intent, touches no Phase 5
  artifact and invalidates no evidence — but it edits a frozen Phase 3 baseline assertion. Phase 3
  baseline changes may not be self-approved by this goal, and the approved constraint is explicit that
  the G001 waiver may not be broadened, which includes quietly rewriting the assertion the waiver is
  pinned against.
- **Rename the field everywhere** it appears: the dialect, the uORB field on `Phase5LandingTarget.msg`
  (a G003-era artifact that earlier accepted evidence bundles reference), the producer, the stream, the
  ROS field lists, `scripts/phase5_reconstruct.py`'s row reader and the tests. Consistent and lossless,
  but it changes a previously accepted data contract and invalidates hashes recorded in earlier evidence.
- **Rename it on the wire only, with an alias at the transport boundary.** Smallest diff — the dialect
  and the stream header are already this delivery's, and the ROS side translates the name back. But it
  leaves two names for one quantity and exists to evade a text scan, which is a bad precedent for a
  guard whose whole job is to be hard to evade.
- **Drop the field from the operator message**, keeping it on the uORB topic and in the ULog.
  Mechanically safe — `_reconstruct_geometry` reads per-row fields and would report `None` rather than
  refuse — but it would make the operator reconstruction report a null where the log reports a number,
  and §3's matrix claims the field travels both ways.

None of these is a call this goal may make on its own, so the decision goes back rather than being
taken. The recommendation is narrowing the guard, for the reasons above; the alternatives are listed
with their costs so the choice can be made without re-deriving them.

### 10.5 What is unaffected

29/29 Phase 5 modules acceptable (641 tests, 0 failures, 0 errors), all six ROS entrypoints and both
repo entrypoints pass, the Phase 3 waiver is unchanged and limited to the three approved signatures with
a matching fingerprint, and the frozen SDF triad is unchanged.

---

## 11. Command records

### 11.1 The fixed parent verification command

| field | value |
|---|---|
| cwd | `/home/raychill/FixedWing_Vision_Landing` |
| argv | `["/usr/bin/python3","/home/raychill/FixedWing_Vision_Landing/scripts/verify_phase5.py"]` |
| exit code | **1** |
| `report.json` sha256 | `be6f8e28e16ecc819a8bc5c57e9aafa482aa8060f11be317b40d39a19648562b` |
| `generated_at_utc` | `2026-10-11T11:34:36Z` |
| `schema` | `phase5_verification_report/v1` |
| `aggregate_acceptance` | `{"accepted": false, "reasons": ["px4_phase3_ground_alignment_protocol: nonzero_exit: ... failing_ids=['test_no_raw_visual_angles_cross_the_px4_boundary']"]}` |
| `continuing_waiver_fingerprint.matches` | `true` |
| Phase 5 coverage | `present: true`, 29 modules discovered, 29 acceptable, 641 tests run, 0 failures |
| evidence bundle | complete, 106 files, `/home/raychill/FixedWing_Vision_Landing/outputs/verify_phase5` |

The nine fixed entrypoints:

| entrypoint | exit | classification | ran | failures |
|---|---|---|---|---|
| `px4_phase3_ground_alignment_state` | 1 | `waived_baseline` (3 reviewed signatures) | 27 | 3 |
| `px4_phase3_ground_alignment_protocol` | 1 | **`rejected`** | 4 | 1 |
| `ros_runway_state_estimator` | 0 | `passed` | 18 | 0 |
| `ros_fixedwing_visual_guidance` | 0 | `passed` | 20 | 0 |
| `ros_px4_interface` | 0 | `passed` | 27 | 0 |
| `ros_runway_vision` | 0 | `passed` | 7 | 0 |
| `ros_bringup` | 0 | `passed` | 14 | 0 |
| `repo_tests` | 0 | `passed` | 192 | 0 |
| `repo_scripts_tests` | 0 | `passed` | 187 | 0 |

The Phase 3 waiver is unchanged: still limited to the three approved signatures and the fingerprint, and
no assertion in either Phase 3 suite was edited by this work. The G001 gate treats any drift — including
the reviewed failures disappearing — as a rejection, and that behaviour is itself covered by the 118
tests in §11.2.

This bundle is preserved at `outputs/verify_phase5_run_20261011_phase3_guard_blocked/` (byte-identical
`report.json`, sha256 above) so that a later run cannot overwrite the evidence for this result.

### 11.2 Focused commands

| # | cwd | argv | exit | result |
|---|---|---|---|---|
| 1 | `PX4-Autopilot` | `["/usr/bin/python3","test/phase5_operator_reconstruction_test.py"]` | 0 | `Ran 35 tests`, OK — production driver built and driven, 17 checks / 0 failures, 84 mappings resolved |
| 2 | `ros_ws/src/phase5_landing_heading` | `["/usr/bin/python3","-m","unittest","discover","-s","tests","-p","test_*.py"]` | 0 | `Ran 183 tests`, OK across the 7 Phase 5 ROS modules |
| 3 | repo root | `["/usr/bin/python3","tests/test_g001_phase5_verifier_gate.py"]` | 0 | `Ran 118 tests`, OK |
| 4 | `PX4-Autopilot` | `["/usr/bin/python3","test/phase3_ground_alignment_protocol_test.py"]` | 1 | `Ran 4 tests`, 1 failure — the blocker in §10, reproduced standalone |
| 5 | `PX4-Autopilot` | `["ninja","-C","build/px4_sitl_default","-j","<nproc>","bin/px4"]` | 0 | 399/399 steps, 0 errors, 0 warnings; `bin/px4` sha256 `8cd8a9ab83eb25d9bd759a2b10a27ffbeeececf3f797383154049d2e60167005` |
| 6 | `PX4-Autopilot` | `["ninja","-C","build/px4_sitl_mavlink-dev","-j","<nproc>","bin/px4"]` | 0 | 804/804 steps, 0 errors, 0 warnings; `bin/px4` sha256 `db71622e9fc4d2e13ca0740312d058e0668fcc2bb7312a0958e3e0c29f5aabf3`; the dialect generates and the three operator streams link (§11.3) |
| 7 | `PX4-Autopilot` | `Tools/astyle/check_code_style.sh <file>` over the 59 changed `.c/.cpp/.h/.hpp` sources | 123 | 32 report a formatting issue; see §11.4 |

Command 2 needs `PYTHONPATH=/opt/ros/noetic/lib/python3/dist-packages`; without it the ROS imports fail
and the run reports import errors rather than test failures. Only the environment was adjusted; the
`cwd` and `argv` above are exactly as run.

### 11.3 The dialect build

`px4_sitl_default` does **not** generate the `development` dialect: `build/px4_sitl_default/mavlink/` has
`common`, `minimal` and `standard` only, and contains no `PHASE5_*` message. The `PHASE5_OPERATOR_*`
stream registration in `mavlink_messages.cpp` sits behind `#if defined(MAVLINK_MSG_ID_...)`, so in that
configuration the three streams compile to nothing **and the build still succeeds**. `px4_sitl_mavlink-dev`
is the configuration that generates `build/px4_sitl_mavlink-dev/mavlink/development/`, and before this
run that directory held only the two older Phase 5 handshake messages. `phase5_operator_status_stream_test.py`
pins the declaration, the registration, the onboard-link configuration and the payload size arithmetically
— it cannot see whether the dialect was ever generated, which is why the build is recorded here rather
than left implied.

Built and verified:

| field | value |
|---|---|
| cwd | `/home/raychill/FixedWing_Vision_Landing/PX4-Autopilot` |
| argv | `["ninja","-C","build/px4_sitl_mavlink-dev","-j","<nproc>","bin/px4"]` |
| exit code | **0** — 804/804 steps, 0 errors, 0 warnings |
| `bin/px4` sha256 | `db71622e9fc4d2e13ca0740312d058e0668fcc2bb7312a0958e3e0c29f5aabf3` |
| generated dialect | the three messages are present: `development/mavlink_msg_phase5_operator_{geometry,rollout,disarm}.h`, included by `development/development.h` |
| generated ids and lengths | `PHASE5_OPERATOR_GEOMETRY` id 42004, 225 bytes; `..._ROLLOUT` id 42005, 229 bytes; `..._DISARM` id 42006, 161 bytes — all inside MAVLink v2's 255-byte payload cap, asserted here against the generated encoder rather than arithmetically against the XML |
| linked into the firmware | all three stream names are present in `build/px4_sitl_mavlink-dev/bin/px4`, so the registration is not compiled out in this configuration |

The same symbol check on `bin/px4` from `px4_sitl_default` finds **neither** the three operator streams **nor**
the pre-existing `PHASE5_LANDING_STATUS` handshake stream — the same configuration fact, and it is not
something this delivery changed. `make px4_sitl_mavlink-dev` is therefore the build a reviewer has to run
to exercise the operator transport.

### 11.4 Lint

The tree's own checker (`Tools/astyle/check_code_style.sh` per file, astyle 3.1) was run over all 59
changed PX4 C/C++ sources. **32 report a formatting issue.** One of them was written by this delivery —
`test/phase5_operator_reconstruction_driver.cpp`, which differed from the project's continuation-indent
rule by two lines. That file was reformatted (sha256 now
`502a5b95a5407b01e3c00d106e20527d3565b3608420c30ead4eaf2d0f24c954`) and now passes; the focused suite in
§11.2 row 1 was re-run against the reformatted file and still reports 35 tests, OK.

The other 31 are pre-existing uncommitted Phase 5 sources from earlier goals, and they were **not**
reformatted. Reformatting them would change the content of artifacts that earlier accepted evidence
bundles reference by path and by hash (for example
`outputs/phase5_g005_construction/…/verify_recovery.py` names
`PX4-Autopilot/test/phase5_g005_consumer_boundary_driver.cpp` as a changed-after-cut artifact), which
would make those bundles unreconstructable. The finding is reported instead. It is a formatting finding
only: the tree builds with 0 warnings and every changed module compiles.

---

## 12. Verification gaps and open items

0. **The gate does not accept, and it is reported rather than papered over** (§10). One Phase 3 guard
   rejects a Phase 5 wire field name by substring. Both available fixes change a contract this goal is
   not approved to change, so the decision is handed back rather than taken. Until it is taken, the
   fixed parent verification command exits 1 and this delivery is **not** accepted, whatever else in it
   passes.
1. **SITL is not run, and this delivery does not certify it.** Per the approved constraints, no
   simulator, no vehicle and no hardware migration were started. The Phase 3-only and Phase 5 SITL
   acceptance gates remain user-owned and manual. Nothing here is evidence of SITL or real-aircraft
   readiness.
2. **The operator transport is verified structurally, not over a live link.** The dialect, the
   registration, the onboard-link configuration and the ROS field lists are pinned as text and as
   recompiled policy; no MAVLink frame was actually exchanged, because that needs a running SITL. What
   is *not* covered is the wire itself: a payload that overruns 255 bytes (checked arithmetically
   against the XML, not against a generated encoder) or a rate that starves the link under load.
3. **The driver models the native landing auto-disarm, it does not execute Commander's stock timer.**
   The latch is written where the timer would have written it, and the ordering constraint that makes
   the transition label honest is documented in the driver. The stock timer's own reachability is
   covered by `test_phase5_protection_boundaries.py`, not by this driver.
4. **`_phase5_evidence_verdict` is modelled, not executed.** The driver latches the evidence the way
   `Phase5Evidence` would for the inputs a scenario sets. The gate itself is executed by
   `phase5_evidence_admission_test.py`, which compiles and drives it; the two together cover it, and
   neither alone does.
5. **Attribution of pre-existing work is not claimed** (§1.4). A reviewer wanting per-goal authorship
   will not find it in the worktree.

# Phase 5 corrected execution — steps 1–8 record

Plan `plan-5ddd7441-99dc-4946-b2f4-f7a14e4ce1af-eab36e16`, digest
`2b8f1332ef4e1bf9accbfca1caec580cfb3837774d71dbf7eabf6ba9f8a13db6`, approval
`24e5468a-86c2-4f12-bc19-e94d9bf28d3a`, consumed 2026-10-03T15:24:13.929Z.

Scope boundary carried from the receipt verbatim: this executed only that approved plan. It did not
authorise another plan, expand scope, or authorise SITL, aircraft operations, or snapshot pushes. No
SITL session and no hardware run was started; every result below is host software verification.

## 1. Change list

### Phase 5 evidence path (steps 2–5)

| Path | Change |
|------|--------|
| `PX4-Autopilot/msg/Phase5LandingEvidence.msg` | new — Phase 5 evidence sample |
| `PX4-Autopilot/msg/Phase5LandingEvidenceStatus.msg` | new — Phase 5 gate status |
| `PX4-Autopilot/msg/CMakeLists.txt` | register the two new topics |
| `PX4-Autopilot/src/modules/mavlink/mavlink_receiver.cpp` / `.h` | Phase 5 receiver branch; stamps receive time and publishes the sample |
| `PX4-Autopilot/src/modules/mavlink/mavlink_messages.cpp`, `mavlink_main.cpp` | stream registration |
| `PX4-Autopilot/src/modules/mavlink/streams/PHASE5_LANDING_STATUS.hpp` | new stream |
| `PX4-Autopilot/src/modules/mavlink/mavlink` (submodule) | `development.xml` message definition |
| `PX4-Autopilot/src/modules/logger/logged_topics.cpp` | log the Phase 5 topics |
| `PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/Phase5Evidence.{h,cpp}` | new — the gate: protocol version, boot nonce, flight/sender session, sequence, timestamp, TTL, heading; explicit clock domain and lease start |
| `PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/CMakeLists.txt` | build the gate |
| `PX4-Autopilot/src/modules/fw_mode_manager/FixedWingModeManager.cpp` / `.hpp` | subscribe the dedicated topic; replace `kPhase5EvidenceValidityPredicateAvailable=false` with the real gate; bind boot + armed session + this flight's takeoff and a fresh `landed=true`; post-LAND publish site |
| `ros_ws/src/phase5_landing_heading/**` | new package: independent transport and lifecycle calling the original `SemanticAdapter` directly (ports 14581/14541) |

Phase 5 does **not** instantiate `GroundAlignmentBridge`, does not use the Phase 3 request send queue,
and does not publish to `ground_alignment_request`.

### Step 6 and step 7 evidence

| Path | Change |
|------|--------|
| `PX4-Autopilot/test/phase5_neutral_reset_composition_harness.cpp` | new — composes the gate into the arbiter across the seam neither existing harness covered |
| `PX4-Autopilot/test/phase5_neutral_reset_composition_test.py` | new — 16 tests: builds and runs the harness, pins the measurements, two seam mutants, and holds the model to the manager's field list |
| `PX4-Autopilot/test/phase5_evidence_validity_state_test.py` | rewritten to pin the new wiring (23 tests) |
| `PX4-Autopilot/test/phase5_navigator_landing_binding_test.py` | **fix found by step 8**: added `Phase5Evidence.cpp` to the link and compile source lists — step 4's manager change had left the harness with an undefined reference to `Phase5Evidence::evaluate` |

### Phase 3 left alone

`GroundAlignment.cpp` / `.h`, the Phase 3 receiver branch, and the request queue are unmodified. The
two Phase 3 `.msg` files differ from `HEAD` only in comments and constant layout: with comments and
constant declarations stripped, the field lists are byte-identical to `HEAD`
(`GroundAlignmentRequest.msg` `6503b7f5bcabca4ad7f50e7cd28766d7`, `GroundAlignmentStatus.msg`
`7f8be1160429773066bb10bc51571e53`).

## 2. Acceptance mapping

| Approved-plan requirement | Evidence |
|---|---|
| Step 3: independent transport and lifecycle, no `GroundAlignmentBridge`, no Phase 3 request queue, no `ground_alignment_request` publish | `phase5_landing_heading` isolation suite, 16/16 OK: `test_it_does_not_import_subclass_or_name_the_phase3_transport`, `test_the_only_phase3_topic_reference_is_a_read_only_subscription`, `test_phase5_endpoints_are_distinct_from_phase3` (14581/14541 vs 14580/14540) |
| Step 4: real validation replacing the `false` predicate | `Phase5Evidence::evaluate` + `phase5_evidence_validity_state_test.py` 23/23 OK; admission harness 24/24 OK |
| Step 4: reject replay / out-of-order / future / expired timestamps, out-of-range TTL, invalid headings; duplicate reads do not renew the lease | admission harness (24 tests) drives each refusal by name |
| Step 5: must observe this flight's takeoff then a fresh `landed=true`; initial ground `landed=true` and takeoff roll and `handoff_eligible` alone must not authorise | composition harness `takeoff_roll_is_not_a_rollout_window` over 400 roll cycles in which a message valid at *every* wire rule is offered on every cycle: 0 vision cycles, 0 resets, 400 refusals all named `NOT_AIRBORNE` |
| Step 6: one `wheel_steering_neutral` cache+integrator clear, then native NAN, no repeated neutral | composition harness: lease holds 10 cycles past the grant, release lands on cycle 11, exactly 1 reset, then 189 further cycles with 0 resets and 0 vision cycles; a 100-cycle refused stream costs 1 reset total and 0 extra resets |
| Step 6: telemetry matches actual arbitration | `phase5_evidence_validity_state_test.py` `test_the_publisher_re_derives_nothing` — the bridge and the actuator read the same verdict; plus `the_wheel_is_published_on_exactly_the_owned_cycles` over the whole corpus |
| Step 6: post-LAND publish coverage and per-cycle mutual exclusion | composition harness: publish allowed on 1153 of 1233 cycles, `unowned_but_publishing == 0`, `a_cycle_the_arbiter_does_not_own_is_left_to_native`, `a_reset_cycle_is_always_neutral_with_no_heading` |
| Step 7: update only Phase 5-owned tests pinned to the old implementation; add positive/negative and mutation checks; keep Phase 3 tests and frozen fingerprints | one file rewritten (`phase5_evidence_validity_state_test.py`), all other Phase 5 suites unchanged except the step-8 link fix; 3 seam mutants asserted to compile and then to fail a named check. Phase 3 guard 27 run / 3 failed / 0 errors — exactly the waived IDs; the four frozen Phase 3 ROS hashes still match (`test_recorded_hashes_match_the_repository`) |
| Step 8: tests + build + gate | below |

## 3. Publish-cycle evidence

From `phase5_neutral_reset_composition_harness.cpp`, 34 checks, 0 failures, 1233 composed cycles. The
harness prints `CHECK` lines only on failure, so the check *set* is pinned by source equality in the
companion test plus the harness's own `total_checks` counter — a run with no output is not evidence
that the checks ran.

| Quantity | Value |
|---|---|
| `composition_cycles_observed` | 1233 |
| `composition_publish_allowed_cycles` | 1153 |
| `composition_vision_cycles` | 58 |
| `composition_reset_cycles` | 6 |
| `takeoff_roll_cycles` / `takeoff_roll_publish_allowed_cycles` | 400 / 400 (publish-eligible, never vision) |
| `takeoff_roll_vision_cycles` / `takeoff_roll_resets` / `takeoff_roll_alarms` | 0 / 0 / 0 |
| `quiet_vision_cycles_inside_the_lease` / `quiet_release_cycle` | 10 / 11 |
| `quiet_resets_total` / `quiet_resets_after_the_release` | 1 / 0 |
| `quiet_alarm_cycles_after_the_release` | 189 |
| `refused_stream_resets_total` / `refused_stream_extra_resets` | 1 / 0 |
| `refused_stream_invalid_reason_cycles` / `refused_stream_named_refusals` | 100 / 100 |
| `session_change_resets` / `session_change_vision_cycles` | 1 / 0 |

The two seam mutants:

* `the_gate_verdict_is_ignored` — the four verdict fields forced true with a fixed heading. Compiles,
  then fails `takeoff_roll_is_not_a_rollout_window`, and `takeoff_roll_vision_cycles` rises above 0,
  which is asserted separately so the check cannot pass for an unrelated reason.
* `evidence_received_is_dropped_at_the_seam` — the arrival flag dropped. Compiles, then fails
  `a_refused_stream_is_reported_as_an_invalid_message_and_not_as_silence`, which is the only check that
  distinguishes a quiet bridge from a refused one.

## 4. Step 8 verification result

Environment for every command: `PYTHONPATH=/opt/ros/noetic/lib/python3/dist-packages`.

| Suite | Result |
|---|---|
| PX4 Phase 5 host suites (10 files) | **209 tests, all OK** |
| `ros_ws/src/phase5_landing_heading/tests` | **102 tests, OK** |
| repo `scripts/tests` | 187 tests, OK |
| repo `tests` | 155 tests, OK |
| PX4 Phase 3 guard `test/phase3_ground_alignment_state_test.py` | 27 run, 3 failed, 0 errors — exactly the waived IDs |
| PX4 Phase 3 protocol `test/phase3_ground_alignment_protocol_test.py` | 4 tests, OK |
| `make px4_sitl_mavlink-dev` (build only) | exit 0, 830/830, `bin/px4` linked |
| `scripts/verify_phase5.py --evidence-dir outputs/phase5_g005_corrected_acceptance` | exit 0; `aggregate_acceptance.accepted = true`, no reasons |

The gate discovered and ran the new composition test as entrypoint 07 without any registration step,
and `phase5_coverage.discovered_modules` names it.

The three Phase 3 guard failures are exactly
`test_front_contact_plane_matches_the_measured_rear_contact_depth`,
`test_front_steer_mapping_preserves_the_verified_phase3_sign`, and
`test_phase4_passive_trace_is_built_and_sdf_is_synchronized` — the same three the gate classifies as
waived, with the same reasons. No new or drifted Phase 3 failure.

Gate waiver fingerprint, all four MATCH before and after the build:

```
phase3_state_test_sha256          9dc5f72e23002bcb4a9dd313b0ad2098ff46a2d0199add9bc35c2d3df53e9aab
phase3_sdf_sha256                 833e52ef4b7f76b7dfe272445f27af248862640b0a6ae501465a183ed6449df3
phase3_sdf_last_generated_sha256  833e52ef4b7f76b7dfe272445f27af248862640b0a6ae501465a183ed6449df3
gazebo_submodule_revision         8b972f4360f4db8327932ee134383baa6b15dd2c
```

SDF triad, recorded before and after `make` to prove the build did not shift it (the jinja generator
regenerates `.sdf` and `.last_generated` in place on every build):

```
before  sdf=833e52ef…  last=833e52ef…  combined=8e894adefd10e5bf38ba64cf03c4e66e3aafbb4590ced42227c345aa219f158f
after   sdf=833e52ef…  last=833e52ef…  combined=8e894adefd10e5bf38ba64cf03c4e66e3aafbb4590ced42227c345aa219f158f
```

Build artefact check: `mavlink_msg_phase5_landing_evidence.h` is present under
`build/px4_sitl_mavlink-dev/mavlink/development/`, and the two uORB topic sources
(`phase5_landing_evidence.cpp`, `phase5_landing_evidence_status.cpp`) are generated and included in
`uORBTopics.cpp` — 14 files in the build tree reference the new topic.

## 5. Verification gaps

1. **`ros_ws/src/phase5_landing_heading/tests` is outside the gate.** `verify_phase5.py`'s
   `build_entrypoints()` is a fixed nine-entrypoint list and does not include the package step 3
   created, so its 102 tests are green but are not run by the acceptance gate. Closing it is a
   one-entry addition to that list. **Not made**: the fixed entrypoint list is the gate's own contract
   and changing it is outside this plan.
2. **The ROS suites are PYTHONPATH-sensitive.** Without
   `PYTHONPATH=/opt/ros/noetic/lib/python3/dist-packages`, repo `tests` reports 2 failures
   (`ModuleNotFoundError: rospy`, `roslib`) and the Phase 5 ROS suite skips 3. Both disappear with the
   path set, which is what the gate does by default (`DEFAULT_ROS_PYTHONPATH`). This is an environment
   prerequisite, not a code gap — recorded because the failure looks exactly like a regression.
3. **The composition model is a copy.** `Phase5ModelMatchesProductionTest` holds every assignment in
   the harness to the same pinned statement the manager test pins, but statement-level equality cannot
   see a divergence that preserves the text. The two seam mutants cover two such divergences only.
4. **Build-only, not run.** `make px4_sitl_mavlink-dev` proves the message and stream registration
   compiles and links; it does not prove the message appears on the wire. That needs a SITL session,
   which this receipt does not authorise.
5. **Software green is not acceptance.** No SITL run, no hardware run, and no aircraft operation was
   performed. Per the plan, passing software tests is not SITL or real-vehicle acceptance.
6. **`attribution_uncertain` retained.** The audit SHA-256
   `98d36513906861c588275e8d203a8ee0fe5cda2b0b9fb559c6ae1dbb1ac6d92f` byte match does not establish
   that every change is attributed or accepted. No uncommitted change was reset, no audit history was
   overwritten, and the exact G001 waiver was not widened.

---

# Rework addendum — the release is held, not pulsed (2026-10-05)

This section is appended, not substituted. Sections 1–5 above are the record of the execution they
describe and are left as they were; the two claims they make about the shape of a release are
superseded here, and the measurements in §3 that change are restated. Nothing above is edited.

## R1. The finding

Bounded review finding **G005-NEUTRAL-CONSUMPTION**: the release published `wheel_steering_neutral`
for exactly one cycle and then returned to native. `fixed_wing_runway_control` is a latest-value
topic read by `FixedwingAttitudeControl` on its own schedule, so a controller that did not run on
that cycle read only the *next* publish — the native one, whose `wheel_steering_heading_rad = NAN` is
defined to **preserve** the cached setpoint. The stale visual heading then kept actuating and the
integrator written with it was never reset. Reproduced offline with the production arbiter and the
unmodified wheel controller: the cache held `0.800000 rad` while the vehicle yaw was `0.250000 rad`
and the integrator was `0.004189`.

The existing full-chain harness could not see it because it ran one wheel cycle per manager cycle and
asserted immediately after the release — an interleaving in which the pulse is always consumed.

## R2. What changed

The release became a **state the arbiter holds** rather than a pulse it emits. It ends on evidence
that the controller read it, and on nothing else — no timer, no cycle count, no rate assumption.

| File | Change |
|---|---|
| `runway_takeoff/Phase5Rollout.h` | `Inputs::wheel_consumer_heartbeat_us`; `State::reset_pending/reset_started_us/reset_ack_us/reset_acks/reset_alarm`; `Verdict::reset_pending`; `kResetAcksNeeded = 2`; `beginReset()`/`advanceResetAcks()` |
| `runway_takeoff/Phase5Rollout.cpp` | the hold block (outranks fresh evidence and a carried obligation); a reset in flight converts across a session change instead of being dropped; acks counted only on authoritative cycles |
| `FixedWingModeManager.{hpp,cpp}` | `uORB::SubscriptionData<landing_gear_wheel_s>`; the heartbeat read before `Phase5Rollout::evaluate`; `status.reset_pending` published |
| `msg/Phase5RolloutStatus.msg` | `bool reset_pending`, and the `owner == neutral_reset` contract restated as a hold |

`landing_gear_wheel` is published by `FixedwingAttitudeControl` and by nothing else, so its timestamp
is the controller's own `hrt_absolute_time()` on the same clock as the manager's `now`. Two
heartbeats, each strictly newer than the reset's own publish and than the last counted: two and not
one because the topic is latest-value, so a heartbeat published *after* the reset is not the same as
a read after it — two consecutive samples of the same serialized thread prove the second read began
after the first was published, and the first after the reset's stamp.

**Frozen controller constraints held.** `FixedwingAttitudeControl.cpp`, the Phase 3 vision algorithm,
mapping, validity rules, `SemanticAdapter`, the wheel controller, the existing launch parameters and
the one-way handoff are untouched. `front_steer`/rudder synchronisation, the Phase 3 fixed takeoff
throttle, in-air visual control, centreline tracking and in-flight mission rewriting are untouched.
No SITL, no Gazebo, no hardware.

## R3. Semantics preserved

`neutral_reset_issued` is still true only on the cycle a release is first published, so
`reset_cycles` still counts releases and every existing assertion about it is unchanged. The new
`reset_pending` is true on every cycle of the hold *including* the release, so a reader can tell a
wheel that is neutral because a clear is outstanding from one released and settled.

## R4. Regressions added

| Where | What |
|---|---|
| `phase5_rollout_snapshot_harness.cpp` | 12 checks: a release the controller never reads is never handed back; a skipped reset never becomes a native NAN cycle; a stopped controller costs one release and no more; the hold ends when the controller runs again; the wheel carries the neutral for exactly the reads it needs; every held cycle carries it again; a stale heartbeat does not end it; a slow controller is held for and never steered past; fresh evidence cannot shorten it; a hold outliving its session is owed to the next one |
| `phase5_neutral_reset_composition_harness.cpp` | 2 new scenarios over the gate↔arbiter seam: a controller that stops before the lease lapses and is never handed a heading again (190 cycles after the release, 0 finite headings, 1 reset); fresh valid evidence arriving while the release is unread, which cannot take the wheel (50 cycles) and does when it is read |
| `phase5_navigator_landing_binding_harness.cpp` | the full chain: the cycle after the release is asserted still held, and the native/capture cycle is reached by driving the real controller until it reads — the reviewer's interleaving, executed rather than assumed |
| `phase5_evidence_validity_state_test.py` | the heartbeat is pinned statement by statement, plus three mutants (caller's clock, read before refresh, wrong topic) and a header assertion that the subscription is the controller's own topic |
| `phase5_landing_full_chain_test.py` | 2 behavioural mutants: the release put back to a pulse must fail `full_chain_the_release_is_held_until_the_controller_reads_it`; the heartbeat dropped to zero must fail `full_chain_the_hold_ends_on_the_controllers_read` |
| `phase5_rollout_snapshot_test.py` | `neutral_cycles_per_release` pinned to the two reads the rule needs, so the ack count cannot be relaxed from the Python side; `test_the_hold_outlives_the_cycle_it_is_reported_on` pins the `reset_pending` field, its copy from the verdict, and its position *outside* the `!arbiter_owns_wheel` clearing block — a refactor that moved it inside would make the hold invisible on exactly the bounced cycles it spans while every behavioural check stayed green |

Superseded in §3 above: `the_release_costs_exactly_one_cycle`, `quiet_resets_total` read as "one
cycle of neutral", and the composition counts. The composition harness now reports 2024 cycles and
the measured hold length as `quiet_hold_cycles`.

## R5. Residual

Two consumer publications inside the caller's own publish window would end a hold after one read.
`FixedwingAttitudeControl` schedules at 20 ms and the manager's nominal cycle is 20 ms, so reaching
that requires the controller to run twice within a single manager cycle. It is not defended against;
it is recorded here, and it is strictly narrower than the defect the hold replaces.

## R6. The harness could not have seen the hold, and that is a defect of its own

Building the hold exposed a second error, in the test model rather than in the firmware, and it is
recorded separately because it is the reason the original full-chain suite reported the pulse as
correct.

`phase5_navigator_landing_binding_harness.cpp` drives a real `FixedwingAttitudeControl::Run()` one
cycle at a time, and to tell "the controller published this cycle" from "the controller published at
some point" it withdraws `landing_gear_wheel` before each run and reads it back afterwards.
`sim_withdraw` did that by **erasing the slot**, and `sim_publish` numbers each slot's publications
from a per-slot counter. Erasing therefore restarted the counter at 1, so the topic was published at
generation 1 on every single wheel cycle for the whole scenario.

The manager reads that topic through `uORB::SubscriptionData`, which is generation-tracked: `update()`
copies only when the generation moved. With the counter pinned at 1 it copied **once per scenario and
never again** — the manager's heartbeat was frozen at the first wheel cycle of the run, before any
release existed, so no release could ever be acknowledged and no hold could ever end. Eight checks in
the reworked chain failed this way before the model was fixed.

The defect is worth naming because it is exactly the failure the hold defends against, reproduced in
the test rig: a latest-value topic whose consumer is entitled to skip cycles, modelled as if a publish
were always a read. It also means the suite as it stood could not have distinguished a held release
from a pulsed one — the consumer in the model saw one sample per scenario either way.

The model now marks a withdrawn slot unadvertised and leaves the generation counter alone, which is
what uORB does: the counter is monotonic per topic, and a publication that stops and resumes goes on
from where it left off. `sim_read` still returns false for a withdrawn topic, so every "published
nothing this cycle" assertion is unchanged. Only `landing_gear_wheel` is generation-tracked in this
harness, so only the heartbeat path is affected; the three modules that compile this harness
(`phase5_landing_full_chain_test`, `phase5_navigator_landing_binding_test`,
`phase5_session_record_snapshot_test`) were all re-run against the corrected model.

# Rework addendum — the cleanup obligation outlives the session (2026-10-07)

Appended, not substituted. Everything above is the record of the execution it describes and is left
as it stands; where this round changes a shape those sections describe, the change is stated here.
This is rework round 7 of the same task, against review findings **G005-RESET-DROPPED-ON-INACTIVE**
and **G005-REPLAN-NOT-EXECUTABLE**.

## R7. The findings

**G005-RESET-DROPPED-ON-INACTIVE [major].** `runway_takeoff/Phase5Rollout.cpp:144–157` cleared
`latched_vision`, `neutral_owed` and `reset_pending` unconditionally on a cycle where
`session_active` was false, with nothing establishing that the wheel controller had consumed the
clear. Leaving a session is not evidence that a cache was cleared: the controller's own self-clearing
branch needs `fixed_wing_runway_control` to have gone *stale*, and the cycle that leaves the rollout
mode keeps publishing, so the topic stays fresh and the cached visual heading stays cached. The
reviewer asked for the unconsumed obligation to be kept until there is reliable consumption evidence,
for regressions covering a controller that skips an exit/re-entry cycle, and for the frozen
controller to stay frozen.

**G005-REPLAN-NOT-EXECUTABLE [major].** The previous replan proposal (`-33e9873f`) was rejected. This
round is the replacement, and it is executed rather than proposed: the sections below are what is on
disk and what was run.

Two further instances of the same family were found while executing and are fixed here as well, since
the finding is about *where an unconsumed obligation may be dropped* and both are places it was:

* the session-change carry read `state.latched_vision || state.reset_pending` and so dropped
  `neutral_owed` — the very field the exit path writes. A pilot who leaves the rollout mode and then
  disarms hits it in that order, and re-arms with the previous vision heading still in a controller
  that disarm does not restart.
* `beginReset()` rewound `obligation_started_us` and `reset_frames`, which `Phase5Rollout.h`
  documents as per-obligation and explicitly not rewound. Every epoch — a release, an exit, a session
  change — began with the full allowance again, which is the unbounded sending the bound exists to
  stop: "one obligation, one logical neutral reset" was true of the hold and false of its budget.

## R8. What changed

| File | Change |
|---|---|
| `runway_takeoff/Phase5Rollout.{h,cpp}` | the `!session_active` branch carries the obligation instead of clearing it; `Inputs::last_wheel_publish_us`; `State::cleanup_fault/neutral_frames_sent/obligation_started_us/stale_heartbeat_us`; `Verdict::cleanup_suspended/cleanup_fault/neutral_frames_sent`; `REASON_CLEANUP_SUSPENDED`/`REASON_CACHE_UNCONFIRMED`; `countNeutralFrame()`; the two-heartbeat disabled-branch proof; `kMaxNeutralFrames = 100` / `kMaxNeutralWindowUs = 2 s` |
| `FixedWingModeManager.{hpp,cpp}` | `_last_runway_control_publish_us`, stamped in `publish_runway_control()` so all eight publish sites cannot drift; the two new inputs wired before `Phase5Rollout::evaluate`; the three new status fields; the `P5R_ERR`/`events::send` alarm on the faulted transition |
| `msg/Phase5RolloutStatus.msg` | `bool cleanup_suspended`, `bool cleanup_fault`, `uint32 neutral_frames_sent` |
| `test/phase5_rollout_snapshot_harness.cpp` | 7 checks: the exit owes rather than publishes, the disarm after it carries the obligation, the session that inherits it spends it, the heading is gone the cycle after, and that the budget follows the obligation across the boundary from a non-zero count |
| `test/phase5_rollout_snapshot_test.py` | the 7 checks declared in `a_latch_never_crosses_a_session_boundary_or_a_bounce` |
| `test/phase5_navigator_landing_binding_harness.cpp` | three production-path blocks (R12) and the `sim_commit_params()` notification |
| `test/phase5_landing_full_chain_test.py` | 3 regression methods, and a sixth behavioural mutant that puts the `!session_active` branch back to dropping the obligation |

Nothing above is the frozen controller. `FixedwingAttitudeControl.cpp` is unmodified and read-only
here; the Phase 3 vision algorithm, mapping, validity rules, the wheel controller, the launch
parameters, the one-way handoff and `front_steer`/rudder synchronisation are untouched, as are the
Phase 3 fixed takeoff throttle, in-air visual control, centreline tracking and in-flight mission
rewriting. No SITL, no Gazebo, no hardware.

## R9. Carrying the obligation

`neutral_owed` is the same obligation as `latched_vision` and `reset_pending`, in the position that
means "there was no window". The exit branch sets it; the session-change carry now reads all three;
the release and the owed-reset branches spend it. One obligation, one logical neutral reset: repeated
publishes are the same clear waiting to be read, and the vision branch — the only place a heading
enters the cache, and so the only place an obligation is born — is the only place the budget starts
over.

The obligation therefore survives an exit, a bounce, a disarm and a re-arm, and is spent on the first
cycle that has a window. It is still not published on a cycle that has none, which is what keeps the
release off a topic another controller is writing.

## R10. The clearance proof that costs no publish

An obligation with no publish window at all would otherwise be unprovable, so the arbiter also asks a
question that needs no window: has the wheel controller taken its *disabled* branch? That branch — the
`else` reached exactly when `fixed_wing_runway_control` is older than the consumer's own 1 s freshness
bound — resets the integrator and clears the cached setpoint without reading anything the arbiter
wrote, so a read that began after the bound had passed proves the cached heading is gone.

"Began" is the difficulty, and it is why this takes two heartbeats. A heartbeat is stamped at the
*end* of the consumer's cycle and the read it stands for happened at or before that stamp, so one
heartbeat past the bound does not place the read past it. It arms the proof; a strictly later
heartbeat proves a second read, which began after the first was stamped and therefore after the bound
had already passed. The arm is **held rather than refreshed** — on a topic that is a bound past its
newest frame every later heartbeat satisfies the same test, so a branch that stored the newest one
each cycle would leave nothing for the strict comparison to be later than and the proof would never
complete. It is disarmed when the topic goes fresh again, so the next stretch of staleness earns its
own two heartbeats.

A zero `last_wheel_publish_us` does not arm it. Zero means the module has no record of a frame it
published, and a fresh restart must not be able to manufacture a clearance proof out of not knowing.

## R11. The bound, the fault, and the operator

Sending is bounded per obligation at **100 actual final neutral frames or 2 seconds from the first
actual frame, whichever comes first**. A cycle the arbiter had no window on publishes nothing and
costs neither. On exhaustion without proof the fault latches: cleanup publishing stops, `P5R_EN`-off
and a NAN are not read as a cleared cache, new Phase 5 vision authority is refused, the wheel is
handed back to native, and the condition is raised on the operator channel
(`fixedwing_position_control_p5r_cache_unconfirmed` / `P5R_ERR`-class) rather than only being written
to the log. The fault survives session changes and is **not** cleared by the disabled-branch proof,
because after the whole budget has failed to establish the cache the arbiter may not hand the wheel
back on a later observation of a controller whose behaviour over the interval it cannot account for.
Recovery is operator-led.

The state reports `cleanup_suspended` (owed, no window this cycle — the arbiter is still trying) and
`cleanup_fault` (spent, nothing more will be sent) as separate fields, so an operator reading the
topic cannot see "in abeyance" and "given up" as the same thing.

## R12. Regressions, on the production path

Existing abstract-scheduling and host-model checks are supplementary. What the finding requires is the
real `FixedWingModeManager` mode dispatch and final topic composition driven against the real
`FixedwingAttitudeControl` consumption, recording the per-cycle publisher, the final wheel fields,
the publish time, both consumer heartbeats, the controller cache and integrator, the owner, the alarm
and the longitudinal outputs. Three blocks were added to
`phase5_navigator_landing_binding_harness.cpp` for that:

1. **The consumer skips the whole exit.** Vision takes the wheel, `P5R_EN` goes off, and the next
   three cycles are asserted to leave the obligation standing with no wheel frame published, before
   `P5R_EN` returns and the carried obligation is spent — with the controller's cache and integrator
   read afterwards to show the heading the exit could not drop is gone.
2. **The controller clears itself with no publish at all.** The same exit, held for 70 cycles —
   well past the freshness bound — with the manager publishing nothing, until the disabled-branch
   proof discharges the obligation at zero cost to the send budget.
3. **The bound.** Vision, then the whole cap spent with the consumer never acknowledging, until the
   fault latches, the operator event is sent, the wheel is back to native, and a fresh piece of
   vision evidence is refused.

The sixth behavioural mutant puts the `!session_active` branch back to clearing the latch and the owed
reset, and `test_the_carried_obligation_is_load_bearing` requires
`full_chain_the_exit_leaves_the_obligation_standing` to fail by name under it.

## R13. Measured

The two new arbiter rules were also proved load-bearing by reverting each one and re-running the
snapshot suite, then restoring the source from a copy verified byte-identical by SHA-256:

| Reverted | Check that failed |
|---|---|
| the session-change carry back to `latched_vision \|\| reset_pending` | `the_obligation_survives_the_disarm_after_the_exit`, `the_session_that_inherited_the_obligation_spends_it` |
| the budget carry dropped and the `beginReset` rewind restored | `the_budget_follows_the_obligation_across_the_boundary` |

**Measured on the production path** (`phase5_navigator_landing_binding_harness.cpp`, rework round 7):

```
CHECK full_chain_the_exit_leaves_the_obligation_standing PASS rollout_published=1 cleanup_suspended=1 cleanup_fault=0 reset_pending=0 owner_token=native reason_token=cleanup_suspended
CHECK full_chain_the_exit_publishes_no_wheel_frame PASS published_anything=0
CHECK full_chain_the_carried_obligation_is_spent_on_re_entry PASS rollout_published=1 reset_issued=1 owner_token=neutral_reset runway_published=1 neutral=1 heading=nan
CHECK full_chain_the_heading_the_exit_could_not_drop_is_cleared PASS cached=nan integrator=0.000000
VALUE full_chain_proof_cycles 27
VALUE full_chain_proof_neutral_frames 0
CHECK full_chain_the_controllers_own_branch_discharges_the_obligation PASS cleanup_suspended=0 cleanup_fault=0 reset_pending=0 vision_authority=0 frames=0
CHECK full_chain_the_disabled_branch_really_cleared_the_controller PASS cached=nan integrator=0.000000
CHECK full_chain_the_bound_starts_from_vision PASS vision_authority=1
VALUE full_chain_bound_cycles 100
VALUE full_chain_bound_neutral_frames 100
CHECK full_chain_the_bound_stops_the_sending PASS cleanup_fault=1 cleanup_suspended=0 reset_pending=0 vision_authority=0 frames=100 reason_token=cache_unconfirmed
CHECK full_chain_the_bound_reaches_the_operator PASS the fault was latched without an event on the operator channel
SUMMARY checks=61 failures=0
```

`full_chain_proof_neutral_frames 0` is the point of R10: the exit's obligation is discharged at cycle
27 entirely by the controller's own disabled branch, with the manager publishing nothing at all
(`the_exit_publishes_no_wheel_frame`, `published_anything=0`) and spending none of the send budget.
`full_chain_bound_neutral_frames 100` is the cap: the fault latches on the hundredth frame with
`reason=cache_unconfirmed`, the operator event sent, and a fresh piece of vision evidence refused.

Suites run and green: all sixteen Phase 5 modules (PX4 host suites and the ROS
`phase5_landing_heading` suite, 133 tests) and the full acceptance gate
`scripts/verify_phase5.py --evidence-dir outputs/phase5_g005_rework_r7_cleanup_obligation_acceptance`,
which exited 0 with `aggregate_acceptance.accepted = true`, all sixteen discovered modules
`acceptable`, and the frozen Phase 3 baseline at exactly its waived `ran 27 / failures 3 / errors 0 /
skips 0` with `continuing_waiver_fingerprint.matches = true` against the reviewed values. The
snapshot suite stands at `checks=102 failures=0`.

## R14. Residual, and the authority it would need

**The LANDING residual is not removed and is not claimed to be.** A visual heading cached before the
rollout, with the vehicle in an automatic landing mode but *outside* an accepted Phase 5 session
(`session_active` false), leaves the landing controller publishing its own frame with
`wheel_steering_heading_rad = NAN` and `wheel_steering_enabled = true`. NAN preserves the cached
setpoint by definition, so the old heading can still actuate through that phase. The arbiter carries
the obligation and spends it on the first cycle that has a window, and the bound turns a cleanup that
cannot complete into a latched, alarmed, operator-led fault rather than a silent one — but within the
granted authority the risk is *detected*, not *automatically eliminated*.

Eliminating it automatically needs one of two things the grant does not include: editing the native
landing publish path so its NAN no longer preserves the cache, or letting PX4 publish a second
wheel-control frame over the landing controller's. Both are outside "bounded neutral-only cleanup
publishing" and outside the frozen-controller and single-final-publisher constraints, so neither was
done and neither was approximated. This is the concrete incompatibility the plan's escape clause asks
to be recorded, and the new authority it needs is stated in the accompanying completion record.

Boundary as everywhere above: host-side only. Nothing here was run against a simulator or an
aircraft. The dirty worktree and the G001 continuing-waiver fingerprint are preserved, and no
temporary process or background service was left running.

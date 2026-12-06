# Phase 5 G002 — PX4-owned landing-session record

Status: implemented and verified. This document is the design and provenance record for the
landing-session record; it is not a Phase 5 landing-geometry design.

## What the record is for

Every later Phase 5 goal needs two positions that PX4 itself estimated:

1. where the vehicle **actually was when the armed session started**, sampled **before Arm**, and
2. where it was — and which way it was pointing — at the **accepted Phase 3 handoff**.

The record exists so no later consumer has to substitute PX4 Home (the estimator's local origin),
the QGC planned home position, or a position sampled after Arm. In SITL the EKF local origin *is*
where PX4 Home sits, so a consumer that reaches for "home" silently gets the wrong point.

`GroundAlignment` already latches an accepted handoff, but its `CompletedHandoff` carries no
position and its state is cleared by `reset()` on every arm edge and on every exit from the takeoff
controller. The record is therefore a **sibling** of `GroundAlignment`, owned by
`fw_mode_manager`, with a lifetime that is deliberately not coupled to the takeoff-only reset.

## Files

| Path | Role |
|------|------|
| `PX4-Autopilot/msg/Phase5SessionRecord.msg` | Versioned uORB record (`PROTOCOL_VERSION = 1`), logged at 20 ms |
| `PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/LandingSession.h/.cpp` | The record type and its policy. Dependency-free: no uORB, no `hrt`, no `geo.h` |
| `PX4-Autopilot/src/modules/fw_mode_manager/FixedWingModeManager.{hpp,cpp}` | Adapts uORB to the record and publishes it |
| `PX4-Autopilot/test/phase5_session_record_snapshot_test.py` | Phase 5 snapshot suite (discovered by the G001 gate) |
| `PX4-Autopilot/test/phase5_session_record_snapshot_harness.cpp` | Host harness compiled against the production `LandingSession.cpp` |
| `PX4-Autopilot/test/phase5_session_record_mutation_probe.py` | Mutation probe: requires the snapshot suite to fail for each mutation. Deliberately not named `test_*.py`, so the gate never collects it |

`LandingSession` is free of PX4 headers on purpose: the suite compiles the **real production
source** with `g++` and executes the capture, rejection, invalidation and reprojection policy on
the host, instead of only asserting against source text. Textual assertions are used only for the
wiring that cannot be executed without a simulator.

## Message contract

`state` and `reason` use the same numbering in `LandingSession.h` and the `.msg`.

| State | Meaning |
|-------|---------|
| `STATE_IDLE` (0) | No open armed session. The newest usable disarmed estimate is being tracked. `reason` reports why the previous session closed (`DISARMED` / `REBOOT` on a disarmed cycle). |
| `STATE_ARMED` (1) | A session is open and the pre-Arm capture is frozen. `reason` is `NONE`, or `REARM` when this is the second or later armed session. |
| `STATE_HANDOFF_LATCHED` (2) | Complete: both captures recorded. The only state in which `valid` is true. |
| `STATE_INVALID` (3) | Invalidated for `reason`. Terminal for the armed session it invalidated. |

Rejection reasons: `PRE_ARM_CAPTURE_MISSING`, `NON_FINITE`, `STALE_POSITION`, `BOOT_MISMATCH`,
`SESSION_MISMATCH`, `ORIGIN_MISMATCH`, `BOOT_IDENTITY_UNAVAILABLE`, `NO_VALID_POSITION`.
Invalidation reasons: `DISARMED`, `REARM`, `REBOOT`, `MANUAL_ABORT`, `CHAIN_EXIT`.

Two invariants make the record fail-closed for consumers:

- **`valid` gates everything.** It is true only in `STATE_HANDOFF_LATCHED`.
- **Every `*_valid` flag means "usable".** `invalidate()` clears `pre_arm_valid`, `handoff_valid`
  and `refreshed_valid`, so no capture on an invalidated record claims to be usable even if a
  consumer reads only the per-capture flag. The captured values, timestamps and origin are
  retained as the diagnostic trace of what was frozen, and are only meaningful alongside `reason`.

## Capture rules

Both captures are tied to the cycle that actually produced them, and neither can be taken from a
later one. These two cycle rules are what the G002 rework tightened; both are enforced inside the
record type and *executed* by the snapshot suite, not merely asserted against source text.

**Pre-Arm capture — an estimate observed while disarmed.** The record tracks the newest usable
estimate it sees on the disarmed path, and the Arm transition freezes that, never the estimate
current on the Arm cycle itself. The Arm cycle is deliberately not a candidate: the arm command and
the estimator publish interleave, so nothing available at that instant can show the sample predates
the arming edge, and a position sampled after Arm is exactly what the record exists to exclude. A
session that never observed a usable disarmed estimate is refused
(`REASON_PRE_ARM_CAPTURE_MISSING`) rather than captured from that cycle, and a candidate that was
usable when observed but has aged past `kSampleTtlUs` by the time the vehicle arms is refused as
`REASON_STALE_POSITION`.

**Handoff position — the estimate of the cycle that accepted the handoff.** `GroundAlignment`
stamps an accepted `CompletedHandoff` with the cycle time it was handed, and the record is driven by
that same value, so it can resolve the acceptance back to the estimate it observed on that cycle.
The ownership order in `FixedWingModeManager::Run()` is what makes that possible: the record is
evaluated **before** the mode dispatch, because leaving the takeoff mode calls
`reset_takeoff_state()`, which clears the completed handoff the record still has to read. The claim
itself carries **no position** — `Handoff` names an accepted cycle and an accepted yaw, and the
record supplies the position from its own history — so a caller cannot pair the accepted yaw with an
estimate from any other cycle. An acceptance that cannot be resolved to a cycle the record observed
is refused as `REASON_SESSION_MISMATCH` rather than paired with whatever estimate is at hand.

- The WGS84 pair comes from `vehicle_global_position` and the local pair and frame from
  `vehicle_local_position`.
- Freshness is bounded by the **older** of the two estimator inputs, so a stalled global position
  cannot be masked by a still-fresh local position. Samples older than `kSampleTtlUs` (500 ms) or
  dated in the future are refused: a sample dated in the future cannot be shown to describe the
  current estimate.
- The Phase 3 handoff is added to the **same** session. It is refused unless the boot nonce, the
  armed session, the sample freshness and the estimator origin all match the pre-Arm capture. Both
  captures are write-once.
- The PX4-owned boot identity is read from the existing `ground_alignment_status` topic, so **no
  Phase 3 file was edited** to publish it.

## Lifetime

| Event | Effect |
|-------|--------|
| Normal handoff, takeoff, landing mission | Record stays `STATE_HANDOFF_LATCHED` and `valid` |
| Disarm | Session closed, both captures cleared, `reason = DISARMED`, `valid = false` |
| Rearm | New `armed_session_id`; the previous session's captures are **not** reused; `reason = REARM` |
| Reboot (changed boot nonce) | `STATE_INVALID`, `reason = REBOOT` — including while disarmed |
| Manual abort (`position_controller_landing_status.abort_status != NOT_ABORTED`) | `STATE_INVALID`, `reason = MANUAL_ABORT` |
| Exit from `AUTO_TAKEOFF` / `AUTO_MISSION`, including an external nav state | `STATE_INVALID`, `reason = CHAIN_EXIT` |

The first invalidation cause is kept: a later symptom cannot overwrite the reason an operator needs
to see. A rearm begins a fresh session, so `STATE_INVALID` is terminal for its session, not for the
vehicle.

**The chain is a navigation-state set, not a mission-item set.** A loiter or landing *waypoint*
inside a mission keeps `nav_state == AUTO_MISSION`, so the record is unaffected. Only a mode
**change** out of `AUTO_TAKEOFF`/`AUTO_MISSION` — a mode switch, RTL, or an operator taking over —
is treated as leaving the chain. That is the strict reading: the project's control philosophy is
fail-closed, and a consumer is starved rather than handed captures from an aborted session.

## Local-origin refresh

The estimator's local origin can move after both captures were taken. The record then reports a
**reprojection** of the locked WGS84 captures into the new frame:

- `origin_refresh_count` increments on a real origin change (compared on `timestamp`,
  `xy_reset_counter`, `ref_lat` and `ref_lon`, bit-exact — the values are copied verbatim from
  `vehicle_local_position` and never computed, so a tolerance would be the wrong instrument);
- `refreshed_origin_*` and `*_refreshed_local_*` carry the reprojected coordinates;
- the **captured** `pre_arm_*` and `handoff_*` points are never rewritten;
- `valid`, `state` and the captures are unchanged by a refresh.

This holds by construction, not by promise: the record type declares no target, setpoint or command
field, which the snapshot suite checks against the message definition. A refresh can therefore not
become new geometry.

The reprojection mirrors `MapProjection::project()` in `lib/geo/geo.cpp` (azimuthal equidistant,
`CONSTANTS_RADIUS_OF_EARTH`). The suite verifies it against an **independently written** great-circle
distance and initial bearing rather than against a copy of the projection, so a sign error or a
wrong radius cannot pass by agreeing with itself.

## Provenance

Recorded at goal start; every pre-existing worktree change was preserved.

| Item | Revision |
|------|----------|
| Project HEAD | `3fa2d9e82100cd49e5d5db4fdf486d654f532761` (`master`) |
| PX4 submodule | `d2da5c6aff70c98deca17329032f42747dd1a791` (`v1.17.0-alpha1-946-gd2da5c6aff`) |
| Gazebo Classic submodule | `8b972f4360f4db8327932ee134383baa6b15dd2c` (`heads/phase4-native-handoff-recovery`) |
| Phase 3 SDF triad (frozen) | `.jinja` `99030aeb…`, `.sdf` = `.last_generated` `833e52ef…` |
| Phase 3 state test (frozen, waived) | `9dc5f72e23002bcb4a9dd313b0ad2098ff46a2d0199add9bc35c2d3df53e9aab` |

The frozen Phase 3 triad and state test are byte-identical to the reviewed G001 waiver fingerprint,
both before and after the PX4 build — the build regenerates the SDF from the jinja deterministically
and did not shift it.

Artifact hashes:

| SHA-256 | Path |
|---------|------|
| `48e0ba4184df59f172c9c4b211865202ab7f8e11b4205b63cbabe7cae5e44fa6` | `msg/Phase5SessionRecord.msg` |
| `63df0fd45b66dec9827e2e6be39cde487b87a46d4a4204c25aacdd7be64900eb` | `runway_takeoff/LandingSession.h` |
| `ae588d86ca0484b5ddd3dd08439c4e82e12143c124e7d0ad9f080d9dcbdaf7a0` | `runway_takeoff/LandingSession.cpp` |
| `3a63c4a7893bb69bd37b2dbebdfbd4644974a4c922169e78c8ed8cedd6d960a0` | `FixedWingModeManager.cpp` |
| `a711580b3b80efba3ecf86b3af27ef57340663dd446b1f237f8da0cd3a201b46` | `FixedWingModeManager.hpp` |
| `207ede98da366ac76884a5b2a4b962f0d242151139d6bf97796d47e5aea275b4` | `logger/logged_topics.cpp` |
| `20d6656908ea34138cec4bf35ca10f300b61a207c868041d72a1a5120489a28a` | `msg/CMakeLists.txt` |
| `55ba98b5f950bdeafb42f458b2a36d8288cf7dd7fba5558433e1aabb43ade515` | `runway_takeoff/CMakeLists.txt` |
| `60c25077807dd02a65aace8dfcf972daa5be0b5899b0aa2b6a1e6ab38bf5e1e4` | `test/phase5_session_record_snapshot_harness.cpp` |
| `59dba366c82309dd072c603e7b0b4231ded486d59dfe544a69d07f27129ac066` | `test/phase5_session_record_snapshot_test.py` |
| `16b1b29aebc2990223b0f53c2a5e6fae966d3102988129baa92e43c9c56e49d5` | `test/phase5_session_record_mutation_probe.py` |

## Verification

`scripts/verify_phase5.py`, run from the repository root:

```
cwd:     /home/raychill/FixedWing_Vision_Landing
argv:    python3 scripts/verify_phase5.py
started: 2026-09-29T15:43:38Z
finished: 2026-09-29T15:44:01Z
EXIT=0
```

Retained evidence: `outputs/phase5_g002_evidence/invocation.txt`,
`outputs/phase5_g002_evidence/verify_phase5.{stdout,stderr}`,
`outputs/phase5_g002_evidence/harness.stdout.txt` (the host harness built and run directly, so the
observation count below is readable without re-deriving it from the suite),
`outputs/phase5_g002_evidence/mutation_probe.stdout.txt` (the probe run transcribed below), and the
full gate bundle
under `outputs/verify_phase5/` (`report.json` sha256
`d5b89f610e893f1c985fab6cf82303d95983e8c4bde842d16adc37bdef4c035a`, generated
`2026-09-29T15:43:38Z`).

`aggregate_acceptance.accepted` is **true** with **no** reasons, and the continuing-waiver
fingerprint `matches: true`:

| Entrypoint | Exit | Ran | Classification |
|------------|------|-----|----------------|
| `px4_phase3_ground_alignment_state` | 1 | 27 | `waived_baseline` (the approved three-case Phase 3 waiver) |
| `px4_phase3_ground_alignment_protocol` | 0 | 4 | passed |
| `ros_runway_state_estimator` | 0 | 18 | passed |
| `ros_fixedwing_visual_guidance` | 0 | 20 | passed |
| `ros_px4_interface` | 0 | 27 | passed |
| `ros_runway_vision` | 0 | 7 | passed |
| `ros_bringup` | 0 | 14 | passed |
| `repo_tests` | 0 | 155 | passed |
| `repo_scripts_tests` | 0 | 187 | passed |
| `phase5_00_phase5_session_record_snapshot_test` | 0 | 16 | passed, driver-corroborated |

The single Phase 5 module is discovered by the `phase5_named_test_module` rule. Its driver result
(`loaded=16, tests_run=16, failures=0, errors=0, skipped=0, success=true`) agrees with the printed
summary, and the module contains no simulator launch. Its host harness reports
`SUMMARY checks=65 failures=0` — 65 observations, up from 57 before the rework below.

Before this goal the gate's only rejection reason was
`phase5_tests_absent: no Phase 5-specific automated test module was discovered`. That reason is now
gone, and the three waived Phase 3 failures are unchanged and still visible (the waiver was
distinguished from new failures, not absorbed into them).

`make px4_sitl_mavlink-dev` builds clean (`bin/px4` linked, 0 errors) with PX4's `-Werror`
warning set, which is why the origin comparison uses bit patterns rather than `-Wfloat-equal`. The
build leaves the frozen Phase 3 SDF triad byte-identical (same combined hash before and after).

## Adversarial review and mutation probe

The suite was then attacked. Each of the findings below was raised by a reviewer and independently
re-tested by a separate skeptic instructed to refute it; 16 findings were raised and 8 survived.
**All 8 survivors were defects in the tests, none in the record.** They were fixed, and a mutation
probe now demonstrates that the suite catches each of them:

| Defect found in the suite | Fix |
|---------------------------|-----|
| The manager wiring was checked by identifier presence only. Substituting PX4 Home (`_local_pos.ref_lat`/`ref_lon`) for the WGS84 capture — the exact thing criterion 1 forbids — passed all tests, as did deleting the arming input, inverting the chain set, disabling the handoff gate and forcing `origin_usable` true. | Each captured field is pinned to its one legal right-hand side, and the arming input, chain expression, origin-usability expression and handoff gate are asserted in exact form. |
| The "Phase 3 sources untouched" guard ran `git diff` in the **superproject** with a path inside the submodule. `PX4-Autopilot` is a gitlink (mode `160000`), so the pathspec could never match and the guard passed unconditionally — editing `GroundAlignment.cpp` would not have been noticed. | The guard asks the submodule's own repository, proves the pathspec is tracked before trusting an empty result, and uses `status --porcelain` (unstaged, staged and untracked). |
| `pre_arm_capture_is_the_latest_disarmed_estimate_not_the_first` could not fail, and the fallback that freezes a sample observed *while disarmed* was never executed anywhere in the suite (0 firings across 53 checks). A first-wins mutant and a tracking-deletion mutant both passed. | A dedicated fallback fixture arms with an unusable cycle sample and asserts the newest disarmed estimate wins, with its estimator timestamp, plus the fail-closed side: an out-of-TTL disarmed estimate is not a candidate. |
| `a_local_origin_refresh_cannot_make_the_record_more_valid_than_it_was` compared the live record with itself (`record()` returns a reference), so it held for any behaviour. | Value copies are taken before the refresh and compared after, with the pre-refresh baseline itself asserted valid. |
| `handoff_capture_is_write_once` asserted only the retained coordinates, which a duplicate latch also leaves behind while invalidating the record. Deleting the write-once guard kept the suite green. | The duplicate claim must leave the session `HandoffLatched` and `valid` with `REASON_NONE`. |
| The `.msg` hand-duplicates the `State`/`Reason` numbering and nothing compared the two lists, so a renumbering of either side would silently relabel every published record. | The message constants are parsed and compared against the C++ enumerators. |

`test/phase5_session_record_mutation_probe.py` applies each mutation to a scratch repo-shaped tree
(the real repository is never written to) and requires the snapshot suite to fail. All 22 mutations
were caught, including the five that previously survived, two refresh-path mutations, and the ten
added by the G002 rework below (which mutate each tightened cycle rule back to the behaviour the
reviewer rejected):

```
baseline: clean, 22 mutations to apply
  home_as_the_pre_arm_latitude       caught
  home_as_the_pre_arm_longitude      caught
  arming_input_removed               caught
  chain_set_inverted                 caught
  handoff_gate_disabled              caught
  origin_usability_forced            caught
  phase3_alignment_source_edited     caught
  write_once_guard_deleted           caught
  capture_timing_arm_cycle_sample_becomes_the_capture caught
  capture_timing_arm_cycle_sample_fills_a_missing_capture caught
  capture_timing_disarmed_candidate_freshness_ignored caught
  capture_timing_armed_observations_enter_the_candidate_store caught
  handoff_timing_position_from_the_observing_cycle caught
  handoff_timing_cycle_binding_removed caught
  handoff_timing_manager_stamps_the_claim_with_the_observing_cycle caught
  handoff_timing_manager_evaluates_the_record_on_a_separate_clock caught
  handoff_timing_takeoff_dispatch_gets_a_separate_clock caught
  handoff_timing_no_nav_dispatch_gets_a_separate_clock caught
  disarmed_tracking_first_wins       caught
  disarmed_tracking_deleted          caught
  refresh_invalidates_the_record     caught
  refresh_clears_the_captures        caught

OK: all 22 mutations were caught by the snapshot suite
```

`phase3_alignment_source_edited` is the guard from the table above: the probe edits
`GroundAlignment.cpp` in the scratch tree, which the old superproject-scoped guard could not have
noticed at all.

Eight findings were refuted. Two are worth recording because they concern deliberate choices:

- **A stale `landing_abort_status` from an earlier flight.** `manual_abort` is read from
  `fw_mode_manager`'s process-lifetime `_landing_abort_status` without checking that the abort
  belongs to the currently open session, so in principle a pre-session abort could invalidate a new
  session at chain entry. Refuted as unreachable on the nominal paths: the arming edge itself calls
  `reset_landing_state()` from `vehicle_control_mode_poll()` before the record is evaluated, and
  every nominal abort path clears the flag. It remains a conservative attribution, and conservative
  is the approved direction here: an abort that PX4 still reports starves the consumer rather than
  handing it captures from a session that may not have completed the chain. Tightening the
  attribution would change abort/disarm semantics, which this goal explicitly does not own.
- **`_chain_entered` is assigned before it is tested**, so the guard reads as "abort status observed
  on or after the first in-chain cycle" rather than "raised after the chain was entered". Refuted as
  a non-defect for the same reason — the strict reading only ever invalidates.

## G002 rework — bounded review findings

The first G002 submission was rejected with `{"verdict":"reject"}`: the Phase 5 snapshot suite
passed and `verify_phase5.py` recorded exit 0 with the approved three-case Phase 3 waiver, but
"those tests do not establish the required capture timing". Two major findings, both about *which
cycle* a capture may come from, were addressed. Both were reproduced against the production source
before anything was changed, and both are now properties of the record type rather than of its
caller.

### G002-1 — the Arm cycle could supply the pre-Arm capture

*Original finding:* at the Arm edge `LandingSession.cpp:268-272` preferred the current estimator
sample over the saved disarmed sample, and `FixedWingModeManager.cpp:2307-2324` supplies that
sample after polling arming state — so it "may have been observed after Arm".

*Confirmed:* the Arm edge read `sampleUsable(now, sample, ...) || _has_latest` and could freeze this
cycle's sample. The arming input is polled from `_control_mode` earlier in the same cycle, while the
estimator publishes asynchronously, so the sample current when the edge is observed is not provably
older than the edge. A position sampled after Arm is precisely what acceptance criterion 1 forbids.

*Fix:* the Arm cycle is no longer a candidate at all. The capture can only be `_latest`, which is
written solely on the disarmed path and can therefore never hold a post-Arm sample; a session that
never observed a usable disarmed estimate is refused (`REASON_PRE_ARM_CAPTURE_MISSING`) rather than
captured from that cycle. **The two illegal sources are now unrepresentable rather than checked.**
The stale-candidate path (`REASON_STALE_POSITION`) is preserved: a disarmed estimate that aged out
before the vehicle armed is still refused rather than frozen.

*Tests:* `pre_arm_capture_is_the_latest_estimate_observed_while_disarmed` and
`pre_arm_capture_ignores_the_estimate_presented_on_the_arm_cycle` now use **four-field distinct**
pre-Arm (`kPreArm*`, estimator timestamp `kT0-300'000`) and post-Arm (`kArmCycle*`, presented on the
Arm cycle at `kT0`) positions, so the recorded point identifies which cycle it came from. Five
`*_is_refused_at_the_arm_transition` observations cover a session whose only disarmed observation was
untrustworthy, and `stale_disarmed_estimate_is_refused_at_the_arm_transition` covers the aged-out
candidate.

*Residual hole in those tests, found by attacking the fix.* The rule "the capture may only be a
disarmed-observed estimate" rests on a single store — `_latest`, written on the disarmed path only —
and the reworked fixtures all constrained where that store is **read**, not where it is **written**:
in every one of them a legitimately disarmed observation is available, so it wins and the capture
looks right no matter what the armed path does. Duplicating that one store onto the armed path made
the record freeze an estimate the estimator produced *after* Arm as the next session's pre-Arm
capture — the exact substitution the finding names — and the suite still passed 16/16, with none of
the 19 probe mutations catching it. Closed by
`pre_arm_capture_is_never_an_estimate_observed_while_armed`, which arms a new session while an armed
observation from the previous session is still inside the freshness bound, so a store that held it
would have to freeze it; the re-arm is required to refuse with `REASON_PRE_ARM_CAPTURE_MISSING` and
no capture. `a_disarmed_observation_still_captures_after_that_refusal` is the control in the same
fixture: a later genuinely disarmed observation is still captured, so the refusal was about the
source and not a broken re-arm path. The matching probe mutation is
`capture_timing_armed_observations_enter_the_candidate_store`.

### G002-2 — the handoff position could come from a later cycle

*Original finding:* `FixedWingModeManager.cpp:2324` updated the session before `GroundAlignment`
accepted the handoff later in the control cycle, so on the next cycle lines 3017-3028 "pair the
accepted handoff timestamp and yaw with a newer position sample".

*Confirmed:* `GroundAlignment::latchCompletedHandoff(now, ...)` stamps the accepted handoff with the
cycle time the controller was handed, and the owner only observes `completed_handoff.valid` on a
subsequent cycle. The position of that observing cycle has moved on from the one the accepted yaw
describes, so pairing them records a position the vehicle was not at when it was accepted.

*Fix:* `Handoff` no longer carries a position at all — it names the accepted cycle
(`accepted_cycle`) and the accepted yaw, and the record supplies the position from its own cycle
history. `update()` keeps this cycle and the previous one, and `latchHandoff` requires
`handoff.accepted_cycle == _previous_cycle_timestamp`, refusing anything else as
`REASON_SESSION_MISMATCH`. The manager call site now passes `now` — the same stamp it hands to
`_ground_alignment.update()` and therefore the same one written into an accepted handoff — and the
call was verified to remain **before** the mode dispatch, because leaving the takeoff mode calls
`reset_takeoff_state()`, which clears the handoff the record still has to read.

Two hazards were found and closed while designing this, and both are now covered by tests rather
than by comments: the write-once guard must be evaluated **before** the cycle binding (an accepted
handoff stays present on `ground_alignment_status` and is re-presented on every later cycle, none of
which is the acceptance cycle — those repeats must be ignored, not read as a mismatch), and the
external nav-state path must keep its own clock (`hrt_absolute_time()`), because stamping it with
`_local_pos.timestamp` would make a stale previous sample look permanently fresh and defeat the TTL
check.

*Tests:* `handoff_records_the_position_of_the_acceptance_cycle_not_the_observing_cycle` asserts the
capture is the acceptance-cycle estimate and **not** the moved estimate of the observing cycle, and
that `handoff_timestamp == accepted_cycle < now`;
`handoff_from_a_cycle_the_record_did_not_observe_is_rejected`,
`handoff_with_a_stale_acceptance_cycle_estimate_is_rejected` and
`handoff_accepted_without_a_valid_position_is_rejected` cover the refusals;
`handoff_capture_is_write_once` reproduces the repeat-presentation sequence with the vehicle moving
throughout. On the wiring side,
`test_manager_publishes_the_record_from_internal_and_external_mode_paths` now requires the two call
sites to be exactly `update_landing_session(now);` (internal) and
`update_landing_session(hrt_absolute_time());` (external), and
`test_record_inputs_are_wired_from_the_arming_navigation_and_handoff_state` pins
`handoff.accepted_cycle = completed_handoff.timestamp;` and requires every
`_ground_alignment.update(...)` to use that same `now`.

*Residual hole in those tests, found by attacking the fix.* Pinning the name `now` inside
`control_auto_takeoff` does not pin the value: those assertions still hold if the **dispatch** is
handed a fresh `hrt_absolute_time()` read instead of the cycle stamp, because the parameter is
still called `now` all the way down. `GroundAlignment` would then latch the accepted handoff a few
hundred microseconds after the record's cycle, the record would resolve that stamp to no cycle it
observed, and every handoff would be refused as `REASON_SESSION_MISMATCH` — the record would never
reach `HandoffLatched` in flight. The suite passed with that mutation applied, and the executed
consequence was reproduced on the host: with a stamp 300 µs past the record's cycle the record ends
`state=Invalid, reason=SESSION_MISMATCH`; with the stamp equal to the cycle stamp it reaches
`HandoffLatched, valid=1`.

The same hole had a second mouth. There are **two** dispatch sites that advance `GroundAlignment`
and can therefore produce an acceptance: `control_auto_takeoff(now, …)` for
`FW_POSCTRL_MODE_AUTO_TAKEOFF`, and `control_auto_takeoff_no_nav(_local_pos.timestamp, …)` for
`FW_POSCTRL_MODE_AUTO_TAKEOFF_NO_NAV`, which is selected during `NAV_TAKEOFF` whenever the estimator
has no valid local x/y and runs the same Phase 3 block. The record's `now` is itself
`_local_pos.timestamp` on that path, so both dispatches carry the same value — but nothing said so,
and the first version of the guard above could not match `control_auto_takeoff_no_nav(` at all.

`test_record_inputs_are_wired_from_the_arming_navigation_and_handoff_state` now requires the cycle
stamp to be derived as `const hrt_abstime now = _local_pos.timestamp;`, the takeoff dispatch's clock
argument to be exactly `now`, and the no-nav dispatch's to be exactly `_local_pos.timestamp` (the
definition lines are excluded by matching only a non-identifier character before each call).
`handoff_timing_takeoff_dispatch_gets_a_separate_clock` and
`handoff_timing_no_nav_dispatch_gets_a_separate_clock` are the matching probe mutations. Both
failures are fail-closed — they refuse captures rather than publishing wrong ones — but this is the
same one-clock invariant the finding is about, and it was untested.

### Delta from the rejected execution

| Area | Rejected execution | Now |
|------|--------------------|-----|
| Pre-Arm capture source | current cycle's sample preferred, saved disarmed sample as fallback | newest estimate observed **while disarmed**; the Arm cycle is not a candidate |
| No disarmed estimate | captured from the Arm cycle | refused, `REASON_PRE_ARM_CAPTURE_MISSING` |
| `Handoff` claim | carried a `Sample` plus the observing cycle's timestamp | carries the **accepted cycle** only; no position |
| Handoff position | the observing cycle's estimate | the estimate of the cycle that **accepted** the handoff, resolved from the record's own history |
| Manager call site | `update_landing_session(hrt_absolute_time())` | `update_landing_session(now)` on the internal path, unchanged on the external path |
| Unresolvable acceptance | paired with whatever estimate was at hand | refused, `REASON_SESSION_MISMATCH` |
| Harness observations | 57 | 65 |
| Mutation-probe mutations | 12 | 22 |
| Snapshot tests | 16 | 16 (names and assertions reworked) |

No Phase 3 visual-alignment source, algorithm, calibration, threshold, controller behaviour, takeoff
behaviour or front-wheel/rudder synchronisation was touched by the rework: the manager diff against
`HEAD` remains purely additive in the Phase 5 block, and the suite's
`test_record_does_not_edit_existing_phase3_alignment_sources` guard still passes. The frozen SDF
triad and the waived Phase 3 state test are byte-identical before and after the rebuild.

## Explicitly out of scope

No landing geometry, rollout control, disarm behaviour, or other later Phase 5 goal was
implemented. No Phase 3 visual-alignment source block, algorithm, calibration, threshold,
controller behaviour, takeoff behaviour, or front-wheel/rudder synchronisation was changed — the
suite asserts that `GroundAlignment.{h,cpp}` are unmodified and contain no reference to the record.
No SITL acceptance or real-aircraft action was started.

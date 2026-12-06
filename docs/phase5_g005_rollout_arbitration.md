# Phase 5 G005 — the post-touchdown rollout, and the two blockers that stop it

Child task 5 of the approved Phase 5 plan: *add a Phase 5 PX4 lifecycle and steering arbiter that
consumes fresh Phase 3-style heading evidence through the existing conversion and wheel-heading
controller, keep native steering before `landed` and after the LAND item completes, publish final
wheel control from one PX4 owner only, and leave native Landing throttle and longitudinal control
untouched.*

This document covers the arbiter and its integration — and then stops. The implementation is
complete, builds, and is verified by the approved gate, but two items could not be resolved inside
the authority this goal was given. Both are recorded here with the evidence and the decision each
one needs; neither was worked around. Section "Blocker 1" is why a Phase 3 source file was edited
during this goal and then reverted, and section "Blocker 2" is why the arbiter's visual path is
present but inert.

## The window this exists for

`control_auto_landing_straight()` and `control_auto_landing_circular()` publish
`wheel_steering_enabled = true` with `wheel_steering_heading_rad = NAN` for the whole rollout. NAN is
defined to **preserve** `FixedwingAttitudeControl`'s cached setpoint rather than clear it, and the
only mechanism in the tree that clears it is `wheel_steering_neutral = true`, which also resets the
controller integrator. So between touchdown and Mission completion the nose wheel is driven by
whatever heading was cached before or during the approach, with no freshness check, no session
check, and nothing in the log that would let an operator see it happening.

`Phase5Rollout` is the arbiter for that window. It is deliberately **not** a second steering law: it
computes no heading and names no setpoint. It decides which of three existing things reaches the
unchanged wheel controller and expresses that decision in the fields that controller already reads.

## The contract

`PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/Phase5Rollout.{h,cpp}` — a pure policy
type with no PX4 headers, no uORB and no state of its own, so the whole decision procedure executes
on the host rather than only being read out of the mode manager that drives it.

| Owner | When | Wheel fields |
|-------|------|--------------|
| `OWNER_NATIVE` | not landed, no usable evidence, `P5R_EN` off, session not live | `enabled`, `neutral=false`, `heading=NAN` — captures the current yaw |
| `OWNER_VISION` | landed, live session, fresh valid evidence, no manual override | `enabled`, `neutral=false`, `heading=<evidence>` |
| `OWNER_NEUTRAL_RESET` | the release, held until the wheel controller is seen to read it | `enabled`, `neutral=true`, `heading=NAN`; `reset_issued=true` on the release itself, `reset_pending=true` on every cycle of the hold |

Four properties are load-bearing, and each is a place where a plausible simplification is unsafe:

* **The authority boundary is PX4's own landed estimate, not wheel contact.** `landed` comes from
  `vehicle_land_detected`, because that is what the rest of the flight stack acts on. Treating it as
  a contact measurement would mean inventing a sensor this policy does not have.

* **Releasing the wheel is a state the arbiter holds, not a pulse it emits.** Because NAN preserves
  the cache, every release from visual authority costs a cycle with `wheel_steering_neutral` set —
  and, because `fixed_wing_runway_control` is a latest-value topic read by a controller on its own
  schedule, that cycle is not necessarily a cycle that controller reads. A release published once
  can be missed outright, and the cycle after it is the native NAN publish, which preserves the very
  cache the release existed to clear. So the neutral is republished on every cycle until the wheel
  controller is *seen* to have read it, on evidence rather than on a timer: two `landing_gear_wheel`
  heartbeats, each strictly newer than the reset's own publish and than the last counted. Two and
  not one because the topic is latest-value — a heartbeat published after the reset is not the same
  as a read after it, and two consecutive samples of the same serialized thread prove the second
  read began after the first was published and the first after the reset's stamp. The verdict names
  the release (`neutral_reset_issued`, counted once, so `reset_cycles` counts releases) and the hold
  (`reset_pending`, true on every cycle of it including the release), so a caller can tell how many
  releases a rollout cost from how long the wheel was neutral.

* **Native fallback is not a failure.** A rollout that never had usable evidence is the ordinary
  case and is reported with no alarm. Alarming on it would make the alarm meaningless for the case
  that does matter, which is losing evidence that was working.

* **An unverified stop is not a stop.** The disarm approval is a dwell on *valid* PX4 ground speed,
  and every way of losing that validity — a stale sample, a rise back above the threshold, leaving
  the ground, a session change — restarts the dwell rather than pausing it.

`Reason` has twelve named values, each with a distinct token and its own operator sentence, so a
release is never reported as if it were native steering.

### Latch discipline across sessions and bounces

A latch belongs to the session that produced it, and so does the heading it may have left cached.
A session change converts the latch into an *owed* reset (`State::neutral_owed`) spent on the next
cycle the arbiter may publish a release on, rather than being dropped. `landed` bounces through
touchdown, and dropping the latch on a not-landed cycle is not the same as clearing the cache it
wrote, so that branch carries the obligation instead of discarding it. Both cases are covered by
whole-rollout checks, including a plain bounce with no session change.

A reset that is still being *held* converts the same way, and for a sharper reason: a hold is ended
by the wheel controller's heartbeat, and the heartbeat belongs to the controller rather than to the
session. Dropping the hold at a session boundary would carry the old session's cached heading into
the new one un-cleared, which is the failure the hold exists to prevent — so it becomes an
obligation the new session owes and spends on its own first publishable cycle. The heartbeat is not
reset with the session for the same reason: the controller is the same controller.

### The disarm deferral

Commander holds its own landing auto-disarm while a live Phase 5 session asks it to. The *reading* of
that request is part of the same contract, not the reader's private business:

```cpp
static constexpr bool deferLandingDisarm(const StatusView &status, uint64_t now_us,
                                         uint64_t max_age_us = kStatusMaxAgeUs);
```

It fails closed on every way of not knowing — no topic, a publisher that stopped, a protocol from a
different build, a timestamp from a different clock — and it is bounded by the topic's freshness
(500 ms) rather than by anything the publisher says about itself, so the suppression cannot outlive
the flight it belongs to. It lives in `Phase5Rollout.h` rather than in Commander so it is host-
executable like the rest of the policy; Commander takes the header and thereby no link dependency on
`runway_takeoff`, which is permissible precisely because the header is PX4-header-free (asserted).

The two stop-criterion parameters (`P5R_STOP_SPD`, `P5R_STOP_DWELL`) are **monotone**: the arbiter
clamps them so they may only make the criterion stricter. A raised threshold would report motion as
a stop; a shortened window would approve a stop on less observation than the plan requires. Unset,
non-finite and non-positive values also resolve to the plan's own, and the reason is sharper than
tidiness for the speed: `ground_speed < NaN` is false, so an unset threshold would stop the dwell
from ever *starting*, which hides the criterion rather than withholding the approval.

### Integration

* `FixedWingModeManager` adapts uORB to `Inputs`, owns a `State`, and publishes the `Verdict`;
  nothing else decides any of it. The arbitration runs once per cycle at **both** run paths (the
  external-navigation path and the main one) and is applied at **both** landing publish sites
  (straight and circular).
* `msg/Phase5RolloutStatus.msg` is the observable surface, registered in `msg/CMakeLists.txt` and in
  `logged_topics.cpp` at 20 Hz — an arbitration nobody can observe is an arbitration nobody can
  review.
* `P5R_EN` defaults to 0. With it clear the landing controller publishes exactly what it published
  before Phase 5 existed.

## Verification

`scripts/verify_phase5.py` is the gate; it was run from the repository root with default arguments
and its evidence bundle is at `outputs/verify_phase5/` (`report.json` plus the raw stdout/stderr of
every entrypoint with a separate SHA-256 for each stream).

```
cwd:      /home/raychill/FixedWing_Vision_Landing
argv:     ["/usr/bin/python3", "scripts/verify_phase5.py",
           "--evidence-dir", "outputs/verify_phase5"]
exit:     0
verdict:  {"accepted": true, "reasons": []}
```

| Entrypoint | cwd | exit | ran | F | E | classification |
|---|---|---|---|---|---|---|
| `px4_phase3_ground_alignment_state` | `PX4-Autopilot` | 1 | 27 | 3 | 0 | `waived_baseline` |
| `px4_phase3_ground_alignment_protocol` | `PX4-Autopilot` | 0 | 4 | 0 | 0 | `passed` |
| `ros_runway_state_estimator` | repo root | 0 | 18 | 0 | 0 | `passed` |
| `ros_fixedwing_visual_guidance` | repo root | 0 | 20 | 0 | 0 | `passed` |
| `ros_px4_interface` | repo root | 0 | 27 | 0 | 0 | `passed` |
| `ros_runway_vision` | repo root | 0 | 7 | 0 | 0 | `passed` |
| `ros_bringup` | repo root | 0 | 14 | 0 | 0 | `passed` |
| `repo_tests` | repo root | 0 | 155 | 0 | 0 | `passed` |
| `repo_scripts_tests` | repo root | 0 | 187 | 0 | 0 | `passed` |

The Phase 3 entrypoint is the reviewed baseline exactly: three failures, all three in the waived
signature set (`front_contact_plane`, `front_steer_mapping`, `phase4_passive_trace`), nonzero raw
exit preserved, and the continuing-waiver fingerprint reported as matching
(`phase3_state_test_sha256 = 9dc5f72e…`, `phase3_sdf_sha256 = 833e52ef…`,
`gazebo_submodule_revision = 8b972f43…`).

Phase 5 coverage discovered **10** modules, **225** tests, all passing:

| Module | tests |
|---|---|
| `phase5_landing_fault_snapshot_test` | 16 |
| `phase5_landing_geometry_native_conformance_test` | 20 |
| `phase5_landing_geometry_snapshot_test` | 12 |
| `phase5_mission_overlay_snapshot_test` | 10 |
| `phase5_navigator_landing_binding_test` | 55 |
| `phase5_rollout_snapshot_test` | 18 |
| `phase5_session_record_snapshot_test` | 16 |
| `test_phase5_heading_gate` | 38 |
| `test_phase5_landing_heading_wiring` | 29 |
| `test_phase5_phase3_isolation` | 13 |

`phase5_rollout_snapshot_test.py` compiles the production arbiter against
`phase5_rollout_snapshot_harness.cpp` in a tempdir on every run and executes whole rollouts through
it: **93 checks, 0 failures**, with the release cost *measured* rather than assumed
(`reset_cycles_on_expiry = 1`, `approval_elapsed_us = 3000000`,
`default_dwell_bound_us = 3000000`, `stop_speed_bound_m_s = 0.300000012`, the float32 spelling of
`kStopSpeedM_s`). The 93 emitted check names and
the 93 declared claim entries are asserted identical in both directions, so a check cannot be
quietly dropped and a claim cannot be quietly left uncovered.

The suite was shown to be load-bearing by six mutations of the production arbiter, each caught, with
the restore proven byte-identical (`sha256 53ae70fe36c260ba7208b6129260d4e3ec964db5658babb308a3f6928e0377b3`,
`diff -q` clean). Two of the six were findings rather than confirmations: one exposed a genuine
production defect — `REASON_AWAITING_EVIDENCE` was declared, documented, tokenised and unreachable,
because `releaseReason` returned an expiry whenever no evidence arrived — and one exposed a genuine
hole in the harness, whose session-change scenario was spending the reset from the session boundary
and therefore never exercising the bounce carry.

Firmware: `make px4_sitl_mavlink-dev` links `bin/px4`. The Phase 3 SDF triad is unchanged by the
build, before and after: `8e894adefd10e5bf38ba64cf03c4e66e3aafbb4590ced42227c345aa219f158f`.

## Blocker 1 — reusing Phase 3's validity predicate requires editing Phase 3

**The requirement.** Acceptance criterion 2 asks that fresh valid post-landed evidence reach "the
existing Phase 3 conversion and wheel-heading controller". The rules that decide whether a
`ground_alignment_request` is valid are stated exactly once in the tree, inside
`GroundAlignment::acceptRequest()`. A Phase 5 evidence path has two ways to obtain them: reuse them,
or restate them.

**Why each way is blocked.**

*Restating them* would be a second copy of a Phase 3 validity rule, which this goal may not add
("do not edit, duplicate, retune, or branch existing Phase3 … validity rules"), and a second place
for the rule to drift out of agreement with the one `GroundAlignment` applies.

*Reusing them* requires the predicate to be reachable without an instance, so it was extracted:
`GroundAlignment::requestIsAcceptable(request, boot_nonce, now, vehicle_heading_rad_ned)` as a
static, with `acceptRequest()` calling it. The conjunct list, its order and its bindings are
identical — `_boot_nonce` is passed as `boot_nonce` — so this changed no behaviour. It did change
the *source text* two reviewed Phase 3 guard tests assert on:

| Test | Assertion | Result |
|---|---|---|
| `test_request_validation_is_px4_relative_and_replay_protected` | `'request.px4_boot_nonce == _boot_nonce'` in source | FAIL |
| `test_px4_rejects_unknown_lateral_risk_enums` | locates the `if (!request_valid)` block | ERROR |

The Phase 3 baseline moved from the reviewed **27 / 3 / 0** to **27 / 4 / 1**, which the gate reports
as `baseline_counts_drift` and `baseline_failure_set_drift` against `REVIEWED_BASELINE_COUNTS` and
`WAIVED_SIGNATURES`, and rejects. The three-failure waiver is a reviewed exception with a reviewed
signature set; widening it to cover two more failures — and rewriting `REVIEWED_BASELINE_COUNTS` and
the fingerprint to match — would be exactly the "broader waiver" the plan forbids ("a drifted
fingerprint or new test failure requires review rather than broader waiver").

**What was done.** The extraction was reverted, restoring `GroundAlignment.{h,cpp}` to their
pre-edit bytes, and the restore is proven by the submodule's own version control rather than by a
reconstruction argument:

```
$ git -C PX4-Autopilot status --short -- src/modules/fw_mode_manager/runway_takeoff/GroundAlignment.{cpp,h}
$ git -C PX4-Autopilot diff --stat  -- src/modules/fw_mode_manager/runway_takeoff/GroundAlignment.{cpp,h}
   (both empty)
```

Both files are byte-identical to the PX4 submodule HEAD. That is a stronger statement than
"restored": it also establishes that G001–G004 never modified either file, so the modification
`git status` reported during this goal was the extraction and nothing else. Corroborating: the
introduced symbol `requestIsAcceptable` appears zero times in either file, the Phase 3 baseline is
back to **27 / 3 / 0** with exactly the three reviewed failing ids, and the gate is accepted with the
fingerprint matching. Recorded hashes, for a reviewer comparing against a copy of their own:

```
GroundAlignment.h    sha256 3192f64f3a28938cc3b3fea4fdee569ace4a309adba6ce798a02bfac83924b06
GroundAlignment.cpp  sha256 de0dbe0bd6aaa633b14a8878000d31ee27324d2fba62e2ee8923c8df62b85718
```

The mode manager's evidence path therefore has no validity predicate to call, and it **fails
closed** rather than guessing: `kPhase5EvidenceValidityPredicateAvailable` is `false`, so a request
is received, parsed, session-matched, latched, counted and answered through the status topic, but
never becomes usable, and the arbiter stays on native rollout steering instead of steering on
evidence whose validity it cannot establish. The constant exists so that the blocked state is
greppable rather than looking like a decision about any particular request, and it is not the fix —
the resolved predicate is.

**The decision this needs.** How may Phase 5 obtain the Phase 3 validity predicate? The three
candidates, none of which this goal may take unilaterally:

1. **Approve the extraction.** Add the two new failures to the reviewed waiver with their own
   signatures, updating `REVIEWED_BASELINE_COUNTS` to 27 / 4 / 1 and the fingerprint. Cheapest, and
   the behaviour of Phase 3 is unchanged — but it is a renewed waiver and must be reviewed as one.
2. **Relax the guard tests to be structural rather than textual** — assert that the conjunct list
   exists and is called, rather than that it is spelled inline. This edits the Phase 3 test file,
   which is itself part of the reviewed fingerprint, so it is the same review by another route.
3. **Give Phase 5 its own transport** (a Phase 5 MAVLink message and uORB topic carrying the
   validity verdict PX4 itself computed, rather than the raw request). This is the only option that
   neither edits Phase 3 nor duplicates its rules, and it is a scope expansion: an addition to the
   approved artifact bundle, which "may not expand its approved scope".

Option 3 is the one that composes with Blocker 2, since both are consequences of Phase 5 trying to
read Phase 3's input rather than a Phase 5-owned signal.

## Blocker 2 — `px4_handoff_eligible` is stale-true, and a queued request can reach Phase 3's throttle

This is the seam the ROS gate was built on, and it is unsound in the direction that matters.

`px4_handoff_eligible` in `ground_alignment_status` is `GroundAlignment::handoffReady()`, which is
`_state == State::ThrottleRamp`. Three facts compose:

1. `ThrottleRamp` is only entered in AUTO_TAKEOFF, and `_ground_alignment.update()` is called
   **only** from `control_auto_takeoff()` (line 1132) and `control_auto_takeoff_no_nav()` (line
   1464). Leaving takeoff mode calls `reset_takeoff_state()` every cycle
   (`FixedWingModeManager.cpp:2434-2437`), which calls `_ground_alignment.reset()` → `State::Disabled`
   → `_sender_session_id = 0`, `_sequence = 0`. No further status is published.
2. The last published value therefore stands at `handoff_eligible = true` — a **frozen stale-true**
   that no longer describes the internal state, which is `Disabled`.
3. `GroundAlignment::reset()` does **not** clear `_boot_nonce`, and the nonce is what
   `requestIsAcceptable` checks against the request.

**Consequences.** A gate keyed on `px4_handoff_eligible` cannot distinguish "Phase 3 handed off and
is dormant" from "Phase 3 is live and steering": it either opens on the stale value or never opens
at all. And if it opens, requests reach `ground_alignment_request`. While `GroundAlignment` is not
updating it will not consume them, so Phase 5 would appear to work — **but only because the consumer
is frozen**. If the mode re-enters AUTO_TAKEOFF in the same boot, `GroundAlignment` wakes in `Wait`
with `_sender_session_id = 0` and the per-boot nonce still matching, consumes a queued Phase 5
request, accepts it → `State::Active` → `throttle_direct = G3_ALIGN_THR` (up to 0.3). That is Phase
3's fixed pre-takeoff propeller throttle, and the plan forbids Phase 5 from reaching it.

**Why this was not fixed here.** Each candidate is outside this goal's authority: a guard inside
`GroundAlignment` edits one-way handoff behaviour, which is explicitly forbidden; a Phase 5-owned
transport is the scope expansion of Blocker 1 option 3; and every gate keyed on some other existing
signal leaves the queued-request hazard in place. This is the plan's own escape hatch — "if the
post-landed camera view cannot support the unchanged algorithm, record the concrete incompatibility
and stop for an explicit design decision" — applied to the equivalent seam on the PX4 side.

**Consequence for the ROS deliverable.** `ros_ws/src/phase5_landing_heading/` exists and its 80
tests pass, but its transmit gate reads `px4_handoff_eligible` and is therefore unsound for the
reason above. It is prepared-before-landing as the plan requires; its gate must not be relied on
until this decision is made. No live ROS/PX4/Gazebo behaviour was verified for it, and its launch
sets `request_tx_enabled: true`, which should be treated as unreviewed until then.

## Open, and not claimed here

1. **The visual steering path is present but inert** in the firmware, by Blocker 1. Acceptance
   criteria 2 and 4 are implemented and covered by the host suites, but are not *reached* on a
   vehicle until the validity predicate is resolved. Criterion 1's "prepare before landing while
   steering stays gated" holds in the sense that nothing steers; the visual half of it is unproven
   on target.
2. **No SITL or real-aircraft verification was performed.** The plan places SITL operations and
   real-aircraft actions in separately authorized stages, so none was attempted. The camera-view
   question the plan raises ("verify the post-landed camera view supports the unchanged algorithm")
   is therefore still open, and must be answered in a SITL stage.
3. **The disarm deferral has not been exercised against a real Commander cycle.** It is verified by
   execution of the predicate it calls, plus a source guard that Commander consults the three
   published fields and re-derives nothing; the wiring itself (a subscription, a status publisher
   and their timing) is asserted structurally, not run.
4. **`P5R_STOP_SPD` / `P5R_STOP_DWELL` metadata ranges are wider than their effective ranges.** The
   writable bounds are left as declared so that setting a value cannot start being *rejected* where
   it previously succeeded; the effective clamp is documented in the parameter prose and enforced
   in the arbiter. An operator reading only the metadata would over-estimate what the parameters can
   change.
5. **The arming/deferral interaction with `COM_DISARM_LAND` is reasoned, not measured.** The
   approval is withheld for at least `P5R_STOP_DWELL` and Commander's own dwell then runs on top, so
   the vehicle is never disarmed *earlier* than either bound; that composition is read from the two
   implementations rather than observed end to end.

## The bounded cleanup, and what it does not cover (2026-10-07)

Rework round 7 of this goal added the operator-authorised *bounded neutral-only cleanup*: a cached
visual heading that the rollout cannot clear by steering is cleared by publishing the one field the
frozen controller reads as a clear (`wheel_steering_neutral`), and the release is held until the
controller's own heartbeats show it read one. Three things about it belong in this record, which is
about what the arbitration does and does not claim.

**The obligation is not a session's.** The cached heading is written into `FixedwingAttitudeControl`,
and that controller does not have sessions: a mode exit, a disarm, a re-arm and a mode re-entry all
leave it holding the same heading, and none of them is evidence that it was cleared. The obligation
is therefore carried across all of them and spent on the first cycle that has a publish window. The
one thing that *is* re-initialised by a full PX4 restart is the controller itself, which is why a
restart is the only boundary that retires the obligation without a read — and why a mode-manager-only
restart with a live consumer leaves it unconfirmed and refuses vision re-entry.

**Waiting is bounded, and running out is a fault, not a wait.** At 100 actual final neutral frames or
two seconds from the first of them, whichever comes first, cleanup publishing stops, the fault
latches, and the condition goes to the operator channel
(`fixedwing_position_control_p5r_cache_unconfirmed`). A cycle with no publish window publishes
nothing and costs neither. After the fault the arbiter publishes the stock native frame and refuses
new visual authority; it does not report the cache cleared, the native NAN safe, or the acceptance
criteria met. Recovery is operator-led.

**What this does not cover, and the authority it would need.** In an automatic landing mode with
`session_active` false, the landing controllers publish their own frame with
`wheel_steering_heading_rad = NAN` and `wheel_steering_enabled = true`, and NAN preserves the cached
setpoint. A visual heading cached before that phase can therefore still actuate through it, and the
arbiter cannot stop it: clearing it there needs either the native landing publish to change, or a
second wheel-control frame over the landing controller's — the second of which this design exists to
forbid, and the first of which is outside the frozen-controller boundary. Within the granted
authority the outcome is *detected* (the obligation is carried, the bound turns an incompletable
cleanup into a latched alarm) rather than *automatically eliminated*. This is recorded as an
unresolved G005 acceptance blocker in `docs/phase5_g005_corrected_execution_record.md` §R14, with the
new authority it needs; no native publish path and no frozen file was modified to approximate it.

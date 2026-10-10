# Phase 5 G007 — the post-LAND rollout publisher

Implements the publish path that `docs/phase5_g006_stop_evidence_alarm.md` §4 listed as the
outstanding item it could not take without a decision, and does so on the reading its own §3
already established: the fix belongs in **Phase 5 wiring, not Phase 3**. Nothing in this stage
edits a Phase 3 file.

Two of the three gaps recorded in §4 remain open and are **not** fixed here — the evidence
validity predicate and the ROS transport. §5 states the decision they still need. This stage
deliberately implements only the part that is self-contained, required by the plan, and safe on
its own.

## 1. The gap this closes

The arbiter (`runway_takeoff/Phase5Rollout.{h,cpp}`) decides who owns the nose wheel after
touchdown, and `apply_phase5_rollout_wheel_control()` is how that decision reaches the topic. It
had exactly two call sites, both inside a stock landing controller —
`control_auto_landing_straight()` and `control_auto_landing_circular()`.

Navigator completes the LAND item on its own 20 Hz poll (`navigator/land.cpp`), and the
completion substitutes an IDLE setpoint. That setpoint lands in `set_control_mode_current()`
(`FixedWingModeManager.cpp:470-475`), which selects `FW_POSCTRL_MODE_AUTO`, whose dispatch is
`control_auto()` — a function that reaches no publisher of this topic. From that cycle on **no
controller publishes `fixed_wing_runway_control` at all**, so the arbiter's verdict reached no
actuator for the entire period the plan requires it to steer, and its release
(`wheel_steering_neutral`, the only thing in the tree that clears the attitude controller's cached
wheel heading) could never be delivered. That release is a hold rather than a single cycle —
`Phase5Rollout` republishes it until the wheel controller's own `landing_gear_wheel` heartbeats show
it was read — so the publisher added here is what keeps that hold alive too, not only the verdict
before it; see `phase5_g005_rollout_arbitration.md`.

The plan requires that window to be served. `PRD:34` — *"Keep the native rollout steering branch
available even if Navigator advances/completes LAND after `landed=true`"*; `PRD:44` — retain
native steering across Mission completion; `test-spec:13` — *"fallback+alarm persists after
Mission completion"*, which is unreachable without a publisher after that completion.

## 2. What was changed

| File | Change |
|---|---|
| `Phase5Rollout.h` | `WheelPublisher` gains `PUBLISHER_ELSEWHERE`; `PUBLISHER_NONE` is documented as the rollout window rather than as "no publisher"; `wheelPublishAllowed()` declared |
| `Phase5Rollout.cpp` | `wheelPublishAllowed()`: `verdict.authoritative && publisher == PUBLISHER_NONE` |
| `FixedWingModeManager.hpp` | the two new members, with the PRD steps they answer cited |
| `FixedWingModeManager.cpp` | `phase5_rollout_wheel_publisher()` (mode → publisher), `publish_phase5_rollout_wheel_control()`, and one call site after the dispatch switch |
| `test/phase5_rollout_snapshot_harness.cpp` | five new checks under a new declared claim, `the_arbiter_never_becomes_a_second_writer_of_the_wheel_topic` |
| `test/phase5_rollout_snapshot_test.py` | the claim; the apply-site pin 2 → 3; a new pin on the rollout window's controller |

The published frame differs from a stock landing publish in the wheel fields only:
`runway_takeoff_state = STATE_FLYING` (the same value the landing controllers publish, for the
same reason), `wheel_steering_nudging_rate` carrying `_sticks.getYaw()` under the same
`FW_LND_NUDGE` test, and the three wheel fields from the verdict. No heading is computed and no
longitudinal or throttle field is touched.

## 3. The design decision: the gate fails closed

This is the part worth reviewing, because my first version was wrong.

`phase5_rollout_wheel_publisher()` maps the dispatched mode to *who is about to publish this
topic*: the two takeoff controllers → `PUBLISHER_TAKEOFF`, the two landing controllers →
`PUBLISHER_LANDING`, and the rollout window → `PUBLISHER_NONE`. My first version wrote
`default: return PUBLISHER_NONE`, which **permits** publication. That is fail-open: `PUBLISHER_NONE`
then means both "the mode whose controller publishes nothing, which is the arbiter's window" and
"any mode I did not think of", and `FW_POSCTRL_MODE_OTHER` — a fallback mode with no publisher
that is not the rollout window — becomes publishable. So does any mode added later.

`PUBLISHER_ELSEWHERE` separates the two, and the `default` now returns it. The window is named
explicitly (`case FW_POSCTRL_MODE_AUTO:`) and every other mode is refused **even when no
controller published**. Two independent reviewers found this same defect in the first version, one
of them while the edit was in flight; the harness check
`a_mode_outside_the_rollout_window_is_never_published` exists so it cannot come back.

The gate learns "a controller already published" from `_control_mode_current` rather than by
observing a publish. That inference is sound because `_control_mode_current` is assigned only
inside `set_control_mode_current()`, which runs before the dispatch switch, so the switch and the
gate read the same value in the same cycle. It is nevertheless an inference, so the mode it
resolves to `PUBLISHER_NONE` is pinned by
`test_the_rollout_window_is_a_mode_whose_controller_publishes_nothing`: that test asserts the
window is the AUTO mode and that neither `control_auto()` nor the `control_idle()` its IDLE case
reaches publishes the wheel topic or reaches a publishing controller. Without that pin a later
change to `control_auto()` would silently make the arbiter a second writer in exactly the window
it exists for.

Two properties are deliberate and are documented at the call site rather than left implicit:

* **The publisher runs only on the main run path.** The external-navigation path
  (`FixedWingModeManager.cpp:2223-2239`) evaluates the arbiter and publishes the status, but
  dispatches no controller either, so nothing publishes the wheel topic there and the arbiter
  publishing would be the mode manager driving a wheel an external controller owns. "Once per
  cycle" therefore holds of the internal dispatch path, which is the only path with a controller
  to defer to.
* **`STATE_FLYING` is not cosmetic.** `FixedwingLandDetector` *forces* `landed = true` while
  `runway_takeoff_state < STATE_CLIMBOUT` and the topic is fresh. Publishing `STATE_FLYING` (=3)
  fails that test; publishing a takeoff-phase value would make the arbiter's own publish sustain a
  forced-landed latch and invert the mechanism.

## 4. Verification

Run from `/home/raychill/FixedWing_Vision_Landing`. No simulator was started.

```
compile check (surgical; does not re-run the SDF jinja target)
  argv: ["ninja", "-C", "build/px4_sitl_default",
         ".../modules__fw_mode_manager.dir/FixedWingModeManager.cpp.o",
         ".../runway_takeoff.dir/Phase5Rollout.cpp.o"]
  result: clean under -Werror; the header edit rebuilt both objects

host arbiter suite
  SUMMARY checks=70 failures=0   (G006: 65; the five new checks PASS)
  argv: ["g++", "-std=gnu++17", "-O1", "-Wall", "-Wextra", "-Werror",
         "-I", "src/modules/fw_mode_manager/runway_takeoff", "-o", "/tmp/h",
         "test/phase5_rollout_snapshot_harness.cpp",
         "src/modules/fw_mode_manager/runway_takeoff/Phase5Rollout.cpp"]
  argv: ["/usr/bin/python3", "phase5_rollout_snapshot_test.py"]
  result: Ran 17 tests, OK (G006: 16). Declared and emitted check sets identical both ways.

acceptance gate, into a fresh evidence directory
  cwd:  /home/raychill/FixedWing_Vision_Landing
  argv: ["/usr/bin/python3", "scripts/verify_phase5.py",
         "--evidence-dir", "outputs/phase5_g007_acceptance"]
  exit 0, real 1m4.551s
  report: outputs/phase5_g007_acceptance/report.json (generated_at_utc 2026-09-30T16:52:43Z)
  aggregate_acceptance: {"accepted": true, "reasons": []}
  continuing_waiver_fingerprint.matches: true (all four observed == reviewed)
  Phase 3 baseline: ran 27 / failures 3 / errors 0 — the three waived ids only, waived_baseline
  Phase 5 coverage: 10 modules, 226 tests, 0 failures, 0 errors
  all six non-Phase-3 entrypoints unchanged: protocol 4, state_estimator 18, visual_guidance 20,
    px4_interface 27, runway_vision 7, bringup 14, repo_tests 155, repo_scripts_tests 187
  (test_phase5_landing_heading_wiring.py runs 29 with 2 environment skips when invoked directly;
  the gate's driver reports skipped=0 for it identically before and after this stage, so that is
  gate reporting, not a change)

regression diff, pre-edit vs post-edit, every entrypoint
  all 19 entrypoint tuples (exit code, ran, failures, errors, classification) identical.
  The only movement in the stage is inside the rollout module: harness checks 65 -> 70 and one
  new test method, with the module's own test count and every other module unchanged.

mutation controls (each on a /tmp copy or against a byte-restored original)
  1. gate keyed on the verdict alone (`return verdict.authoritative;`)
       -> FAIL: a_takeoff_ground_roll_is_authoritative_but_is_never_republished,
                a_controller_that_already_published_is_never_overwritten
       -> 67/70 still PASS, i.e. the two failures are exactly the second-writer cases
  2. default collapsed back to fail-open (`publisher != TAKEOFF && publisher != LANDING`)
       -> FAIL: a_mode_outside_the_rollout_window_is_never_published   (1/70)
  3. a wheel publish injected into `control_auto()`
       -> FAIL: test_the_rollout_window_is_a_mode_whose_controller_publishes_nothing
  4. a wheel publish injected into `control_idle()`
       -> FAIL: the same test, via its `control_idle` limb
  (3) and (4) were run against the working tree and restored; the restored file's sha256 equals
  the pre-mutation sha256 exactly (`eb54f294...e88781`), and every mutation was reverted.

unchanged by this stage
  SDF triad combined sha256 8e894adefd10e5bf38ba64cf03c4e66e3aafbb4590ced42227c345aa219f158f
  (recomputed before and after the compile check; identical, and equal to the reviewed value)
  `FixedwingAttitudeControl.cpp`, `GroundAlignment.{cpp,h}`, `navigator/land.cpp` and every other
  Phase 3 file: `git diff` empty. No Phase 3 algorithm, mapping, validity rule, wheel controller,
  launch parameter or handoff behaviour was edited.
  no simulator, no SITL session, no background process left running
```

Edited files, for review:

```
7970ab11a07a9675cb6dadf8f23838ede1de06212f8d47b675ba67dd47265204  .../runway_takeoff/Phase5Rollout.h
90bd56f0509158f2abf58b61a8be168cdc84cf35be3109bfae435c73c2691424  .../runway_takeoff/Phase5Rollout.cpp
7e3cb942c8bcb7458eda2480d6d2dad38fca2ea3c654de44486059539d8df063  .../fw_mode_manager/FixedWingModeManager.hpp
eb54f294c927b5790f6ac20bed7429bdabea0e999ed9aa9dc5327cf9d0e88781  .../fw_mode_manager/FixedWingModeManager.cpp
8b2633f518e3634b31f43892bf95e58c3f79b1e94ae64e1a665522cbed53e31f  test/phase5_rollout_snapshot_harness.cpp
b008937a942edc57758c6d0976d15d5b9ac736ba57db34a8ea796e5ec7d9e0cf  test/phase5_rollout_snapshot_test.py
```

`outputs/phase5_g007_pre_edit/`, `..._post_edit/` and `..._final/` are the earlier runs of this
same stage; `..._acceptance/` is the authoritative one and is the run the numbers above describe.

## 5. The independent adversarial pass

Two reviewers were asked to **refute** the two claims this change rests on, followed by an
adjudicator. Neither claim was refuted. Their material output:

**Scope — not refuted.** No binding document forbids a new publisher of
`fixed_wing_runway_control`, forbids editing the `Run()` cycle, or freezes
`FixedWingModeManager.cpp`. The decisive check is the pin set: `test_phase5_phase3_isolation.py`
`FROZEN_PHASE3_SHA256` holds exactly four ROS Python files
(`semantic_adapter.py`, `ground_alignment_bridge.py`, `ground_alignment_mavlink.py`,
`runway_vision_node.py`) and **none** is touched by this change; and `scripts/verify_phase5.py:72`
states that HEAD and dirty state are "kickoff provenance, not freeze points for later Phase 5
work", which the G001 waiver records too. The phrase "one publisher" occurs only in review records
describing the existing tree, never as a prohibition.

The reviewer also surfaced a document not previously cited in the Phase 5 records, which grants
the licence directly: `.omx/context/phase5-landing-heading-intake-20260928.md:17` — *"Only a
separate Phase5 lifecycle/ownership wrapper is allowed **where Phase3's one-way takeoff handoff
and model release cannot serve post-landing rollout**"* (same in
`.omx/interviews/phase5-landing-heading-20260928.md:16`). That is this change's condition
precisely: the one-way handoff has completed and cannot serve the rollout, which is why no
controller publishes there.

**Safety — not refuted, one caveat recorded.** The reviewer enumerated every reader of the topic
(`FixedwingLandDetector`, `FixedwingAttitudeControl`, the logger, and an opt-in default-off zenoh
bridge; `dds_topics.yaml` does not list it) and failed to construct a failure for each of the five
attacks: no unmapped publishing mode exists, so no cycle can carry two writers; the forced-landed
latch can only ever be forced *true* and `STATE_FLYING` fails its `< STATE_CLIMBOUT` test, so the
publish cannot create it, and no landing rollout can be un-latched because `landed` there comes
from the detector's own velocity/accel/rotation logic; Commander has **zero** references to the
wheel topic, so the disarm deferral cannot be reached by this publish at all; and the takeoff
ground roll is refused by the gate, leaving the state machine's frame intact.

The caveat, recorded rather than smoothed over: making the topic continuously fresh does remove
the attitude controller's 1 s staleness fallback in the post-LAND window, replacing
`wheel_u = _manual_control_setpoint.yaw` with the wheel controller holding the arbiter's heading
plus the `FW_LND_NUDGE`-gated stick rate. With `FW_LND_NUDGE=0` the yaw stick is therefore dropped
for that window where the stale-topic baseline fed it straight through. This matches what the
stock landing controllers do under the same parameter (they zero the nudge identically), so it is
a continuation of the landing path rather than a broken wheel path — but it is a real behavioural
delta and it is gated on a parameter, which is why the reviewer set its confidence to medium
rather than high. It is noted here so the decision to accept it is visible.

**Adjudicator.** It re-verified both refutations' citations against the files rather than taking
them on trust, and returned `scope_survives: true`, `safety_survives: true`,
`required_fixes: []`. On scope it independently re-read the constraint text, confirmed it names
Phase 3 assets and that none was edited (`git status`/`git diff` empty over
`src/modules/fw_att_control/` and `runway_takeoff/GroundAlignment.{cpp,h}`), re-checked that the
four ROS pins still match on disk and contain no PX4 path, and found no text freezing the topic.
The nearest counter-text (`g006:164`) presupposes a publish path *without* mutual exclusion, which
the gate supplies. On safety it independently confirmed the eight publish sites and that the four
publishing controllers are reached only from the four dispatch cases, so no cycle can carry two
writers; that the latch can only be forced *true* and `STATE_FLYING` fails its test; that the
20 ms cadence makes the release pulse observable against the reader's ≤20 ms loop; and that
Commander has zero reads of the topic. It named two non-refuting residuals, **both already
recorded above**: the publisher runs only on the main run path (so a release owed on the
external-nav path is served only by the attitude controller's 1 s stale fallback), and the
`FW_LND_NUDGE=0` stick drop.

> **Correction (2026-10-05, G005-NEUTRAL-CONSUMPTION).** The adjudicator's "the 20 ms cadence makes
> the release pulse observable against the reader's ≤20 ms loop" no longer holds and should not be
> relied on: two loops at a nominally equal period have no guaranteed ordering, so a release published
> on one cycle could be read by no cycle at all. `Phase5Rollout` therefore carries the release as a
> hold that ends on the wheel controller's own `landing_gear_wheel` heartbeat rather than on the
> clock; see `phase5_g005_rollout_arbitration.md` and §R1/§R6 of
> `phase5_g005_corrected_execution_record.md`. The rest of this section — the eight publish sites, the
> mutual exclusion, the latch direction, Commander's zero reads — is unaffected.

Both reviewers observed that the mapped files changed under them mid-review and judged a frozen
hash; one independently found the fail-open `default` in the first version before it was fixed.
That is recorded because it is the reason §3 exists.

## 6. What is still not fixed, and the decision it needs

**Blocker 1 — the evidence validity predicate.** `kPhase5EvidenceValidityPredicateAvailable` is
`false`, so `update_phase5_rollout()` marks every arriving request unacceptable and the arbiter
can never take `OWNER_VISION`. The refutation pass confirmed there is no non-editing route to
`GroundAlignment::acceptRequest`'s per-request verdict: it is private and non-static, and the only
published verdict comes out of a takeoff-only `update()`. The documented extraction rewrites
source text that two pinned Phase 3 tests assert on, moving the reviewed baseline from 27/3/0 to
27/4/1. **This is still open.** What this stage changes is that the *consequence* is now a
correct, observable native rollout — `OWNER_NATIVE`, wheel enabled, heading NAN capturing current
yaw — rather than a verdict with no actuator behind it.

**§2.4 — the Phase 5 ROS chain cannot transmit.** It reuses the byte-pinned
`ground_alignment_bridge.py`, whose handoff latch and the gate's open condition are the same
`px4_handoff_eligible` observation, so the chain is silent in the boot in which the handoff
happened. The files that would have to change are pinned by `test_phase5_phase3_isolation.py`.
**This is still open**, and it is the reason the commands in this record are host-side only: with
the transport dead, no end-to-end visual rollout can be exercised regardless of the arbiter.

**Blocker 2 — the stale-true `px4_handoff_eligible`.** Unchanged by this stage. Note that the new
publisher does *not* worsen it: the queued-request path it worried about runs through `AUTO_TAKEOFF`
→ `PUBLISHER_TAKEOFF` → refused.

**Decision requested.** Whether to authorise the Phase-5-owned evidence topic and message, which
resolves §2.4 and Blocker 1 together and is the only remaining path to an end-to-end visual
rollout. The wheel-verdict publication question that G006 §4 paired with it is **now settled by
this stage** — published from the mode manager's own cycle, with the takeoff-roll scoping and the
dual-publisher question resolved by the fail-closed gate in §3.

## 7. Boundary

SITL and real-aircraft acceptance remain outside this stage's authorization, as the handoff
requires; nothing here was run against a simulator or an aircraft, and the post-LAND window is
verified on the host and by static enumeration of the mode dispatch, not by flight. The dirty
worktree and the G001 continuing-waiver fingerprint are preserved and the gate records both. No
temporary process or background service was left running.

One observation outside this stage's scope, not acted on: `CLAUDE.md`'s "Test" section lists
`PX4-Autopilot/scripts/tests` and `PX4-Autopilot/tests`, neither of which exists in this tree. The
suites the gate actually runs are the repository-root `scripts/tests` and `tests`, reported as
`repo_scripts_tests` and `repo_tests`.

## 8. Rework: the ownership telemetry follows the publish path

Review finding on this stage: `publish_phase5_rollout_status()` copied
`_phase5_rollout_verdict.authoritative` straight into the topic, and that field does not mean what
the topic needs. `Verdict::authoritative` is answered *before* the cycle's controller has run, so it
says "this arbiter is willing to own the cycle" — not "this arbiter's content reached the topic".
On the takeoff ground roll the two come apart, because `FixedwingLandDetector` forces `landed` true
through `runway_takeoff_state < CLIMBOUT` while `control_auto_takeoff()` — which publishes wheel
fields of its own and never applies the verdict — is the controller that runs. The topic therefore
claimed ownership, and reported the arbiter's heading fields, over a frame another controller wrote.

Reproduced on the host against the unmodified arbiter before any edit: `authoritative=1`,
`owner=native`, `reason=evidence_invalid`, `session_active=1`, `wheel_publish_allowed(TAKEOFF)=0`,
`wheel_heading_rad_ned=NaN`. §3's gate was right; only the telemetry was wrong.

The fix separates the two questions the way `wheelPublishAllowed()`'s own comment already
distinguished them, with a predicate that says which publishers carry the verdict's content:

| File | Change |
|---|---|
| `Phase5Rollout.h` / `.cpp` | `arbiterOwnsWheelContent(verdict, publisher)` — true for the rollout window and the landing controllers, false for the takeoff controllers and for a mode with no publisher, spelled as the two that *do* carry it so a publisher added later is refused until it is taught to apply the verdict. `wheelPublishAllowed()` is now written in terms of it plus the window, so what the gate permits and what the caller may report cannot come apart |
| `FixedWingModeManager.cpp` | `publish_phase5_rollout_status()` takes the cycle's `WheelPublisher`; `status.authoritative` is `arbiterOwnsWheelContent(...)` and the three wheel fields are cleared to `false`/`false`/`NaN` when it is false. The call moved from before the dispatch to after `publish_phase5_rollout_wheel_control()`, because the publisher it must name is `_control_mode_current`, assigned by `set_control_mode_current()` *inside* the cycle. The external-navigation path names `PUBLISHER_ELSEWHERE` explicitly rather than reading a mode it never set |
| `msg/Phase5RolloutStatus.msg` | the `authoritative` and wheel-field comments now state the publisher condition and the clearing, comment-only; the generated struct is unchanged field for field |
| `test/phase5_neutral_reset_composition_harness.cpp` | a wheel-topic model for the four publishers and a status model that mirrors the manager, plus `scenarioTheTakeoffGroundRollsStatusMatchesItsTopic()` driving 400 cycles of the real gate and arbiter, and a corpus loop over all four publishers |
| `test/phase5_rollout_snapshot_harness.cpp` | three checks — the takeoff roll owns no published content, the landing publish carries the verdict without a second writer, the rollout window owns exactly the cycles it may publish |
| both `.py` suites | the new checks, three pinned values, two named telemetry mutants, and pins that the manager derives the ownership from `arbiterOwnsWheelContent` and publishes the status after the wheel publish |

`authoritative` is unchanged on the landing publishes and in the rollout window, where the predicate
reduces to the old expression; the only reachable behaviour change is the takeoff ground roll,
where it is now false. Phase 3 is untouched: no Phase 3 file is in the diff, and the Phase 3 state
suite still reports the waivered 27/3/0.

Measured, on the takeoff-roll scenario (400 cycles):

```
takeoff_roll_verdict_authoritative_cycles                   400
takeoff_roll_topic_frames_written_by_the_takeoff_controller  400
takeoff_roll_status_claimed_ownership_cycles                  0
```

and on the same verdict the old and new derivations differ exactly where the finding said they did:
`old authoritative=1 wheel_enabled=1`, `new authoritative=0 wheel_enabled=0`. Boundary as in §7 —
host-side only, nothing run against a simulator or an aircraft.

## 9. Rework: the publisher now carries a bounded cleanup, and where it stops (2026-10-07)

The post-LAND rollout window this stage built is also the window in which a heading cached by an
earlier visual cycle has to be cleared, and round 7 of G005 put that cleanup into it. What that
changes for this stage's publisher, and what it does not:

The publisher already refused to write over another controller's frame (`wheelPublishAllowed`), and
the cleanup is expressed inside that refusal rather than around it. On the rollout window
(`PUBLISHER_NONE`) the mode manager publishes the arbiter's neutral itself; on the landing
controllers (`PUBLISHER_LANDING`) it must not publish a second frame, so the landing controller
applies the verdict into its own frame; on the takeoff controllers and with no publisher it refuses.
The single-final-wheel-publisher invariant this stage established is unchanged, and no second
wheel-control frame was added.

The release is a held state, not a pulse: it is republished every cycle until the wheel controller's
own `landing_gear_wheel` heartbeat shows it read one. That needs a *second* input the publisher did
not previously have — `_last_runway_control_publish_us`, stamped inside `publish_runway_control()`
rather than at the eight call sites, so a site added later cannot leave the topic looking older than
it is. It is also what lets the arbiter prove a clearance with no publish at all, from the
controller's own disabled branch, when there is no window to publish on.

Two things this stage's §6 does not change. Blocker 1 (the validity predicate) and Blocker 2 (the
stale-true `px4_handoff_eligible`) are exactly as they were: the cleanup runs on the rollout window,
which needs no new evidence, so it neither depends on nor resolves either. And the LANDING residual
recorded in `docs/phase5_g005_corrected_execution_record.md` §R14 — a heading cached before an
automatic landing phase in which `session_active` is false, where the landing controllers' own NAN
publish preserves it — is outside this publisher's reach for the same reason it is outside the
arbiter's: clearing it there means either editing the native landing publish or publishing a second
frame over it. It is reported as an unresolved acceptance blocker with the authority it would need,
not worked around.

# Phase 5 G006 — the unmeasurable-stop alarm, and the decision the rest still needs

Corrective stage on top of `docs/phase5_g005_rollout_arbitration.md` and the independent
re-verification recorded in `docs/phase5_g005_review_addendum.md`.

One defect identified by that review is fixed here: spec criterion 6
(`.omx/specs/deep-interview-phase5-landing-heading.md:30`) requires "invalid speed, invalid state, or
lost stop evidence" to reach the operator, and the arbiter had no condition, no field, and no carrier
for it. The remaining findings — §2.1, §2.2, §2.4 and both blockers — are **not** fixed, and §4 below
states the decision they need. Nothing in this stage touches Phase 3.

## 1. What was changed

The disarm deferral (`Phase5Rollout.cpp:121`, `defer_disarm = landed && !disarm_ready`) asks
Commander to hold its own landing auto-disarm. The dwell that is the only route out of that
suppression runs on a valid ground-speed sample, so when the sample is invalid the suppression cannot
end: `disarm_ready` can never become true, and `Commander.cpp:2384-2385` pins
`_auto_disarm_landed` false every cycle on the strength of the republished request. Nothing said so.
The verdict's `alarm` was reachable only from visual-heading evidence, and the status topic that
carries it reaches no operator — Commander copies four fields and discards the rest, and nothing in
`dds_topics.yaml`, the MAVLink streams or `ros_ws/` reads `phase5_rollout_status` at all.

Four changes, all inside the Phase 5 deliverable:

| File | Change |
|---|---|
| `runway_takeoff/Phase5Rollout.h` / `.cpp` | `Verdict::stop_evidence_alarm`, computed as `defer_disarm && !speed_measured` where `speed_measured` is the same expression the dwell uses, named once so the two cannot drift |
| `msg/Phase5RolloutStatus.msg` | the field, documented as the second alarm axis and as a condition that never releases the deferral |
| `FixedWingModeManager.{hpp,cpp}` | `raise_phase5_rollout_alarms()`: edge-triggered critical events, one per axis, re-armed when the condition clears; `status.stop_evidence_alarm` published |
| `test/phase5_rollout_snapshot_harness.cpp` / `_test.py` | five new checks under a new declared claim, `an_unmeasurable_stop_reaches_the_operator` |

Three properties of the fix are deliberate and are asserted by the new checks:

* **It is keyed on the loss of the measurement, not on the criterion being unmet.** A vehicle still
  rolling above the threshold is being measured and is simply not a stop yet. Alarming on that would
  fire on every ordinary rollout and make the alarm meaningless for the case that matters — the same
  reasoning the existing `alarm` field already applies to native fallback.
* **It does not release the deferral, and it is not a timer.** Handing the decision back to
  Commander's landed-only fallback would disarm an aircraft whose stop was never measured, which is
  the outcome "never timer-only Phase5 disarm" forbids. The remedy the criterion names is the
  operator.
* **The two alarms stay two fields.** Losing the heading and losing the speed are different faults
  with different remedies, and an operator told only "alarm" could not tell which to look at.

Both events are raised on the edge into their condition rather than at 50 Hz, and both re-arm when
the condition clears, so a second episode is reported rather than silenced by the first. The visual
alarm gained its carrier here too: the condition already existed, but it reached no one.

## 2. Verification

Run from `/home/raychill/FixedWing_Vision_Landing`. No simulator was started.

```
compile check (surgical; does not re-run the SDF jinja target)
  argv: ["ninja", "-C", "build/px4_sitl_default",
         ".../modules__fw_mode_manager.dir/FixedWingModeManager.cpp.o",
         ".../runway_takeoff.dir/Phase5Rollout.cpp.o"]
  result: clean, warnings-as-errors; uORB headers regenerated from the edited .msg

host arbiter suite
  argv: ["g++", "-std=gnu++17", "-O1", "-Wall", "-Wextra", "-Werror",
         "-I", "src/modules/fw_mode_manager/runway_takeoff", "-o", "/tmp/p5r_harness",
         "test/phase5_rollout_snapshot_harness.cpp",
         "src/modules/fw_mode_manager/runway_takeoff/Phase5Rollout.cpp"]
  result: SUMMARY checks=65 failures=0 (was 60; the five new checks are PASS)

  argv: ["/usr/bin/python3", "phase5_rollout_snapshot_test.py"]
  result: Ran 16 tests, OK. The declared/emitted check sets are identical in both directions.

Phase 5 suites, all green
  PX4  landing_fault 16, landing_geometry_native_conformance 20, landing_geometry_snapshot 12,
       mission_overlay 10, navigator_landing_binding 55, rollout 16, session_record 16
  ROS  heading_gate 38, landing_heading_wiring 29 (2 skipped), phase3_isolation 13
  (PX4 `phase5_session_record_mutation_probe.py` errors on a synthetic /tmp tree missing
  `navigator/mission.cpp`. It is not discovered by the gate — the reviewed coverage is the ten
  modules above — and it behaves identically before and after this change.)

acceptance gate, into a fresh evidence directory
  cwd:  /home/raychill/FixedWing_Vision_Landing
  argv: ["/usr/bin/python3", "scripts/verify_phase5.py",
         "--evidence-dir", "outputs/phase5_g006_post_edit"]
  exit 0, real 1m6.025s
  report: outputs/phase5_g006_post_edit/report.json (generated_at_utc 2026-09-30T16:34:27Z)
  aggregate_acceptance: {"accepted": true, "reasons": []}
  continuing_waiver_fingerprint.matches: true (all four observed == reviewed)
  Phase 3 baseline: ran 27 / failures 3 / errors 0 — the three waived ids only
  Phase 5 coverage: 10 modules, 225 tests, 0 failures, 0 errors, 0 skips
  all nine entrypoints classified acceptable:
    px4_phase3_ground_alignment_state  exit 1  waived_baseline  ran 27 fail 3
    px4_phase3_ground_alignment_protocol exit 0 passed ran 4
    ros_runway_state_estimator 18, ros_fixedwing_visual_guidance 20, ros_px4_interface 27,
    ros_runway_vision 7, ros_bringup 14, repo_tests 155, repo_scripts_tests 187
  per-module Phase 5: landing_fault 16, geometry_native_conformance 20, geometry_snapshot 12,
    mission_overlay 10, navigator_landing_binding 55, rollout 16, session_record 16,
    heading_gate 38, landing_heading_wiring 29, phase3_isolation 13

unchanged by this stage
  SDF triad combined sha256 8e894adefd10e5bf38ba64cf03c4e66e3aafbb4590ced42227c345aa219f158f
  (recomputed before and after the compile check; identical, and equal to the reviewed value)
  `outputs/verify_phase5/` and `outputs/phase5_g005_reverify/` were not written to
  no Phase 3 source, launch file, algorithm, mapping, validity rule or wheel controller was edited
  the pre-edit baseline of this stage is `outputs/phase5_g006_pre_edit/`, also accepted
```

Edited files, for review:

```
554ff2025ed05a01b753a5c0a5ac28fd0c9e82c58d591642adf620e81856d0ac  .../runway_takeoff/Phase5Rollout.h
69d23de790114e3d0e79d5715f24666d1f868eee6bd300146e890683a25bcbeb  .../runway_takeoff/Phase5Rollout.cpp
21d8974bd1642605a2b5cd299fdfb1c550dcc892107d8e65e31c4477c8684e32  msg/Phase5RolloutStatus.msg
ca2d5ea9d40d6cd6c34888fb420f3243324353581e711543396b21930a1c5a36  .../fw_mode_manager/FixedWingModeManager.hpp
1aa3fa2314a8a422523a8483b1d305f889e3e7673bdbde31c00aabf90935af16  .../fw_mode_manager/FixedWingModeManager.cpp
b44f93483c92cedb13ea4167580c44f0d8fdff215e79d7187f497bf41254262c  test/phase5_rollout_snapshot_harness.cpp
ecce3499c82b391c0829f5b58d39c9c60e2d5990e06ac8201e0851c1b823bdff  test/phase5_rollout_snapshot_test.py
```

## 3. Corrections to the earlier records

An independent adversarial pass over the G005 review's findings confirmed most of them and corrected
three claims. They are recorded here because they change what the remaining work is.

* **§2.1's application window is 0-3 cycles, not zero, and it is not mission-only.** The navigator
  observes `landed` on its own 20 Hz poll and the mode manager runs at 50 Hz, so the arbiter is both
  authoritative and dispatched for 0-60 ms before the LAND item completes; the addendum's "the
  release cycle's `wheel_steering_neutral` never actuates" is too strong. Its corollary — that a
  non-mission LAND is the case where the premise holds — is **false**: `navigator/land.cpp:93-101`
  performs the same IDLE substitution on the landed cycle, so the circular LAND has the same
  zero-application window. A fix aimed only at the mission case would not fix the other one.
* **§2.3's reachability argument is weaker than stated for its one named trigger.** A persistent
  `v_xy_valid == false` is also a condition PX4's failsafe framework acts on, and a resulting mode
  change ends the session and releases the deferral through `Commander.cpp:2387-2389`. The gap is
  unaffected, because triggers that need no EKF pathology produce the same stuck state — which is why
  the fix is keyed on measurement validity rather than on any one cause.
* **The G005 record's "bounded by the topic's freshness" argument does not hold.** The suppression is
  bounded only against a *stopped* publisher: the mode manager re-stamps `status.timestamp = now`
  every cycle (`FixedWingModeManager.cpp:3249`), so the age a reader sees is one cycle, not 500 ms.
  The argument that made an unbounded suppression acceptable is therefore not an argument, which is
  what left the missing alarm with no backstop. The header's matching sentence said it too and is
  corrected in this change (`Phase5Rollout.h:251-259` now states what the bound actually catches).

## 4. What is still not fixed, and the decision it needs

The independent pass reclassified §2.1: the fix belongs in Phase 5 wiring, not in Phase 3, so it is
**not** a scope expansion — the scope grant is PRD step 7 ("Add only separate Phase5 wiring/telemetry
and, if necessary, a thin lifecycle/transport adapter"), and spec `:21` delegates internal
state-machine placement to the implementer. It was not implemented here because the shape of the fix
is a safety decision, for these reasons:

1. `fixed_wing_runway_control` has exactly one publisher, and `FixedwingLandDetector.cpp:62-79`
   reads it to *force* `landed = true` while `runway_takeoff_state < CLIMBOUT` and the topic is fresh
   (under 500 ms). A Phase-5-owned publish path that re-stamped the topic through a takeoff ground
   roll would break that latch, which would un-land the vehicle during takeoff. The surviving
   observation is that `landed` is force-true for the whole takeoff roll, so a publisher keyed only
   on the arbiter's `authoritative` would run there.
2. The same publish path would make the topic permanently fresh, which removes the attitude
   controller's 1 s staleness fallback (`FixedwingAttitudeControl.cpp:358-363`) — today the only
   thing that ever clears the cached heading in the mission flow. That is the intended design, but it
   widens the surface the arbiter is the sole owner of, from 0-3 cycles to the whole rollout.
3. That makes §2.2 part of the same decision rather than a separate tidy-up. Today `authoritative`
   is true through the post-handoff takeoff roll, where `control_auto_takeoff()` publishes the
   unarbitrated frame at `:1338`, so the topic asserts a wheel content it did not produce. Any
   publish path gated on that flag inherits the bug. The status is published at `:2416`, before the
   dispatch at `:2458`, so a "was applied this cycle" flag cannot simply be read back either.
4. `test-spec:13` requires "no dual actuator publisher". Adding a publish path while the two landing
   controllers keep their own `apply_phase5_rollout_wheel_control` call would create exactly that.

The remaining findings do need a scope decision, and are blocked on it rather than on engineering:

* **§2.4 — the Phase 5 ROS chain cannot transmit.** It reuses the byte-pinned
  `ground_alignment_bridge.py`, whose handoff latch and the gate's open condition are the same
  `px4_handoff_eligible` observation, so the chain is silent in the boot in which the handoff
  happened. The files that would have to change are pinned by `test_phase5_phase3_isolation.py`, so
  this is a scope expansion.
* **Blocker 1 — the evidence validity predicate.** `kPhase5EvidenceValidityPredicateAvailable` is
  false, so every request is refused. No non-editing route to `GroundAlignment::acceptRequest`'s
  per-request verdict exists — it is private and non-static, and the only published verdict comes out
  of a takeoff-only `update()` — and the documented extraction rewrites source text that two of the
  pinned Phase 3 tests assert on, moving the reviewed baseline from 27/3/0 to 27/4/1.
* **The interpretive fork is unresolved.** No binding text makes C1's "validity rules" mean the
  vision-side `runway_state_estimator` contract rather than `acceptRequest`'s conjuncts, and two
  binding texts point the other way. This decides whether a Phase-5-owned validity contract is
  forbidden duplication or a contract for a different subject, so it is the user's call.

**Decision requested.** Whether to authorize a Phase-5-owned evidence topic and message (which
resolves §2.4, Blocker 1 and the fork together), and whether the wheel verdict should be published
from the mode manager's own cycle — with the takeoff-roll scoping of §4.1 and the dual-publisher
question of §4.4 settled in the same change. Until that decision, the stop-evidence alarm is
independent of both: it is driven by the landing estimate, the session record and the local position,
all of which work today.

## 5. Boundary

SITL and real-aircraft acceptance remain outside this stage's authorization, as the handoff requires.
The dirty worktree and the G001 continuing-waiver fingerprint are preserved; the gate records both.
No temporary process or background service was left running by this stage.

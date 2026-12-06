# Phase 5 G005 — independent re-verification and validation gaps

Addendum to `docs/phase5_g005_rollout_arbitration.md`. It records what an independent
re-verification of the G005 deliverable confirmed, and what it found that the G005 document does not
claim. It is review evidence, not a design decision, and it changes no code.

## 1. Re-verification of the recorded claims — all reproduced

The G005 report was treated as untrusted and every load-bearing claim was re-derived from the tree.

| Claim | Method | Result |
|---|---|---|
| Gate accepted, fingerprint matches | re-ran the gate into a **separate** evidence dir | `accepted: true`, `reasons: []`, `matches: true` |
| Phase 3 baseline is the reviewed 27 / 3 / 0 | ran the suite directly | `Ran 27 tests` / `FAILED (failures=3)`, the three waived ids |
| Phase 5 covers 10 modules / 225 tests | parsed the re-run report | 10 modules, 225 tests, all passing |
| SDF triad unchanged | recomputed the combined sha256 | `8e894adefd10e5bf38ba64cf03c4e66e3aafbb4590ced42227c345aa219f158f` |
| `GroundAlignment.{cpp,h}` restored | sha256 + `git status` + symbol grep | byte-identical to submodule HEAD; `requestIsAcceptable` absent |
| Gazebo submodule frozen | `rev-parse HEAD` | `8b972f43…`, only an untracked `.omx/` |
| Arbiter runs on both run paths | traced call sites | external-nav path (2238) and main path (2415), both before mode dispatch |
| Phase 5 writes no throttle | grep of Phase 5 sources and the apply function | only the three `wheel_steering_*` fields |

Two apparent constraint violations were run down and are **not** violations: the Phase 3 airframe's
`G3_ALIGN_THR 0.0835` / `P3A_STB 0.1` is asserted by the pinned Phase 3 test itself (mtime
2026-08-17, pre-dating this goal), and the modified Phase 3 ROS sources match the `FROZEN_PHASE3_SHA256`
pins in `test_phase5_phase3_isolation.py` (mtimes 2026-09-24). Both are pre-existing dirty-worktree
state, as the handoff requires to be preserved.

## 2. New verified defects

Each was found by a diverse-lens reviewer and then handed to a separate adversarial verifier
instructed to refute it. 29 findings were raised; 13 survived; 16 were refuted. The four below are
the ones that bear on acceptance.

### 2.1 The arbiter is authoritative exactly where its output cannot be applied

`apply_phase5_rollout_wheel_control()` is called only from `control_auto_landing_straight()`
(`FixedWingModeManager.cpp:1818`) and `control_auto_landing_circular()` (`:2001`). But the arbiter
reports `authoritative` only when `landed` is true (`Phase5Rollout.cpp:140`), and `landed` is the
condition that completes the LAND item: the navigator then publishes `SETPOINT_TYPE_IDLE`,
`set_control_mode_current()` selects `FW_POSCTRL_MODE_AUTO` (`:467-470`), and the dispatch calls
`control_auto()` (`:2458-2462`) — a function that contains **no** `_fixed_wing_runway_control_pub.publish`
at all. `fw_mode_manager` is the sole publisher of that topic (all 7 sites are inside the takeoff and
landing controllers), and `FixedwingAttitudeControl.cpp:361-368` treats the topic as usable only while
it is under 1 s old.

So after the LAND item completes — the plan's own "after Mission LAND completes" window — the wheel
verdict has no application site, and the release cycle's `wheel_steering_neutral` never actuates. The
G005 document's comment at `FixedWingModeManager.cpp:2413-2416` shows the disarm approval was
deliberately hoisted out of the landing controllers for exactly this reason; the wheel application was
not, and acceptance criteria 2-4 are reachable only on the host harness, not at the wheel.

Corollary worth stating plainly: once no controller is publishing, the attitude controller clears its
own cache (`_steering_wheel_yaw_setpoint = NAN`, integrator reset) after 1 s. The hazard the arbiter
is written against — a cached visual heading actuating through the whole rollout — is therefore
already bounded in the mission case by that freshness rule. The arbiter's premise holds for a
non-mission LAND, where the landing controller keeps running while landed; it needs to be re-stated
for the mission case the plan targets.

### 2.2 The status topic's `authoritative` contract is not honored in the takeoff roll

`Phase5RolloutStatus.msg` documents the wheel fields as "the fields the arbiter published into
`fixed_wing_runway_control` this cycle". The land detector forces `landed = true` for every
`runway_takeoff_state < CLIMBOUT`, so `authoritative` is true through the post-handoff takeoff ground
roll — where the dispatching controller is `control_auto_takeoff()` and the published frame is the
unarbitrated one at `:1338`, carrying a concrete `completed_handoff.vehicle_heading_rad_ned`. The
topic therefore reports a NAN heading as published on a cycle where a concrete heading was. Latent
today (nothing consumes `authoritative`), but it is a trap for whichever fix resolves §3.

### 2.3 The disarm deferral has no alarm when its criterion can never be satisfied

`defer_disarm = landed && !disarm_ready` (`Phase5Rollout.cpp:121`) is republished every cycle for as
long as the session is live, and `Commander.cpp:2384-2385` pins `_auto_disarm_landed` false every
cycle the deferral holds. A reachable trigger needs no motion: `vehicle_local_position.v_xy_valid`
false (EKF horizontal dead-reckoning exceeded) makes `speed_valid` false
(`FixedWingModeManager.cpp:3166`), so the dwell never starts, `disarm_ready` stays false, and
`COM_DISARM_LAND` never expires. The session does not end either — `nav_state` stays `AUTO_MISSION`
because the post-mission loiter switch is gated on `!landed`. The plan's spec
(`.omx/specs/deep-interview-phase5-landing-heading.md:30`) requires "alarm/manual handling" for
exactly this case, and there is none: `Verdict::alarm` covers only lost *visual* evidence.

The header's "bounded by the topic's freshness" claim (`Phase5Rollout.h:238-241`) does not hold here,
because the publisher is the module that re-stamps the topic every cycle; the 500 ms age bound only
bounds a publisher that stops. Note the plan forbids a timer-only remedy, so the gap is the missing
alarm, not the missing timeout. Manual and emergency disarm are untouched.

### 2.4 The Phase 5 ROS chain appears dead, which also masks Blocker 2

The Phase 5 gate opens on `px4_handoff_eligible == true` (`phase5_heading_gate.py:368`). That is the
same observation on which the reused, unmodified `GroundAlignmentBridge` latches `_handoff_complete`
and returns before building any request (`ground_alignment_bridge.py:71-77`). The gate's open
condition is the bridge's refusal condition, so no Phase 5 request is emitted in the boot in which
the Phase 3 handoff occurred.

This does not remove Blocker 2 — it means the hazard the G005 document describes as reachable is not
reachable *through this deliverable*, because the deliverable is silent. The correct statement is
that the ROS chain is non-functional for its stated purpose, and that the queued-request hazard
remains a property of the transport design rather than of this code.

## 3. The decision this still needs

Both blockers stand, and the probe that was asked to refute them found them **resolvable only by the
same single change**: take Phase 5 off `ground_alignment_request` and give it a Phase-5-owned
evidence topic and message. Every attempt to read a trustworthy verdict out of the existing Phase 3
surface is closed — `GroundAlignment`'s public surface (`GroundAlignment.h:38-42`) only reflects a
request that instance accepted via its takeoff-only `update()`; calling `update()` outside takeoff
changes Phase 3 behaviour; a second instance corrupts the `ground_alignment_status` topic; and the
ROS-side files that would have to change are byte-pinned by `test_phase5_phase3_isolation.py:32-41`.

The one interpretive fork to settle, because it decides whether a Phase-5-owned validity contract is
"a second copy of Phase 3's validity rules" (forbidden) or a contract for a different subject:
whether the constraint's "validity rules" means `GroundAlignment::acceptRequest`'s conjuncts, or the
vision-side freshness/stability/validity/edge-risk contract in `runway_state_estimator` — the latter
being the reading under which the phrase sits naturally beside "visual algorithms" and "mappings".

Because §2.1 shows the wheel verdict has no application site after the LAND item completes, that
siting question should be settled in the same decision; §2.3 should be added to the plan's alarm
requirements, and §2.4 replaces the G005 document's Blocker 2 consequence paragraph.

## 4. Evidence and commands

Re-verification run (additive; the recorded bundle at `outputs/verify_phase5/` was left untouched):

```
cwd:  /home/raychill/FixedWing_Vision_Landing
argv: ["/usr/bin/python3", "scripts/verify_phase5.py",
       "--evidence-dir", "outputs/phase5_g005_reverify"]
exit: 0    verdict: {"accepted": true, "reasons": []}
```

No code, test, launch, or SDF file was modified by this review. No background process was left
running. SITL and real-aircraft acceptance remain outside this stage's authorization.

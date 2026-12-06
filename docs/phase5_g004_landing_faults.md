# Phase 5 G004 — the landing geometry can be lost after the release

Child task 4 of the approved Phase 5 plan: *keep the vehicle safe when the accepted landing geometry
stops being usable in flight — inhibit the release on the ground, hold before LAND, go around on the
LAND leg before the flare, and past the flare keep the native landing and say so.*

`docs/phase5_g001_verification_gate.md` fixes the verification gate,
`docs/phase5_g002_session_record.md` the session record, and `docs/phase5_g003_landing_geometry.md`
the derivation. All three are about geometry that is still *valid*. This document is the design
record for what happens when it is not, and it covers
`PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/Phase5LandingFault.{h,cpp}`, its caller in
`navigator/mission.cpp`, and the tests that drive both.

## What this exists for

G003's derivation and G002's session record are read at the two boundaries a mission has: the ground
release, where `Phase5LandingPlan::groundReleaseBlocked()` holds the roll, and the mission-item
boundary, where `uploadedLandingPatternBlocked()` refuses to convert an item. Both are
**preconditions**: they answer "may this flight start" and "may this item become a setpoint".

Neither answers the vehicle that is already flying. The geometry is attested by a session record that
a live estimator publishes, and that attestation can go away between the release and the touchdown —
the record is invalidated, the armed session changes, the held target stops being valid. That is the
one case in which "do nothing" is not a safe answer, because the aircraft is descending towards a
target nobody is vouching for any more.

`Phase5LandingFault` is that answer. It decides; it commands nothing and it flies nothing.

## The four branches, and why the layering is by *where the vehicle is*

The branch is chosen by phase, not by which input failed. A lost attestation means a different thing
at each point of the approach, and the difference is what is still reversible:

| Phase | Action | What it means |
|-------|--------|---------------|
| `OnGround` | `ACTION_INHIBIT_RELEASE` | Nothing moves. The takeoff roll may not start; the release gate holds it. |
| `Airborne` (LAND not active) | `ACTION_REQUEST_HOLD` | A native reposition-hold at the abort clearance. |
| `LandActive` (before the flare) | `ACTION_REQUEST_GO_AROUND` | PX4's own go-around, while the automatic criteria still pass. |
| `Flaring` | `ACTION_KEEP_NATIVE_LANDING` | Nothing is commanded. The landing is committed; alarm and record only. |

The phase is an input to the policy and is derived by the caller from the vehicle, not from an
altitude or a timer: `land_detected` for the ground, the current mission item for the LAND leg, and
`position_controller_landing_status.flaring` for the point of no return. The phase **at the first
fault is latched**, along with the action: a vehicle that has already been sent around does not get a
second, different instruction when its phase advances or its mission item changes underneath it.

Two things the latch is not. It is not cleared by the **touchdown** that ends the airborne part of the
flight — the wheels coming down is the event most likely to arrive while an operator is still reading
the flare's critical alarm, and clearing the latch there would downgrade it to a warning with nothing
left saying the geometry was lost, and would hand a bounce or a touch-and-go a fresh budget of
attempts. The ground branch declines to latch; it does not get to unlatch a decision it did not take.
It *is* cleared on the ground before any fault has been decided, which is what keeps a normal
pre-handoff roll from looking like a failure. What the touchdown does end is the **response**: no
reposition and no go-around is issued from the ground, first attempt or retry, because a command at an
aircraft on its wheels is a new flight instruction rather than a mitigation — while a request that was
never observed still ages into the takeover alarm instead of being retired with the roll-out.

## A command is not an outcome

Publishing `VEHICLE_CMD_DO_REPOSITION` or `VEHICLE_CMD_DO_GO_AROUND` is a request. PX4 refuses,
delays or drops it for its own reasons: the mode switch can be rejected, the flare lockout refuses
every *automatic* abort criterion once the controller is flaring, and the navigator only turns an
abort status into a loiter on a cycle where that status is newer than its own setpoint. So the policy
distinguishes "asked" from "confirmed" and never lets the first stand in for the second.

One of those deserves spelling out, because the loose version of it is reassuring in the wrong
direction. The flare lockout is not a blanket refusal of go-arounds past the flare:
`FixedWingModeManager::updateLandingAbortStatus()` refuses every *automatic* criterion but explicitly
exempts `ABORTED_BY_OPERATOR`, and `vehicle_command_poll()` maps `VEHICLE_CMD_DO_GO_AROUND` to
exactly that criterion — PX4 keeps the exemption precisely so a human can still abort a landing that
has begun. So a go-around sent from this policy past the flare would be honoured; it is withheld
because the approved post-flare behaviour is to keep the native landing, not because the vehicle would
ignore it. Both versions arrive at "command nothing" and only one of them is true, and the difference
matters to anyone reasoning about what the operator can still do: the exemption is a live option for
the person flying, which is the whole reason the post-flare alarm is critical rather than advisory.

The observations are the vehicle's own state, not the policy's intent — `Mission::phase5FaultTransitionProven()`:

* **HOLD** — the clearance the hold was built against could be **established** at all, the
  acknowledgement was accepted, the vehicle status is in `AUTO_LOITER`, and the current setpoint is a
  valid `SETPOINT_TYPE_LOITER` at the commanded horizontal position and at or above the commanded
  altitude. Both geospatial terms are compared against the datum the command was built from, with a
  tolerance rather than for equality: holding *higher*, or on a loiter whose centre lands a few metres
  off the requested point, is not a failure of the hold — it is the same hold flown from where the
  aircraft actually was. Two of those terms are not self-evident:

  * The **clearance** term cannot be inferred from the others. With the LAND item's altitude
    unreadable the hold falls back to the aircraft's own altitude, which is safe and is still
    commanded, but nothing then says that altitude clears the landing site — and a loiter that
    satisfies the fallback is not evidence that it does. That case stays operator-required until the
    clearance can be established.
  * The **position** term is what separates "the requested hold was installed" from "the mission's own
    loiter is still running". A loiter setpoint that was already in place when the fault fired — the
    one the aircraft is flying — satisfies the acknowledgement, the mode, the type and the altitude
    term on its own, so without this term a hold that was never installed could be certified by the
    very setpoint it was meant to replace. The tolerance is `kPhase5HoldPositionToleranceM` = 5 m,
    half of PX4's own `NAV_ACC_RAD`; anything near the orbit radius (`NAV_LOITER_RAD`) would accept the
    pre-fault loiter, which is the failure mode the term exists to reject.
* **GO AROUND** — the landing controller's `abort_status` is above `NOT_ABORTED`, within its TTL; the
  working item is `NAV_CMD_LOITER_UNLIMITED`; and the current setpoint is an active loiter. The
  status alone only says PX4 agreed to abort. The item is what says the LAND leg was actually
  replaced, which is the transition the plan asks for.

A request that is never observed to take effect stays reported as unobserved, and the verdict says
which kind of unobserved it is. See `Mission::phase5FaultTransitionProven()` and the `Reason`
enumeration in the header for the states that produces.

## The bound is measured or it is reported — never invented

`P5G_ABRT_WDOG` bounds how long an unanswered request is waited on. **Its shipped value is 0, and 0
means "unresolved".** No developmental SITL run has measured PX4's landing-abort transition latency
on this airframe, so there is no honest number to default to, and the binding constraint for this
task is explicit: choose and log the parameter from a measurement, or report it unresolved.

Unresolved does not weaken the response. The command is still issued, exactly once, and a rejection
still spends the bounded retry. What `0` removes is the ability to certify a transition by
*elapsing*: nothing times out into a success, so an unconfirmed request stays unconfirmed and
operator-required for as long as it lasts. A third attempt is not made — the retry budget is
`kMaxAttempts = 2`, because an unbounded retry loop against a mode manager that keeps refusing is how
a "safe" response turns into a fight with the vehicle.

**This is the unresolved item in this sub-goal.** Closing it needs a developmental SITL landing, a
faulted geometry, and a recorded latency from the command to the landing-abort status and the
indefinite loiter. Full SITL acceptance remains a separate manual gate, and this document does not
claim it.

## The command is native, and nothing is rewritten

Both commands are PX4's own (`VEHICLE_CMD_DO_REPOSITION` with `param2 = 1`, which is the "switch to
the requested mode" form, and `VEHICLE_CMD_DO_GO_AROUND`). No airborne setpoint is injected behind
the mode manager, the stored mission is never written, and no dataman call is made. That is kept true
by construction rather than by review:

* the policy is a pure unit with no PX4 headers — a structural test forbids `dataman`,
  `mission_item`, `nav_cmd`, `orb_`, `uORB` and `param_` from appearing in its non-comment text;
* the hold's altitude floor is `max(land_altitude + MIS_LND_ABRT_ALT, current altitude)`, which is the
  expression `MissionBase::do_abort_landing()` itself uses, so the requested hold is the same hold the
  native abort would produce;
* past the flare nothing is issued at all.

The go-around case is the one where the *native* abort is what actually flies: when the landing
controller reports the abort, `Navigator::abort_landing()` sees that status in
`MissionBase::on_active()` and calls `do_abort_landing()`, which rewrites the working item to
`NAV_CMD_LOITER_UNLIMITED`. The policy asks; PX4 does.

## Files

| Path | Role |
|------|------|
| `PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/Phase5LandingFault.h` | The `Phase`, `Action`, `Reason`, `Severity`, `Transition` surfaces and the documented `Inputs`/`Verdict` |
| `PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/Phase5LandingFault.cpp` | The decision, the latch, the retry budget and the operator-facing tokens |
| `PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/LandingAbort.h` / `.cpp` | The go-around decisions the mode manager's command handler makes — whether a `DO_GO_AROUND` aborts a landing, whether the resulting criterion is accepted, announced and carried |
| `PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/CMakeLists.txt` | Added to the `runway_takeoff` library, so a production caller can link it |
| `PX4-Autopilot/msg/Phase5LandingFault.msg` | The operator/logger surface, added to `msg/CMakeLists.txt` and `logger/logged_topics.cpp` |
| `PX4-Autopilot/src/modules/fw_mode_manager/fw_mode_manager_params.c` | `P5G_ABRT_WDOG`, documented as unresolved at 0 |
| `PX4-Autopilot/src/modules/navigator/mission.h` / `mission.cpp` | The only caller: adapts uORB to `Inputs`, acts on the `Verdict`, publishes the status |
| `PX4-Autopilot/test/phase5_landing_fault_snapshot_harness.cpp` / `.py` | Host harness for the policy alone, 36 observations plus 9 `VALUE` counters, 16 tests (the sixteenth pins `LandingAbort.h`'s mirrored constants against the two `.msg` files and checks the module actually calls the unit) |
| `PX4-Autopilot/test/phase5_navigator_landing_binding_harness.cpp` / `.py` | The navigator boundary: the fault scenarios live in the same harness as the geometry binding |

## A defect this sub-goal found and fixed

Five, found in four different ways: the first by the scenarios failing, the second by an adversarial
review of the finished change asking what the checks *could not* have caught, and the last three by
bounded reviews of the reviewer's findings — one in what the fault monitor read, one in what the
transition proof would accept as evidence, and one in what the *plan* path did with a changed flight
identity.

### The latch was cleared by the touchdown

`Phase5LandingFault::evaluate()` opens with the ground branch, and that branch assigned `state = State{}`
unconditionally — so a fault decided in the air was wiped the moment `land_detected.landed` went true.
That contradicts the contract stated on `phase5_landing_fault` itself (`fault` holds "until the flight
it belongs to ends", and it is the *caller* that ends a flight), and it fails in two ways that matter:

* A fault latched while `Flaring` — critical, operator-required, point-of-no-return — returned the
  ground branch's **warning** on touchdown, with `point_of_no_return` dropped and nothing on the topic
  saying the geometry had been lost. The operator's most serious alarm was silently downgraded at the
  instant of touchdown, with no acknowledgement.
* A bounce or a touch-and-go replayed the whole latch with a fresh `kMaxAttempts`, so the bound on
  attempts was per-touchdown rather than per-flight, and a further reposition or go-around could be
  issued that the bound exists to prevent.

The fix keeps the response suppressed and the decision intact: the ground branch's reset is now gated
on `!state.latched`, so a latched state falls through to the reporting below, and command issuance
(both the first attempt and the retry, including its attempt increment) is gated on `airborne`. A
request that was never observed therefore still ages into the takeover alarm rather than being retired
with the roll-out. The gap was invisible because the unit harness only ever exercised *forward* phase
advances — `Airborne → LandActive → Flaring` — and never a step onto the ground with a latch held.

### The session record nothing refreshed

The first run of the fault scenarios reported **no fault at all**, for every branch. The cause was
not in the policy: `Mission::updatePhase5LandingFault()` was reading a session record whose
subscription nothing refreshed on a leg that never advanced.

`MissionBase::on_active()` refreshes the vehicle status and the global position unconditionally, and
the landing status is read directly. The session record had no such caller: its only `update()` was
in `updatePhase5LandingPlan()`, which runs from `setActiveMissionItems()` — the first feasibility
check, and then only when the mission advances to another item. On a held loiter, or on a landing leg
that is not advancing, there is no such cycle, so the subscription reported the record as it stood
when the previous item was reached. That makes the whole post-release policy blind to the exact event
it exists for: an attestation withdrawn in flight, which by definition arrives between item
transitions.

The fix is three lines in `updatePhase5LandingFault()` — `_vehicle_status_sub.update()`,
`_land_detected_sub.update()`, `_phase5_session_record_sub.update()` — with the reasoning recorded
where the code is. It is a production fix, not a harness workaround: the same staleness would have
made the shipped policy inert on any non-advancing leg.

### The hold's coordinate was one cycle old, and the datum was never read

Both found by a later review, and both in the same call: one in what the monitor *read*, one in what
the transition proof *accepted*.

`Mission::on_active()` runs the fault monitor **before** `MissionBase::on_active()` — deliberately, so
the phase and the transition proof read the item the aircraft is *on* rather than the one
`setActiveMissionItems()` is about to hand it. The cost is that the base's refreshes have not happened
yet, and the earlier fix above covered the session record and the two status subscriptions but not
`_global_pos_sub`. That is the one `issuePhase5FaultCommand()` builds the hold out of: `param5`,
`param6` and the `current` term of the altitude floor are all read from it. So a position update that
arrived in the same cycle as the invalidation was invisible, and the command held at the position the
aircraft *was* rather than the one it is — with the operator told the abort is at the current position
when it is not. The fix is the fourth `update()`, and it is inert for the base class: every topic here
is queue 1, the base's `update()` calls discard the return value, and it never calls `.updated()`, so
a second `update()` in the same cycle finds no new generation and leaves `get()` on the newest sample.

Separately, `_phase5_fault_hold_datum_available` was written by `issuePhase5FaultCommand()` and never
read by `phase5FaultTransitionProven()`. It is the flag that says the hold's altitude was computed
from `land + clearance` rather than falling back to the aircraft's own altitude, so the transition
proof could certify a hold whose clearance had never been established — by a loiter that satisfies the
fallback and therefore says nothing about the landing site. The flag is now a conjunct of the HOLD
branch, which leaves the case operator-required. It belongs in the navigator adapter rather than in
`Phase5LandingFault` itself: the policy's `Inputs` are the vehicle's state and this is a fact about
the datum the *command* was built from, which is the adapter's business — and the snapshot suite
forbids the policy's text from reaching into `mission_item` at all.

The third finding is in the same expression: it checked the loiter's type and altitude but never its
**position**, so a setpoint that was already installed satisfied it without proving the requested hold
had been. Both geospatial terms now compare against the datum the command was stored with — not a
fresh read of the subscription, which would put the ordering hazard back in. See the HOLD bullet
above for what each term is for and how the tolerance is sized.

### The flight identity that moved in the air was answered by rebuilding the plan

`Mission::updatePhase5LandingPlan()` dropped the accepted plan whenever the flight identity changed —
`record.armed_session_id` or `_mission.mission_id` — and, in the same call, cleared
`_phase5_accepted_ever` and the whole fault state before re-deriving. The derivation restates the
identity it derives *for* (`_phase5_plan_armed_session_id`, `_phase5_plan_mission_id` and the boot
nonce), so the loss that had just been seen was reported as restored before anything could act on it:
the fault path compares the record against exactly those fields, finds them equal again, and never
latches its `SESSION_MISMATCH` cause. `_phase5_accepted_ever` was back to `true` on the same cycle's
derivation as well, so the "there was a validated geometry to lose" latch that the policy's most
serious branch reads was never down for longer than one call. In an active flight the loss of a
safety-critical identity could therefore not produce the Hold or the go-around the branch exists for;
the plan was simply rebuilt from the new record.

**On the ground that reset is required**, which is why the unconditional form looked right. The release gate
(`FixedWingModeManager::phase5_ground_release_blocked()`) holds the takeoff roll until a *fresh*
verdict for the *current* identity has been published — a plan carried over from the previous session
would release an aircraft onto a geometry nothing vouches for. **In the air it is the failure this
sub-goal exists to prevent**: the identity is safety-critical there, deriving the plan again replaces
the accepted geometry with one the operator never saw (the competing airborne setpoint the constraints
forbid), and restating the identity is what makes the loss stop being reported.

The reset is now conditional on where the aircraft is, with the identity left in the exact form the
finding names — the same 2-tuple, compared against the same two fields, so "a different flight" is not
quietly redefined:

```c++
if (_phase5_plan_locked
    && (!enabled
	|| (identity_changed && on_ground))) {
```

Off the ground the lock, the geometry, `accepted_ever` and the fault state are all kept, the published
provenance still names the flight it was derived for, and the policy answers the mismatch exactly as it
answers a withdrawn attestation: `Hold` while airborne, go-around on the LAND leg. The `!enabled` term
stays unconditional because an opt-in that has been cleared puts the policy out of scope altogether.

`on_ground` is read from `_land_detected_sub` — the subscription `phase5LandingPhase()` reads to
separate `Phase::OnGround`, the one the policy's own ground branch turns on, and the one the release
gate's authority window uses. Plan path, policy and gate therefore agree by construction rather than by
three separate judgements, and the refresh happens here for the ordering reason recorded with the other
four: on the active path the base class's `update()` runs at the end of `Mission::on_active()`, so an
unrefreshed read would decide today's branch on the previous cycle's sample.

One alternative discriminator was implemented and then dropped, for a reason worth keeping: *"on the
approved chain, or a fault has already latched"* adds nothing here, because this fork never enters
`NAVIGATION_STATE_AUTO_LAND`. A mission landing keeps `nav_state = AUTO_MISSION` — which is precisely
why `phase5InApprovedChain()` is true on the LAND leg and why the existing go-around scenario works —
so the chain term would not have excluded the post-touchdown rollout either, and the guard would have
been complexity with no protection behind it.

Three scenarios carry the behaviour, two in the air and one on the ground:

* `fault_identity_airborne` — the session record is re-identified with a new `armed_session_id` under a
  locked plan. `accepted_before_the_loss` asserts the flight really was released on a validated
  geometry first (so "the fault is reported" cannot be satisfied by a run that never got that far),
  then the window's first **faulting** verdict is asserted to request a Hold in the `Airborne` phase
  and the verdict at the end of the window to name the session cause with the plan unusable and a
  reposition published — while the accepted WGS84 targets are bit-identical to the ones the operator
  accepted and the published target still names the flight it was derived for. That last check is the
  one that discriminates this from the old behaviour: the mutant that restores the unconditional reset
  fails on the *reporting* and on the provenance, not merely on some downstream action.
* `fault_identity_mission` — the same flight with the identity moved the other way, by re-uploading the
  mission with a different `mission_id`. It is answered identically, and it is a separate run because
  the two fields reach the fault path by different routes: the session record is refreshed by the fault
  path itself at the top of its call, while the mission topic is consumed by `MissionBase::on_active()`
  at the *end* of the cycle, so the mission-ID change is answered one cycle later than the session one.
  The scenario reads the first faulting verdict rather than the first verdict for that reason, and the
  latency is recorded where the loop is.
* `fault_identity_ground` — the control, and the reason "never reset" is not a passing strategy. On the
  ground, with the same change of session, the plan *is* re-derived for the new identity (valid, locked,
  naming the new session), the flight stays usable, no fault is raised and nothing is commanded. A
  proposal that simply removed the reset would pass both in-flight scenarios and fail this one.

## Origin refresh: what is locked, what is reprojected, and why they are not the same thing

The binding text says that *on a harmless local-origin refresh* the accepted targets are
**reprojected and the flight continues**. Both halves of that are in the implementation, and they act
on two different quantities. Getting them the same way round is the whole of the requirement, so it is
spelled out here.

**The accepted targets are held in WGS84** (`land_latitude_deg`, `tangent_latitude_deg`,
`loiter_center_latitude_deg` on `LandingGeometry::Result`) and injected into the mission items in
WGS84, so they are frame-independent to begin with, and the plan lock (`_phase5_plan_locked`)
prevents re-derivation at all. A refresh does not move them, and `scenario_fault_origin_refresh`
asserts exactly that: `refresh_locks_the_accepted_wgs84_targets`, bit-identical across the refresh.
Re-deriving from the refreshed local captures is the thing *not* done, deliberately: it would let an
estimator reset move a target the operator accepted, producing a geometry nobody is vouching for,
during the flight.

**The published local pair is a statement in a frame**, and the frame moved.
`phase5_landing_target` carries `tangent_north_m` / `loiter_center_north_m` / `land_north_m` and their
east counterparts, and before this change those were the derivation's own `*_local` coordinates —
correct only while the frame they were derived in is the frame the vehicle is in. After a refresh they
named a different place, under a field that said nothing about which frame it was in. The published
pair is now the accepted targets reprojected into the refreshed origin, by
`Phase5LandingPlan::publishedLocalTargets()`, and the message reports which frame it is in:

| `local_frame` | Meaning |
|---------------|---------|
| `LOCAL_FRAME_CAPTURED` (0) | No refresh reported. The pairs are the derivation's own, in the captured origin. |
| `LOCAL_FRAME_REFRESHED` (1) | A refresh was reported. The pairs are the accepted WGS84 targets projected into `refreshed_origin`. |
| `LOCAL_FRAME_UNAVAILABLE` (2) | A refresh was reported and its origin could not be projected with. All six values are NaN. This is not "no refresh", and a consumer must not fall back to another frame. |

`origin_refresh_count` is carried alongside so the frame token can be read against the refresh that
produced it. The asymmetry with the inputs above is deliberate and is the substance of the fix: an
**input** has to be self-consistent, so the derivation is fed the captured pair with the captured
origin; an **output** has to name the point the vehicle is flying to, so the published pair is the
accepted target expressed in the current frame. `publishedLocalTargets()` is a projection of the
accepted targets — never a re-derivation, and never the record's refreshed *capture* pairs, which are
a different pair of points.

Reprojecting correctly was not sufficient, and the first run of the new checks is what showed it:
`refresh_reports_the_refreshed_frame`, `refresh_reprojects_the_published_targets` and
`refresh_moves_the_published_local_pair` all failed with the frame token still `CAPTURED` and a shift
of exactly zero. The reprojection code was right and never ran. `updatePhase5LandingPlan()` — and with
it the publish at its end — had only two entry points: `on_inactive()`, which covers the ground phase,
and `setActiveMissionItems()`, which runs on an item transition. A leg that is not advancing has
neither, and an estimator origin refresh arrives *between* item transitions by definition, so the
published pair stayed frozen at the frame of the last transition. `Mission::on_active()` now calls
`updatePhase5LandingPlan()` at the top of every active cycle. On the locked path that call mutates no
plan state — the lock means the derivation body does not run — so the only effect is that the
published targets are expressed in this cycle's frame. This is the same class of defect as the stale
subscription noted above, found the same way, and fixed in the same place: the publish has to run on
the cycles the event can arrive in, not on the cycles that happen to change something.

The harness models the refresh the way the record does — captures untouched, origin and refresh count
reported, captures reprojected for faithfulness — so the checks can tell those two mistakes apart, and
`refresh_moves_the_published_local_pair` is what keeps `refresh_reprojects_the_published_targets` from
being satisfiable by republishing the old numbers under the new token.

## The go-around chain, producer half included

The LAND-leg branch emits `VEHICLE_CMD_DO_GO_AROUND`; the navigator turns an abort criterion into
`NAV_CMD_LOITER_UNLIMITED`. The step between them — the command becoming that criterion — is
`FixedWingModeManager::vehicle_command_poll()`'s, and a test that publishes the criterion itself
cannot establish it. Two changes close that:

* The decision is extracted into `runwaytakeoff::LandingAbort` (`goAroundAbortsLanding`, `accepted`,
  `announced`, `carried`), and **the module now calls these functions**. It is extraction rather than
  redescription: the code under test and the code in flight are the same code.
* `scenario_manager_go_around` runs the whole mode manager. A `VEHICLE_CMD_DO_GO_AROUND` is published
  the way the policy publishes it, `Run()` is PX4's own handler, and the criterion is read off
  `position_controller_landing_status` — the topic the navigator subscribes to — together with the
  event the operator is shown. The control is the cycle before the command, which publishes no abort,
  and the same command one setpoint earlier, which must leave no abort standing.

`scenario_fault_go_around`'s confirming half now derives the criterion from that same production
decision, applied to the command it read back off the transport and to the navigator's live flight
state, instead of asserting `ABORTED_BY_OPERATOR`; a decision that stopped honouring the command would
leave the status at `NOT_ABORTED` and the confirmation checks would fail. What remains the harness's on
that path is the hop from the criterion onto the topic, because running the mode manager there would
republish the session record the scenario faults on. `scenario_manager_go_around` is that hop.

The mirrored constants in `LandingAbort.h` (`ABORTED_BY_OPERATOR`, `UNKNOWN_ABORT_CRITERION`,
`NOT_ABORTED`, `SETPOINT_TYPE_LAND`) are pinned against `msg/PositionControllerLandingStatus.msg` and
`msg/PositionSetpoint.msg` by `phase5_landing_fault_snapshot_test.py`, so a renumbered constant fails
there rather than silently changing what "aborted" means.

### What was falsified, rather than asserted

A claim that a test would catch a regression is worth what a mutation says it is worth, so two were
run against this tree and then reverted (the tree is byte-identical to the state the evidence below
was produced from, and a full green run is what proves no mutant survived). Their totals read `1551`
rather than the `1698` of the section below because they predate the hold scenarios and the identity
scenarios added after them; both figures carry zero failures on the pristine tree, which is the number
that matters. A total below is the total the tree had when that mutant was run, not a count of the
suite's coverage:

* **The handler simply never aborts** — the `goAroundAbortsLanding` guard in `vehicle_command_poll()`
  shorted to `if (false && ...)`. The harness reports `SUMMARY checks=1551 failures=2`: exactly
  `manager_go_around_aborts_the_landing FAIL read=1 abort_status=0` and
  `manager_go_around_announces_the_operator_abort FAIL`, with the other 1549 checks still passing, so
  the mutation is contained to the hop it falsifies. `read=1` in the first line is the part that
  matters: the landing controller *did* publish a status that cycle, so the check discriminates on the
  value and cannot pass merely because something appeared on the topic — the same distinction this
  document draws everywhere else between a topic being present and a transition having happened.
* **The setpoint-type term dropped** from `goAroundAbortsLanding`. `SUMMARY checks=1551 failures=2`
  again, this time `fault_go_around_go_around_at_a_loiter_is_not_an_abort` and
  `fault_go_around_confirmed_go_around_at_a_loiter_is_not_an_abort` — the same scenario's two runs, so
  the term is load-bearing exactly where it is claimed to be and nowhere else. This is also the
  mutation that showed the *manager-level* loiter check to be a smoke control rather than a
  discriminator: it survived this mutant, which is why it is named and described as one above instead
  of being counted as the control the term needs.

The negative side was checked the same way and in the other direction: on the pristine tree the
pre-command cycle really does publish `NOT_ABORTED` (`read=1 abort_status=0`), so
`manager_go_around_without_the_command_no_abort` is not passing by silence.

The three fixes above were falsified the same way, one at a time, each reverted and byte-compared
against its backup before the next was applied — sequentially on purpose, because two agents mutating
the same files at once can clobber each other's revert. Each mutation is the *minimal* removal of one
fix, so what fails names the property that fix carries and nothing else. The identity fix at the end
took two mutants rather than one, because what carries it is a *position* rather than a term: both
sides of the ground boundary had to be shown to fail, so each side was removed in turn.

* **G004-1, the global-position refresh removed** — `SUMMARY checks=1621 failures=4`, with
  `fault_hold_current_position_reposition_holds_at_the_current_position
  FAIL commanded=(-597.576,100.000) vehicle=(-567.576,100.000) to_vehicle=30.000 to_previous=0.000`.
  `to_previous=0.000` is the finding stated numerically: the command's coordinate is *exactly* the
  pre-move position, because that is the sample the previous cycle left in the subscription. The other
  two are `fault_hold_wrong_position_the_datum_and_the_setpoint_are_separated` and the two negative
  checks behind it, and that is worth recording rather than tidying away: the wrong-position scenario
  also moves the vehicle and faults it in one cycle, so on this mutant its datum collapses onto the
  setpoint and it stops being a discriminating run. The two fixes are coupled, and the shape of the
  failure set is what shows it.
* **G004-2, the datum-available guard removed** — `SUMMARY checks=1621 failures=2`, both
  `fault_hold_no_datum_no_clearance_is_not_confirmed FAIL transition=confirmed` and
  `..._stays_operator_required FAIL reason=mitigation_confirmed operator=0`. The verdict confirms a
  hold whose clearance could not be established, which is the finding's failure mode exactly.
* **G004-3, the position conjuncts removed** — `SUMMARY checks=1621 failures=2`, both
  `fault_hold_wrong_position_a_loiter_elsewhere_is_not_confirmed FAIL transition=confirmed` and
  `..._stays_operator_required FAIL reason=mitigation_confirmed operator=0`. What makes that a
  measurement rather than an accident is the two controls that still **pass** on the mutant:
  `every_other_term_holds PASS type=2 alt=588.000 hold_alt=518.000` and
  `the_datum_and_the_setpoint_are_separated PASS separation=60.000`. Every other term of the proof
  holds and the two places are 60 m apart, so the position comparison is the only thing that was
  standing between this run and a confirmed transition.

The two mutants that hold the boundary, one per side:

* **G004-SESSION-MISMATCH-A, the reset put back the way it was** — the pre-fix condition,
  `identity_changed` with no ground term: `SUMMARY checks=1698 failures=14`, all fourteen inside the two
  in-flight scenarios, seven each. On the airborne one, `..._fault_is_reported FAIL fault=0`,
  `..._cause_is_the_mismatch FAIL cause=none`, `..._action_is_request_hold FAIL action=`,
  `..._phase_is_airborne FAIL phase=`, `..._usable_now_is_false FAIL usable_now=1`,
  `..._reposition_is_published FAIL commanded=0` and `..._the_target_still_names_the_flight FAIL
  session=43/42 mission=1/1`; the mission-ID twin fails the same seven. Two of those are the finding
  stated numerically. `fault=0` with an empty `action=` is the whole of it — the loss of a
  safety-critical identity produces no fault, and so no Hold and no go-around — and `session=43/42` is
  the competing setpoint: the published target names the *new* identity, an armed session the aircraft
  never flew, which is what the release gate and the operator read as provenance. The ground control
  still **passes** on this mutant, and that is correct rather than lucky: unconditional-on-the-ground is
  what that branch wants — which is why the second mutant, and not this one, is the control's control.
* **G004-SESSION-MISMATCH-B, the reset removed entirely** — the condition shorted to
  `(!enabled || (false))`: `SUMMARY checks=1698 failures=3`, all three in `fault_identity_ground` —
  `..._the_plan_is_derived_for_the_new_identity FAIL before=42 after=42 new=43`,
  `..._the_flight_stays_usable FAIL usable_now=0 accepted_ever=1` and
  `..._no_fault_from_the_new_identity FAIL fault=1`. The first line is the ground truth of the scenario:
  the plan still names session 42, so the aircraft would be released onto the geometry of a session it
  is not in. The third is what that costs — the policy reports the mismatch on the ground, where it is
  the release inhibit, so a "never reset" navigator answers a legitimately new session with a geometry
  loss that did not happen and leaves the roll held on an identity nothing will clear. A proposal that
  simply deleted the reset would pass both in-flight scenarios and fail exactly here.

One mutation **survived**, and it is recorded here for the same reason the two above are:
`FixedWingModeManager.cpp:140` passes the live `_pos_sp_triplet.current.type` to
`goAroundAbortsLanding`, and replacing that argument with the constant `SETPOINT_TYPE_LAND` — a
handler that aborts a landing no matter which setpoint the vehicle is actually flying — still gives
`SUMMARY checks=1551 failures=0`. So the property "a go-around at a loiter must not abort" is
established for the *function* and not for the handler's own argument wiring; no check discriminates
the latter. This does not weaken either finding (G004-2 asks that a DO_GO_AROUND produce the abort
status and the loiter, both of which are demonstrated), and the wiring is one line whose correct value
is visible at the call site, but "a mutant survived" is the honest form of the claim and a stronger
form would be false.

## Verification

Run from the repository root, on project HEAD `3fa2d9e82100cd49e5d5db4fdf486d654f532761` and PX4 HEAD
`d2da5c6aff70c98deca17329032f42747dd1a791`:

```
cwd:  /home/raychill/FixedWing_Vision_Landing
argv: python3 scripts/verify_phase5.py --evidence-dir outputs/phase5_g004_evidence/gate
exit: 0
```

Retained in `outputs/phase5_g004_evidence/`:

| File | What it is |
|------|------------|
| `invocation.txt` | The actual cwd, argv, UTC date, interpreter and compiler versions, both HEADs, and the SHA-256 of the gate script, the report and the raw harness output |
| `verify_phase5.{stdout,stderr,exit}` | The gate's raw streams and exit code |
| `gate/report.json` | `aggregate_acceptance = {"accepted": true, "reasons": []}`, SHA-256 `3e3c9e6600b93a654d06dadc6a93d7b092f77e07dcdb39d435889bd6ccbf27f9` |
| `gate/*.{stdout,stderr}.bin` | Per-entrypoint raw streams, each with its SHA-256 recorded in the report |
| `binding_harness.stdout.txt` | The host harness built and run directly: all 1698 `CHECK` lines, SHA-256 `e7d10d4ef17d174285e3ad5aee7f409a80803183f30ad3237188307c25f83a27` |
| `navigator_binding.stdout.txt` | `python3 -m unittest phase5_navigator_landing_binding_test -v`, `Ran 55 tests ... OK`, SHA-256 `76381bb630afade5d8e311261470326066c888d2e31b686f9d04cedb2a2b53a7` |
| `fault_snapshot.stdout.txt` | `python3 -m unittest phase5_landing_fault_snapshot_test -v`, `Ran 16 tests ... OK`, SHA-256 `e3b13ef064f80f12af87c8992aaa701fcb1db3367a9306ab535d6758db5d1da2` |

Only one of these five is reproducible byte-for-byte, which is worth stating so that a mismatch on
re-run is not read as drift. The harness output is: the same tree produced `e7d10d4e…` on consecutive
full runs. The other four are not — the two `unittest -v` dumps because the verbose banner carries a
wall-clock duration, and the two reports because they carry `generated_at_utc`. What is reproducible
in all five is the content being hashed: 1698 `CHECK` lines with zero failures, `Ran 55 ... OK`,
`Ran 16 ... OK`, and `accepted: true`.

That harness run is also the tree's cleanliness proof for the mutation work above. It rebuilds every
production translation unit the suite links on every call — the build is deliberately uncached, and
each run gets its own temporary build directory, so a mutant's substituted translation unit cannot
reach another run's binary — so "the rebuild's output is byte-identical to the retained artifact" is a
statement about all of them at once, which a per-file `cmp` against each backup is not. It was run
again after the last revert and matched `e7d10d4e…` exactly. The two identity mutants, which were
substituted by path rather than by editing the tree, are held to the same standard from the other side:
each differs from the file in the tree by exactly its one-line mutation (`diff` reports one line, line
846), and they differ from each other by exactly that line, so the file the harness compiled is provably
the unmutated one and not a revert that missed.

The same gate was then run a second time without `--evidence-dir`, on the same tree, so the fixed-path
report the G001 gate has always produced is also current: `outputs/verify_phase5/report.json`,
`accepted: true`, SHA-256 `7b6582f22067e854845082ce96bae0209a80b147b72102bdffe5e9e37a9215dd`.

The six Phase 5 modules the gate discovers, all passing:

| Module | Tests |
|--------|-------|
| `phase5_landing_fault_snapshot_test` | 16 |
| `phase5_landing_geometry_native_conformance_test` | 20 |
| `phase5_landing_geometry_snapshot_test` | 12 |
| `phase5_mission_overlay_snapshot_test` | 10 |
| `phase5_navigator_landing_binding_test` | 55 |
| `phase5_session_record_snapshot_test` | 16 |

Of the nine entrypoints, eight exit 0. The exception is the Phase 3 kickoff baseline
(`px4_phase3_ground_alignment_state`), which exits 1 — see the waiver section below.

### The navigator boundary

The G004 scenarios were added to the existing binding harness rather than to a new one, because the
fault branches need everything that harness already builds: the production navigator, the real
`NavigatorMode::run(bool)` entry point, the derived plan, a mission on the land leg. This was run
directly as well as through the gate:

```
cd /home/raychill/FixedWing_Vision_Landing/PX4-Autopilot/test
/usr/bin/python3 -m unittest phase5_navigator_landing_binding_test -v
```

`Ran 55 tests ... OK`. The harness itself emits **1698 `CHECK` lines, 0 failures, 0 duplicate names**
(the suite refuses duplicates, so a failure line always identifies the scenario that produced it).
Raw output is retained as `outputs/phase5_g004_evidence/binding_harness.stdout.txt`.

Sixteen `fault_*` flights plus the manager scenario make the seventeen rows below — `fault_out_of_scope`
covers the refused and the opt-out case in a single row — each a flight rather than an assertion about
source text:

| Scenario | Claim |
|----------|-------|
| `fault_ground` | The release is inhibited, the cause is the session, the severity is a warning, the operator is not required, and **no command at all** is published (topic *and* the policy's own count). |
| `fault_hold_unconfirmed` | Airborne before LAND: a native reposition at the `max(land + clearance, current)` floor, targets untouched, and — with no measured bound — `unresolved_watchdog`, operator-required, never `confirmed`, and no retry (`attempts <= 1`, which is "no second attempt"; the equality with one comes from the command actually having been published, asserted alongside). |
| `fault_hold_confirmed` | The same flight with the acknowledgement and the mode published: `confirmed`, `mitigation_confirmed`, operator requirement dropped, one command total. |
| `fault_hold_high` | The same request flown from above `land + clearance`: the hold's floor is the aircraft's own altitude, and the clearance term alone would have put it below the aircraft — the only run in which the vehicle term of the `max()` decides. |
| `fault_hold_current_position` | The vehicle is moved 30 m and faulted **in the same cycle**: the reposition's coordinate is the moved position, and the distance from it to the position the subscription held before the move is reported alongside. This is the run the ordering fix exists for; while the subscription was refreshed after the fault was evaluated, the command was built from the previous cycle's sample and the check reports `to_previous=0.000`. |
| `fault_hold_no_datum` | The LAND item's altitude is unreadable (rewritten as NaN through the cache), so the clearance cannot be established: the hold still goes out — at the vehicle's own altitude, which is the documented fallback — but the transition is not confirmable, and once the acknowledgement and the loiter mode arrive it is still not `confirmed` and still operator-required. |
| `fault_hold_wrong_position` | The vehicle is 60 m off the loiter centre, so the navigator's own loiter satisfies every term of the proof except the new one: the hold's request is published, the datum and the installed setpoint are separated by more than the 5 m tolerance, and the type and altitude terms both hold — the adversarial control that shows the position term is what rejects it, not an incidentally broken neighbour. |
| `fault_go_around` | On the LAND leg before the flare, not flaring: the go-around is published, **no reposition is published at all**, it is *not* reported as confirmed, and it is not the point of no return. |
| `fault_go_around_confirmed` | The criterion is derived from the production decision — the command read off the transport, the navigator's live flight state — and the navigator's own `do_abort_landing()` replaces the LAND item: `confirmed`, the item is `NAV_CMD_LOITER_UNLIMITED`, the active setpoint is that loiter, and the *stored* item still carries `NAV_CMD_LAND`. |
| `fault_flare` | Past the flare: the native landing is kept, nothing is commanded, severity is critical, the operator is required, and the reason names the point of no return. |
| `fault_out_of_scope` / `..._disabled` | A refused plan never faults and is never commanded, over six cycles that keep running the ended mission on the same mode object that drove the refusal, so the refusal path keeps sole ownership of that case; with the opt-in off the policy is out of scope entirely. |
| `fault_origin_refresh` | A local-origin refresh does not fault, does not command, keeps the flight usable, and does not move the accepted targets — while the published local pair, which is a statement in a frame, is reprojected into the refreshed origin and reports the frame it is in. |
| `fault_identity_airborne` | The session record is re-identified under a locked plan, in the air: the flight was released on a validated geometry first, the window's first faulting verdict requests a Hold in the `Airborne` phase, the verdict at the end names the session cause with the plan unusable and a reposition published — while the accepted WGS84 targets are bit-identical to the ones accepted and the published target still names the flight it was derived for. |
| `fault_identity_mission` | The same loss through the other field, by re-uploading the mission with a different `mission_id`: answered identically, and answered one cycle later, because the mission topic is consumed at the end of the cycle while the session record is refreshed by the fault path itself at the top of its call. |
| `fault_identity_ground` | The control on the other side of the boundary, and the run that stops "never reset" from passing: on the ground the same change of session *is* a new flight — the plan is re-derived for it, valid and locked and naming the new session, the flight stays usable, and nothing is faulted or commanded. |
| `manager_go_around` | The whole mode manager, driven through `Run()`: the policy's `VEHICLE_CMD_DO_GO_AROUND` on the LAND leg produces `ABORTED_BY_OPERATOR` on `position_controller_landing_status` and the operator event; the cycle before the command publishes no abort, and the same command at a loiter leaves no abort standing (a smoke control: an abort accepted there is erased inside the same `Run()`). |
| `fault_watchdog` | With a synthetic 50 ms bound: the attempt expires and retries, the attempts are bounded at two, the expiry escalates to critical, is reported as a timeout, requires the operator, and **does not claim the descent was prevented**. |

The `fault_go_around_confirmed` run is worth singling out, with a precise account of which half is
which. The confirmation rule waits for *two* things — the landing-abort status and the indefinite
loiter. The status is no longer asserted: it is derived, through the production function
`FixedWingModeManager::vehicle_command_poll()` calls, from the command this run read back off the
transport and from the navigator's own flight state, and a decision that stopped honouring the command
would leave it at `NOT_ABORTED` and fail the confirmations below it. The loiter is produced by the
navigator's own `do_abort_landing()`, which is the transition the verdict reads. What is the harness's
on this path is the hop from that criterion onto `position_controller_landing_status`, because running
the mode manager inside this scenario would republish the session record the scenario faults on.
`scenario_manager_go_around` is that hop, executed through `Run()` with the real handler.

### The waiver, and what it is not

The G001 waiver is applied to **exactly three** fingerprinted Phase 3 static failures in
`px4_phase3_ground_alignment_state`: `test_front_contact_plane_matches_the_measured_rear_contact_depth`,
`test_front_steer_mapping_preserves_the_verified_phase3_sign`, and
`test_phase4_passive_trace_is_built_and_sdf_is_synchronized`. The raw runner exit code is preserved
and stays non-zero, and the three remain visible as waived failures in the report. No other entrypoint
is waiver-eligible, and the continuing-waiver fingerprint matched, so nothing was classified as drift.

## Adversarial controls

These are the checks that would catch a plausible regression rather than a typo:

* **A command is not a transition.** `fault_hold_unconfirmed` asserts non-confirmation *and* the
  unconfirmed reason (`unresolved_watchdog`, still operator-required), so a policy that confirmed on
  publication would fail it; `fault_hold_confirmed` and `fault_go_around_confirmed` assert
  confirmation, so a policy that never confirmed would fail those. Neither side can pass by being
  uniformly pessimistic or uniformly optimistic. On the go-around side only non-confirmation is
  asserted — there is no measured bound for that leg, so no reason token is claimed for it — and this
  is stated rather than implied, because "asserts the reasons" would be true of the hold pair and
  false of the go-around pair.
* **The command handler is executed, not restated.** `go_around_is_a_command_px4_aborts_on` derives
  its expectation from `runwaytakeoff::LandingAbort::goAroundAbortsLanding` — the function
  `vehicle_command_poll()` calls — applied to the command *read back off the transport* and to the
  navigator's live flight state, and it requires the current setpoint to be a LAND. A handler that
  stopped honouring the command leaves the status at `NOT_ABORTED` and fails every confirmation above
  it. `scenario_manager_go_around` closes the remaining hop by running `Run()` for real, and its two
  controls are the ones that make the positive check mean something: the cycle *before* the command
  publishes no abort (so an abort the landing controller produced on its own would not read as the
  command's doing), and the same command one setpoint earlier leaves no abort standing. That second
  control is weaker than it looks and is labelled at its own strength rather than the strength that
  would be convenient: an abort accepted on the loiter cycle is erased inside the same `Run()` — by
  `control_auto_loiter`'s "aborted landing complete" branch — before the harness can read the topic,
  and the operator event does not recover it either, because the abort bit is still set from the LAND
  cycle above so `LandingAbort::announced()` is false for a re-abort. It is a smoke control. The
  setpoint-type term of the precondition is held by `scenario_fault_go_around`'s direct call to
  `goAroundAbortsLanding`, which a mutation that drops that term does fail — for the function. The
  handler's own wiring of that argument is held by nothing, which is the survivor recorded under
  "What was falsified" below.
* **A published frame token is a claim about the numbers beside it.** `refresh_starts_in_the_captured_frame`
  requires the pre-refresh target to be valid and `CAPTURED`, so `REFRESHED` is a transition rather
  than a constant; `refresh_moves_the_published_local_pair` requires the pair to have moved more than
  a metre, so `refresh_reprojects_the_published_targets` cannot be satisfied by republishing the old
  numbers under the new token. Together with `refresh_locks_the_accepted_wgs84_targets`, the three
  separate "the targets moved", "the targets stayed and the pair moved", and "nothing happened at
  all".
* **The commands are attributable to the fault.** `fault_origin_refresh` is the control the loiter-leg
  branch needs: it flies the *same* driven flight to the *same* loiter leg and asserts that no command
  is published and no fault is raised, differing only in that the record is refreshed rather than
  withdrawn. Without it, "a reposition was published" would be consistent with a navigator that
  publishes one on every loiter leg. It is a control for that branch only: the LAND-leg branch has no
  equivalent, so "no reposition was published" there rests on the transport read rather than on a
  paired control run.
* **The hold is not a descent, and the floor is the whole expression.** `reposition_holds_at_a_floor_not_below_the_vehicle`
  asserts the commanded `param7` equals `max(land + clearance, current)` within tolerance, not merely
  that it is above the aircraft: on the loiter leg the clearance term is the larger one, so the weaker
  form is satisfied by the clearance alone and cannot tell a policy that dropped the vehicle's
  altitude from one that kept it. `fault_hold_high` is the run that separates them — the aircraft is
  placed above `land + clearance` before the fault fires, so the vehicle term decides, and the check
  asserts both that the floor is at the aircraft and that the clearance alone would have been below
  it.
* **A latch is not cleared by the touchdown.** `fault_latch_survives_the_touchdown_of_the_flight_it_belongs_to`
  takes a `Flaring` fault through a landing and asserts the critical, operator-required,
  point-of-no-return verdict survives it; `fault_touchdown_ends_the_response_without_refilling_the_attempt_budget`
  asserts the response does not — nothing is commanded from the ground and the second attempt is not
  spent. The two are asserted together because either alone is satisfiable by the wrong behaviour:
  keeping the latch while still commanding, or suppressing the command by dropping the latch.
* **A lost identity is not a new flight, and a new flight is not a lost identity.** The three
  `fault_identity_*` scenarios are one control set with opposite expectations: the same identity change
  is flown in the air twice, once through each of the two fields, and once on the ground. The in-flight
  pair asserts the fault, the Hold and the phase *and* that the accepted WGS84 targets did not move and
  the published provenance still names the flight the plan was derived for, so a policy that faulted
  while re-deriving the plan anyway would fail on the provenance; the ground run asserts the
  re-derivation, so a policy that never reset would pass the airborne pair and fail there. Each
  mutation above fails on one side only — fourteen checks in the air, three on the ground — which is
  what makes this a boundary rather than a preference.
* **Nothing is claimed past the flare.** `fault_flare_no_abort_is_commanded_past_the_flare` is a
  negative observation over the whole window, and the point-of-no-return reason is asserted to be the
  reason — a generic critical fault would fail it.
* **The refusal path cannot be hijacked.** A refused plan is asserted to have *actually refused*
  before "never faults" is asserted, so the second cannot be satisfied by a run that never got far
  enough to fault.
* **The blast radius is structural.** The policy's non-comment text may not name `dataman`,
  `mission_item`, `nav_cmd`, `orb_`, `uORB` or `param_`, and its include set is pinned, which is how
  "do not rewrite or reupload the QGC Mission in flight" is held true by construction.
* **The bound cannot silently acquire a value.** `test_the_watchdog_bound_ships_unresolved_and_this_suite_says_so`
  asserts `P5G_ABRT_WDOG == 0.0`; the snapshot suite asserts the same and pins the documentation that
  explains it. A number appearing there fails both suites and is the prompt to cite its measurement.

## Open, and not claimed here

1. **`P5G_ABRT_WDOG` remains unresolved (0).** No developmental SITL measurement of PX4's landing-abort
   transition latency on this airframe exists. The expiry *path* is exercised with a synthetic bound;
   the shipped default is unmeasured, and the operator-facing verdict says so.
2. **No SITL or real-aircraft acceptance is claimed.** Every result above is host-side. The fault
   branches have not been flown, and the manual SITL gate is separate and operator-owned.
3. **The ground-branch inhibit is the release gate's, not this policy's.** `ACTION_INHIBIT_RELEASE` is
   reported on `phase5_landing_fault` as the operator alarm for a condition the *plan* gate holds; the
   mode manager reads the plan, not this topic. The hold itself is covered by the `manager_release_*`
   checks in the binding suite. The two are consistent — both are driven by the same lost session —
   but they are two mechanisms, not one.
4. **The `*_north_m` / `*_east_m` local diagnostics on `phase5_landing_target` have no production
   consumer.** That is what makes the origin-refresh argument above hold today; it is not enforced by
   a test.
5. **An identity change by boot nonce alone does not re-derive the plan.** The plan path's
   `identity_changed` is the 2-tuple the finding names — the armed session and the uploaded mission —
   while the fault path's `session_matches`, and the release gate's provenance comparison, also
   compare `px4_boot_nonce`. A record whose only move is the nonce is therefore one the plan path does
   not act on. In the air that is harmless: the policy still reports the mismatch and holds, which is
   the safety-critical direction and is not affected by this. On the ground it is a wedge rather than a
   hazard — the plan keeps naming the old nonce, the gate's provenance match stays false, and the roll
   stays held on an identity that cannot become current. It is pre-existing, it is fail-closed, and it
   is only reachable if the session record's nonce can move while the navigator keeps running (a PX4
   restart takes the navigator's own memory with it, so the plan is unlocked from the start in that
   case). Widening `identity_changed` to a 3-tuple is a scope change with its own test surface, so this
   fix deliberately left the comparison in the exact form the finding names and records the gap here.
6. **The identity change is observed but not acted on across the rollout.** The detector is the
   discriminator, so the window in which a changed identity is preserved rather than reset runs from
   weight-on-wheels to disarm, not from takeoff to touchdown. That is deliberate — there is no next
   attempt to set up until the aircraft is on the ground and the operator begins one, so nothing is lost
   by waiting, and the change is answered when the next release is prepared, which is when it matters.
   The other direction is why the same detector is safe on the takeoff roll: PX4's fixed-wing detector
   reports `landed` until the runway-takeoff state passes CLIMBOUT, so the roll is not a false-airborne
   window in which the reset would be withheld.
7. **The latched fault reaches the topic one cycle after a mission-ID change.** The session record is
   refreshed by the fault path itself at the top of its call, but the mission topic is consumed by
   `MissionBase::on_active()` at the *end* of the cycle, so when the identity moves through the upload
   rather than through the session record, the new `mission_id` is compared one cycle later than the
   record's fields would be. During that cycle the previously published verdict stands — a single cycle
   of an unchanged topic, not an unbounded window — and the scenario reads the first *faulting* verdict
   for that reason. It is recorded because it is a latency in the fault's own path to the topic rather
   than something the checks would otherwise reveal.

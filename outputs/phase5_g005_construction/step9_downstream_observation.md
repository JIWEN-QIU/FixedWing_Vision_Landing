# Step 9 — the downstream PX4 side, observed in execution

**Question.** The ROS-side transport matrix (step 8) has three measured outcome classes. For each of
them, and separately for a cycle with *no* frame at all, what does the PX4 side actually observe in
execution — the ownership claim, the lease, the freshness refusal, the expiry, and the OWED
obligation's lifecycle — and is each of those observed by an existing facility, or only asserted as
source text?

**Answer in one line.** Five of the seven boundaries are driven by an existing facility and are
reported below with the raw line that shows it. Two are not: the consumer lease expiry at
`FixedwingAttitudeControl.cpp:332` and the freshness refusal at `:357` were covered by **source text
only** (`test/phase5_reserved_vision_production_test.py` reads the function body and asserts the
order of the checks with `index()`/`count()`). Those two were executed for this step by a new
test-only driver, listed and hashed in §5.

All paths below are absolute. Logs live in
`/home/raychill/FixedWing_Vision_Landing/outputs/phase5_g005_construction/step9_logs/`.

---

## 0. The classes, restated as the PX4 side sees them

The step-8 matrix re-run (21 tests, `exit_code=0`,
`step9_logs/step8_matrix_rerun.log`) prints its 8 rows and they fall into exactly three outcome
classes:

```
quality_missing              no_old_target            quality_unavailable        guidance_unavailable                   no_frame               0
quality_missing              retainable_old_target    quality_unavailable        guidance_unavailable                   no_frame               0
quality_below_minimum        no_old_target            quality_below_minimum      guidance_unavailable                   no_frame               0
quality_below_minimum        retainable_old_target    quality_below_minimum      guidance_unavailable                   no_frame               0
high_edge_risk_unauthorised  no_old_target            ok                         lateral_edge_risk_high_no_cached_advice no_frame               0
high_edge_risk_unauthorised  retainable_old_target    ok                         lateral_edge_risk_high_retained_request retained_old_target    1
high_edge_risk_authorised    no_old_target            ok                         ok                                     new_target             1
high_edge_risk_authorised    retainable_old_target    ok                         ok                                     new_target             1
```

* **(A) a frame carrying a NEW target is sent** — 2 rows (`high_edge_risk_authorised` × both
  pre-states).
* **(B) a frame carrying a RETAINED OLD target is sent** — 1 row
  (`high_edge_risk_unauthorised` / `retainable_old_target`, `used_cached_advice=True`).
* **(C) no frame is sent at all** — 5 rows (both `quality_missing`, both `quality_below_minimum`,
  `high_edge_risk_unauthorised` / `no_old_target`).

The ROS matrix stops at `RecordingTransport` and never reaches PX4. What a class becomes on the PX4
side:

| class | PX4-side shape |
|---|---|
| (A) | one `Phase5LandingEvidence` message → `Phase5Evidence` admits it → `Phase5Rollout::evaluate` reserves → **new allocation** → a granted `phase5_rollout_status` (VISION purpose, new token) → the consumer claims it |
| (B) | one `Phase5LandingEvidence` message with the same target re-encoded → admitted → `reserveVision` **re-affirms the same token** (`allocated == false`) → a granted status with the *same* token → the consumer consumes it again |
| (C) | no message → the evidence-derived `lease_expires_us` in `Phase5Evidence.cpp:284` runs out → the rollout releases visually (`wheel_steering_neutral`), `stampPurpose(..., PURPOSE_PHASE5_CLEANUP)`; and if the manager stops publishing or its frames are dropped, the **consumer's own** lease at `FixedwingAttitudeControl.cpp:332` is the only thing left |

Two distinct "frame-less" mechanisms must not be merged: the *evidence* lease
(`relative_ttl_us`, declared by the bridge, 50 ms…1 s) and the *consumer* lease
(`kRunwayControlFreshnessUs = 1'000'000`, started by the consumer on the granted frame). §2 is about
the second.

---

## 1. Per-class observation table

Cell convention: `EXECUTED` carries the log and the raw line; `NOT COVERED` carries the reason;
`N/A` means the class does not produce that state, with the line that shows it does not.

| class | ownership claim observable | lease started | lease expiry observable | freshness refusal observable | OWED obligation raised | obligation closed, and by which route |
|---|---|---|---|---|---|---|
| **(A) new target** | **EXECUTED** | **EXECUTED** | **EXECUTED** (only by the step-9 driver; see §2) | **EXECUTED** (step-9 driver, differential) | N/A — an (A) frame moves the obligation `POSSIBLY_OWNED` → `ACTIVE` and no further | N/A — no closure is produced by an (A) frame |
| **(B) retained old target** | **EXECUTED** (re-affirm, not a new claim) | **EXECUTED** (and *refreshed*, which is the point) | **EXECUTED** (same boundary as (A); the consumer cannot tell the two apart) | **EXECUTED** (step-9 driver) | N/A — same as (A) | N/A — same as (A) |
| **(C) no frame** | N/A — no frame reaches the consumer; the claim is unchanged from the last granted frame | N/A — no new lease is started | **EXECUTED** — log `consumer_boundary_run.log`, cycle `frameless 52 / cycle=49` | N/A — `:357` is not reachable without a status; the copy at `:341` returns first | **EXECUTED** — `reserved_vision_harness_build/manager_delay_and_dropped_cleanup_frames.log` | **EXECUTED** — both routes: `CLOSED_ACK` and `CLOSED_BY_REBUILD` |

### (A) — ownership claim and lease start

`step9_logs/consumer_boundary_run.log`, the granted cycle:

```
CYCLE freshness 2 tag=fresh now_us=90060000 runway=1 status=1 bound=1 status_age_us=0
CONSUMER fresh had_ownership=1 owned_token=1 lease_deadline_us=91060000 frame_refused=0 report=1/0/1 process=3203386110 instance=1 owner=1
FRAME fresh published=1 purpose=1 result=0 token=1 process=3203386110 instance=1 owner=1 normalized=1
LEDGER after_fresh registration=grantable instance=1 prior_unretired=0 process_id=3203386110 obligation=active token=1 allocations=1 cleanups=0 receipts=0/0 residue=1 fault=0 last_refusal=ok
```

`lease_deadline_us = 91060000 = 90060000 + 1'000'000`, i.e. `FixedwingAttitudeControl.cpp:385`
(`_phase5_lease_deadline_us = now + kRunwayControlFreshnessUs`) executed with the claim.
`obligation=active` is `consumeVision` returning `REGISTRY_OK` at `:379`.

Cross-checked independently on the arbiter side, where the allocation is counted:

```
step9_logs/reserved_vision_harness_build/first_frame_after_reservation.log
CHECK first_frame_claims_a_vision_purpose PASS
CHECK first_frame_allocates_the_owner PASS
CHECK first_frame_leaves_the_reservation_possibly_owned PASS expected=possibly_owned actual=possibly_owned
CHECK first_frame_allocated_once PASS expected=1 actual=1
CHECK consumption_moves_the_obligation_to_active PASS expected=active actual=active
```

### (B) — the retained frame is a re-affirm, and it *moves the lease*

```
step9_logs/reserved_vision_harness_build/same_token_update_is_one_ownership.log
CHECK same_token_update_keeps_the_token PASS expected=1 actual=1
CHECK same_token_update_is_not_an_allocation PASS
CHECK same_token_update_allocates_nothing PASS expected=1 actual=1
CHECK same_token_update_stays_active PASS expected=active actual=active

step9_logs/reserved_vision_harness_build/allocation_refused_but_update_accepted.log
CHECK the_same_caller_reaffirms_its_reservation PASS expected=ok actual=ok
CHECK reaffirmation_is_not_an_allocation PASS
CHECK reaffirmation_keeps_the_token PASS expected=1 actual=1
```

and at the consumer, the lease deadline **moves** between the first frame and the repeat:

```
step9_logs/consumer_boundary_run.log
CONSUMER claim_two had_ownership=1 owned_token=2 lease_deadline_us=92280000 frame_refused=0 report=1/0/2 process=3203386110 instance=1 owner=1
FRAME claim_two published=1 purpose=1 result=0 token=2 process=3203386110 instance=1 owner=1 normalized=1
LEDGER after_claim_two registration=grantable instance=1 prior_unretired=0 process_id=3203386110 obligation=active token=2 allocations=2 cleanups=1 receipts=1/1 residue=1 fault=0 last_refusal=ok
CONSUMER repeat_two had_ownership=1 owned_token=2 lease_deadline_us=92300000 frame_refused=0 report=1/0/2 process=3203386110 instance=1 owner=1
FRAME repeat_two published=1 purpose=1 result=0 token=2 process=3203386110 instance=1 owner=1 normalized=1
LEDGER after_repeat_two registration=grantable instance=1 prior_unretired=0 process_id=3203386110 obligation=active token=2 allocations=2 cleanups=1 receipts=1/1 residue=1 fault=0 last_refusal=ok
```

Same token, same purpose, same report, `allocations` unchanged at 2, and the deadline advanced by one
cycle. This is the executed form of §4: at this boundary (A) and (B) are the same frame.

### (C) — the OWED raise and the two closures

**EXECUTED**, on the production call site (`Phase5Rollout::evaluate` with
`Inputs::phase5_registry = &registry()`, `phase5_reserved_vision_harness.cpp:178`):

```
step9_logs/reserved_vision_harness_build/manager_delay_and_dropped_cleanup_frames.log
CHECK the_release_names_the_cleanup_purpose PASS expected=2 actual=2
CHECK the_release_names_the_reserved_token PASS expected=1 actual=1
CHECK unread_frames_leave_the_obligation_owed PASS expected=owed actual=owed
CHECK unread_frames_do_not_move_the_token PASS expected=1 actual=1
CHECK an_overwritten_cleanup_moves_no_token PASS expected=1 actual=1
CHECK an_overwritten_cleanup_leaves_the_obligation_owed PASS expected=owed actual=owed
CHECK a_delayed_consumer_still_receipts_the_reserved_token PASS expected=1 actual=1
CHECK the_delayed_receipt_closes_the_obligation PASS
CHECK the_delayed_closure_is_terminal PASS expected=closed_ack actual=closed_ack
```

and the consumer's own initiative, closing through the same receipt:

```
step9_logs/reserved_vision_harness_build/consumer_self_clean_first.log
CHECK the_obligation_is_owed PASS expected=owed actual=owed
CHECK a_self_clean_closes_the_same_way PASS expected=closed_ack actual=closed_ack
CHECK nothing_owed_is_still_a_receipt PASS expected=1 actual=1
CHECK nothing_owed_closes_the_obligation PASS
```

---

## 2. The frame-less cycles: does anything at all drive the lease expiry at `:332`?

The boundary, verbatim from `PX4-Autopilot/src/modules/fw_att_control/FixedwingAttitudeControl.cpp:332`:

```c
if (_phase5_had_ownership && _phase5_lease_deadline_us != 0 && hrt_absolute_time() >= _phase5_lease_deadline_us) {
        release_phase5_wheel();
        return;
}
```

**Checked, not guessed. Before this step, the answer was: no facility drives it — it was asserted as
source text only.** The two candidate facilities and why each one cannot reach it:

* `test/phase5_reserved_vision_production_test.py::test_the_lease_outlives_a_manager_that_stops_publishing`
  is the check written for exactly this boundary, and it is a **source-text** check. It calls
  `_function_body(source, "FixedwingAttitudeControl::run_phase5_wheel_consumer(")` and then
  `run.index(...)` / `run.count(...)` / `assertLess(...)` on the extracted text — e.g.
  `self.assertEqual(run.count("_phase5_lease_deadline_us = "), 1, ...)` and
  `lease = run.index("if (_phase5_had_ownership && _phase5_lease_deadline_us != 0 && ...")`. It proves
  the checks are in the right order in the file. It executes nothing.
* `src/modules/fw_att_control/Phase5G005LifecycleTest.cpp` runs the real module on the real
  `wq:nav_and_controllers` queue against the **real** `hrt_absolute_time()`. The lease is 1 s of real
  time. Measured, with `/usr/bin/time`:

  ```
  held_ownership_then_exit_and_rebuild          wall_seconds=0.07
  differing_allocation_and_storage_residue      wall_seconds=0.14
  ```

  The whole scenario, including bringing up the runtime and a module stop and restart, is 70 ms
  against a 1 s lease. The boundary is 14× out of reach, structurally.
* `test/phase5_navigator_landing_binding_harness.cpp` **is** the one existing facility that drives the
  real wheel consumer under a clock it controls — it constructs the module at `:5621`
  (`g_wheel = new (g_wheel_storage) FixedwingAttitudeControl();`) and calls `g_wheel->Run()` at
  `:5534`, on the `g_now` it advances itself. So the question is not whether it *could* reach the
  boundary but whether it *does*, and the answer is that it never creates the window the boundary
  needs. Every advance in the file, enumerated by
  `grep -n "g_now +=\|g_now =" test/phase5_navigator_landing_binding_harness.cpp`:
  `g_now = 1'000'000` (`:143`, the initial value), `g_now += 1` (`:643`), `g_now = s.now_us` (`:1577`),
  `g_now += 2'000` (`:1654`), `g_now += kManagerCycleUs` (`:3308`, 20 ms), `g_now = kDeriveAt`
  (`:3355`/`:3481`/`:4545`, absolute 1'050'000), `g_now += kManagerStaleUs` (`:3403`, 2 s),
  `g_now = kFullChainBase` (`:5597`, absolute 30'000'000), `g_now += advance_us` (`:5351`),
  `g_now += kFullChainCycleUs` (`:5489`), and the two non-default advances
  `fullChainCycle(landing, kFullChainTtlUs + 50'000)` at `:5986` and `:6327` = **250 ms**.
  The only increment that exceeds the 1 s lease is the 2 s `kManagerStaleUs` at `:3403`, and it is in
  the manager-only region, **before** the consumer instance is constructed at `:5621`; in the region
  where the consumer exists (`:5143`-`:6545`) the largest increment is 250 ms and each
  `fullChainCycle` runs the manager (publishing `fixed_wing_runway_control` and, while the rollout is
  active, `phase5_rollout_status`) before the wheel runs, so the consumer is covered on every cycle
  and the lease cannot lapse. A controlled clock is therefore available but the scenario has no
  >1 s manager silence to put on it. (Re-run this step: `Ran 27 tests in 257.054s` / `OK` / exit 0,
  `step9_logs/full_chain_run.log` — the suite passes precisely because it never asks the boundary the
  question.)

**Executed for this step** by the new test-only driver (§5), with the clock under the driver's
control. Log `step9_logs/consumer_boundary_run.log`; the lease started at
`deadline_us=91060000` on the `fresh` cycle above, and 50 cycles of the module's own 20 ms follow
with **both** `fixed_wing_runway_control` and `phase5_rollout_status` withdrawn:

```
FRAME nolink published=1 purpose=0 result=0 token=0 process=0 instance=0 owner=0 normalized=1    <- cycle 48
FRAMELESS_LINE cycle=48 now_us=91040000 deadline_us=91060000 under_deadline_us=-20000 was_deadline=91060000 fired=0
CYCLE frameless 52 tag=nolink now_us=91060000 runway=0 status=0 bound=0 status_age_us=0
CONSUMER nolink had_ownership=0 owned_token=0 lease_deadline_us=0 frame_refused=0 report=2/2/1 process=3203386110 instance=1 owner=1
FRAME nolink published=1 purpose=2 result=2 token=1 process=3203386110 instance=1 owner=1 normalized=1
FRAMELESS_LINE cycle=49 now_us=91060000 deadline_us=91060000 under_deadline_us=0 was_deadline=91060000 fired=1
LEDGER at_crossing registration=grantable instance=1 prior_unretired=0 process_id=3203386110 obligation=active token=1 allocations=1 cleanups=0 receipts=0/0 residue=1 fault=0 last_refusal=ok
FRAME nolink published=1 purpose=0 result=0 token=0 process=0 instance=0 owner=0 normalized=1    <- cycle 50
FRAMELESS_LINE cycle=50 now_us=91080000 deadline_us=91060000 under_deadline_us=20000 was_deadline=0 fired=0
```

(Excerpt of `consumer_boundary_run.log` lines 368-385. The three `VALUE frameless 52 …` lines that
sit between the `CYCLE` and `CONSUMER` lines are omitted; the `<- cycle N` markers are annotations,
not file content. `LEDGER after_release` follows `LEDGER at_crossing` and is byte-identical to it.)

Read for what it is worth:

* The crossing cycle is the first on which `hrt_absolute_time() >= _phase5_lease_deadline_us`, and it
  is exactly on the deadline (`under_deadline_us=0`), not one cycle late.
* `had_ownership` 1 → 0, `lease_deadline_us` → 0, and the report becomes
  `purpose=2 (PHASE5_CLEANUP) / result=2 (COMPLETED) / token=1` — i.e. `release_phase5_wheel()` ran
  past its `if (!_phase5_had_ownership) return;` guard and built a real receipt through
  `completeCleanup(token, CLEANUP_COMPLETED)` (`:193`).
* The route is pinned: on that cycle `status=0`, the topic is withdrawn, so the CLEANUP branch at
  `:412-440` — which would set the same purpose and result — is unreachable, and the `:332` guard is
  the only entry left. `was_deadline` is non-zero and `was_owned` true on that same cycle.
* The receipt reaches the wire on that cycle and on **no later one**:
  `grep -c "^FRAME nolink published=1 purpose=2" consumer_boundary_run.log` = `1`. Cycle 50 prints
  `report=0/0/0` (the report is cleared at the top of `:307-314` and `:341` returns before rewriting
  it).
* The ledger does **not** move on the release: `obligation=active`, `receipts=0/0`, `residue=1`. The
  release is the consumer's act and its receipt; the closure is the manager's (§3).

Honest limitation, stated rather than papered over: on a frame-less cycle the cached
`_steering_wheel_yaw_setpoint` is **not** a usable discriminator, because a withdrawn runway frame
also makes `runway_control_recent` false and the `else` branch at `:731-733` sets it to `NAN` anyway
(observed: `VALUE frameless 3 steering_wheel_yaw_setpoint 7fc00000` on every frame-less cycle,
including the 49 that precede the crossing). The discriminator used above is the consumer's own
record plus the report on the wire, both of which only the release writes.

### The freshness refusal at `:357`

```c
if (hrt_elapsed_time(&status.timestamp) >= runwaytakeoff::Phase5Rollout::kRunwayControlFreshnessUs) {
        return;
}
```

`grep -rn` over `test/` and `src/` finds this boundary in one executed scenario and one source-text
check:

* `test/phase5_reserved_vision_production_test.py` asserts it as text —
  `staleness = run.index("hrt_elapsed_time(&status.timestamp) >= runwaytakeoff::Phase5Rollout::kRunwayControlFreshnessUs")`
  followed by `self.assertLess(staleness, consume)` — and again as one of the `later` tokens in F2.
* `test/phase5_g005_phase3_legacy_status_probe.cpp` (a test-only probe from earlier in this step,
  sha256 `b67b63e2fc11de8ec1fbe9ba3df03be1df96316a1c26077b7cea44defb785239`) drives a status back-dated
  1'500'000 µs (`step9_logs/step9_probe_current.log`, section `p5ctl`, cycle 10: heading `3e800000`
  = 0.25 survived and the setpoint is not the vehicle yaw `3f8ccccd` = 1.1, while the two adjacent
  control cycles on the same token *do* take the arm). That shows the guard's *effect*, but it cannot
  **attribute** it: on that cycle the status stamp and the runway stamp are both back-dated, so
  `frame_bound` is false as well, and the same observable follows from either. It is a suggestive
  control, not an attribution, and it is not offered as one.

**Attributed for this step** by the new driver, using the ledger as the tie-breaker: both cycles
carry the same reserved token, the same purpose, and stamps that are *equal to each other*, so
`frame_bound` is true (printed `bound=1`) on both, and the only variable is the age of that shared
stamp. `reserveVision` leaves the obligation `POSSIBLY_OWNED`, and only a `consumeVision` the
consumer reaches by falling *past* `:357` moves it to `ACTIVE`:

```
CYCLE freshness 1 tag=stale now_us=90040000 runway=1 status=1 bound=1 status_age_us=2000000
CONSUMER stale had_ownership=0 owned_token=0 lease_deadline_us=0 frame_refused=0 report=0/0/0 process=0 instance=0 owner=0
FRAME stale published=1 purpose=0 result=0 token=0 process=0 instance=0 owner=0 normalized=1
LEDGER after_stale registration=grantable instance=1 prior_unretired=0 process_id=3203386110 obligation=possibly_owned token=1 allocations=1 cleanups=0 receipts=0/0 residue=1 fault=0 last_refusal=ok
CYCLE freshness 2 tag=fresh now_us=90060000 runway=1 status=1 bound=1 status_age_us=0
CONSUMER fresh had_ownership=1 owned_token=1 lease_deadline_us=91060000 frame_refused=0 report=1/0/1 process=3203386110 instance=1 owner=1
LEDGER after_fresh registration=grantable instance=1 prior_unretired=0 process_id=3203386110 obligation=active token=1 allocations=1 cleanups=0 receipts=0/0 residue=1 fault=0 last_refusal=ok
```

The equality behind `bound=1` is exact, not assumed: the driver publishes
`runway.timestamp = g_now - st.age_us` (`phase5_g005_consumer_boundary_driver.cpp:251`) and
`s.timestamp = g_now - st.age_us` (`:270`) with the same `g_now` and the same
`st.age_us`, and prints `bound = st.present && runway_present` (`:266`) as the label for that
construction — so the consumer's own check at `:372`,
`runway_control.timestamp == status.timestamp`, holds whenever both are present. What differs
between the two cycles is only the shared stamp's age.

Same token, same session, same pairing, 2 s vs 0 s of age: `possibly_owned` vs `active`. The guard
fired on the first and did not on the second.

---

## 3. The OWED obligation: raised, closed, and by which route

**Where `OBLIGATION_OWED` is raised.** `Phase5WheelConsumerRegistry::markOwed`
(`Phase5Rollout.cpp:248`) graduates `POSSIBLY_OWNED | ACTIVE` to `OWED` and restamps
`obligation_started_us`; a second call is a no-op. Its production callers are the five
`markRegistryOwed` sites in `Phase5Rollout.cpp` (`:1141`, `:1239`, `:1335`, `:1424`, `:1474`), all of
them on the release side, guarded by `inputs.phase5_registry != nullptr`.

**What closes it.** Three routes, and the ledger distinguishes them:

| route | where | ledger result |
|---|---|---|
| `recordReceipt` on a receipt that matches the binding item-by-item | `Phase5Rollout.cpp:265`, closes at `:322` | `OBLIGATION_CLOSED_ACK` |
| `offerRebuildProof` on a proven consumer teardown | `Phase5Rollout.cpp:360`, closes at `:392` | `OBLIGATION_CLOSED_BY_REBUILD` |
| a second `recordReceipt` for an already-closed token | `Phase5Rollout.cpp:332-340` | no change, reports `closed=true` (idempotent) |

Both `CLEANUP_COMPLETED` and `CLEANUP_NOT_OWED` close it; a receipt whose `result` is `CLEANUP_NONE`,
or whose process / token / owner / instance does not match, does not, and the last two `else if`
arms return `REGISTRY_REFUSED_NO_OBLIGATION` and `REGISTRY_REFUSED_TOKEN_CLOSED`.

**Do class-(C) no-frame cycles leave it OWED?** Yes — but note *which* (C). Two distinct (C) shapes
exist and only one of them is about the obligation:

1. the arbitration is still running and publishing, and the consumer never reads the release frames.
   The obligation is demanded (`markOwed` → `OWED`) and stays `OWED` for as long as no read happens:
   ```
   step9_logs/reserved_vision_harness_build/manager_delay_and_dropped_cleanup_frames.log
   CHECK unread_frames_leave_the_obligation_owed PASS expected=owed actual=owed
   CHECK unread_frames_do_not_move_the_token PASS expected=1 actual=1
   CHECK a_missed_read_does_not_touch_the_ledger PASS expected=1020000 actual=1020000
   CHECK the_hold_is_still_running PASS
   CHECK an_overwritten_cleanup_leaves_the_obligation_owed PASS expected=owed actual=owed
   ```
   Note the third line: a frame nobody read moves **nothing** in the ledger — `last_change_us` is
   unchanged — which is the executed statement that a no-frame/no-read cycle is not a transition at
   all.
2. the consumer's *own* lease lapses with no manager frame at all (the `:332` case). Executed at
   `step9_logs/consumer_boundary_run.log` crossing cycle 49: the release runs, the receipt is
   published — and the obligation is **unchanged** at `active` (`LEDGER at_crossing registration=grantable
   instance=1 prior_unretired=0 process_id=3203386110 obligation=active token=1 allocations=1 cleanups=0
   receipts=0/0 residue=1 fault=0 last_refusal=ok`, and `LEDGER after_release` byte-identical to it). The
   obligation is only discharged when the manager records the receipt, which is the `RECEIPT one` /
   `RECORD one` pair:
   ```
   RECEIPT one token=1 process_id=3203386110 instance=1 owner=1 result=2
   RECORD one closed=1 refusal=ok
   LEDGER after_closure_one registration=grantable instance=1 prior_unretired=0 process_id=3203386110 obligation=closed_ack token=1 allocations=1 cleanups=1 receipts=1/1 residue=0 fault=0 last_refusal=ok
   ```

**Is there an executed observation for each transition?** Yes, with the one noted caveat:

| transition | executed observation | log |
|---|---|---|
| `NONE` → `POSSIBLY_OWNED` (reserve) | yes | `consumer_boundary_run.log` `LEDGER after_reserve_one`; `first_frame_after_reservation.log` |
| `POSSIBLY_OWNED` → `ACTIVE` (first consume) | yes | `consumer_boundary_run.log` `LEDGER after_fresh`; `first_frame_after_reservation.log` `consumption_moves_the_obligation_to_active` |
| `ACTIVE` → `ACTIVE` (repeat consume) | yes | `same_token_update_is_one_ownership.log`; `consumer_boundary_run.log` `after_repeat_two` |
| `ACTIVE`/`POSSIBLY_OWNED` → `OWED` | yes | `manager_delay_and_dropped_cleanup_frames.log` `unread_frames_leave_the_obligation_owed` and `the_release_names_the_cleanup_purpose` |
| `OWED` → `CLOSED_ACK` | yes | `manager_delay_and_dropped_cleanup_frames.log` `the_delayed_closure_is_terminal expected=closed_ack`; `consumer_self_clean_first.log` `a_self_clean_closes_the_same_way expected=closed_ack` |
| `ACTIVE` → `CLOSED_ACK` (no `OWED` in between) | yes | `consumer_boundary_run.log` `LEDGER after_closure_one` |
| `OWED`/`ACTIVE` → `CLOSED_BY_REBUILD` | yes | `rebuild_proof_both_orders.log` `closure_is_by_rebuild expected=closed_by_rebuild` |
| a premature / non-matching proof keeps it open | yes | `old_receipt_refused_after_rebuild.log` `the_old_receipt_did_not_close PASS expected=active actual=active` |
| `OWED` while a frame nobody read arrives | yes | `manager_delay_and_dropped_cleanup_frames.log` `an_overwritten_cleanup_leaves_the_obligation_owed` |

Caveat, stated: the `OWED` raise is executed both through the production `Phase5Rollout::evaluate`
release path (the `unread_frames_*` checks above, with the registry attached) **and** by a direct
`ledger().markOwed(...)` call in `Phase5G005LifecycleTest.cpp` (`held_ownership_then_exit_and_rebuild`).
The direct call is not the production call site and is not offered as one.

---

## 4. Is a retained old target distinguishable at the PX4 boundary?

**No.** Three independent reasons, each of them a measurement or a field list, not a reading:

1. **The wire message carries no provenance for the target.**
   `PX4-Autopilot/msg/Phase5LandingEvidence.msg` has these numeric fields and no others:
   `timestamp`, `protocol_version`, `px4_boot_nonce`, `flight_session_id`, `sender_session_id`,
   `sequence`, `vehicle_heading_timestamp`, `target_ground_heading_rad_ned`, `relative_ttl_us`,
   `source_system`, `source_component`. There is no "same target as before" bit. The closest thing is
   `sequence`, and `Phase5Evidence.cpp:262` uses it for a *different* question:
   `state.accepted_sender_session_id != 0 && inputs.sequence <= state.accepted_sequence` →
   `REASON_SEQUENCE`. That refuses a **duplicate message** ("a repeat and a reorder are both refused
   by the same comparison"), not a retained **target**: a retained target re-encoded as a fresh
   message passes the sequence floor and is admitted. (`sequence` is a `char`-typed name in the msg
   list but is consumed as a monotonic counter; the point is what it is compared against, and it is
   compared against the previous *message*, not the previous *target*.)
2. **The only differing field on the two classes is used for a different question.**
   `vehicle_heading_timestamp` is consumed at `Phase5Evidence.cpp:231-234` solely as
   `receive_time_us - vehicle_heading_timestamp > kMaxHeadingSampleAgeUs` (1 s) →
   `REASON_HEADING_TIMESTAMP`. "How old is the heading *sample*" is not "is this the same *target*".
3. **Downstream ownership cannot tell them apart either — measured.** In
   `step9_logs/consumer_boundary_run.log` the `claim_two` frame and the `repeat_two` frame carry the
   same purpose, the same token and the same report, and the ledger's `allocations` stays at 2:
   ```
   CONSUMER claim_two had_ownership=1 owned_token=2 lease_deadline_us=92280000 frame_refused=0 report=1/0/2 process=3203386110 instance=1 owner=1
   LEDGER after_claim_two registration=grantable instance=1 prior_unretired=0 process_id=3203386110 obligation=active token=2 allocations=2 cleanups=1 receipts=1/1 residue=1 fault=0 last_refusal=ok
   CONSUMER repeat_two had_ownership=1 owned_token=2 lease_deadline_us=92300000 frame_refused=0 report=1/0/2 process=3203386110 instance=1 owner=1
   LEDGER after_repeat_two registration=grantable instance=1 prior_unretired=0 process_id=3203386110 obligation=active token=2 allocations=2 cleanups=1 receipts=1/1 residue=1 fault=0 last_refusal=ok
   ```
   The only difference anywhere on the tape is the lease deadline, which *moves* — i.e. the retained
   frame is not merely indistinguishable, it *extends* the ownership.

**Where the difference is visible, if anywhere.** In the ledger, and therefore in the manager's
status field `ownership_allocated` (`Phase5RolloutStatus.msg`: "A new owner and token were reserved
on this cycle, as opposed to an existing reservation being re-affirmed"), produced by
`reserveVision`'s `allocated` out-parameter. That is a *manager-side* statement about its own
bookkeeping; the wheel consumer never sees it, and it is not on the evidence message. So a reader of
the PX4 wheel boundary has no executed way to separate class (A) from class (B), and the separation
that does exist lives one layer up.

---

## 5. The test-only addition, and its sha256

`PX4-Autopilot/test/phase5_g005_consumer_boundary_driver.cpp` —
**sha256 `790c77c14eaab2db6110b70a16054781232a4784ab57dff30aaab4f34a079e3c`** (15 845 bytes).

It is added **only** because points 1 and 2 of §2 establish that no existing facility executes the
`:332` lease or uniquely attributes the `:357` refusal — the first is structurally out of reach of
every real-clock facility and out of range of the only simulated-clock facility; the second is
asserted as an ordering on source text. It asserts nothing (it is a tape), it edits no production
file, it is compiled against the working tree only and never with a `source_override` (it reads
consumer members the pre-change tree does not have), and it starts no simulator. It reuses the
existing harness build (`phase5_navigator_landing_binding_test.build_and_run_harness`) and the
existing harness runtime (included with its `main` renamed), exactly as
`phase5_g005_production_driver.cpp` and `phase5_g005_phase3_legacy_status_probe.cpp` do.

Two other test-only files were added earlier in this same step and are recorded here for
completeness:

* `PX4-Autopilot/test/phase5_g005_phase3_legacy_status_probe.cpp` —
  sha256 `b67b63e2fc11de8ec1fbe9ba3df03be1df96316a1c26077b7cea44defb785239` (the `:344` purpose/token
  guard and the per-cycle staleness of `_phase5_frame_refused`).
* `outputs/phase5_g005_construction/step9_logs/run_consumer_boundary.py` (the runner) and
  `outputs/phase5_g005_construction/phase3_legacy_status_probe` runner `run_step9_probe.py`.

This step wrote nothing under `PX4-Autopilot/src/` or `ros_ws/`; every write it made is under
`outputs/phase5_g005_construction/step9_logs/` (logs and the runner) or `PX4-Autopilot/test/` (the
driver, the probe, and the runner script). `git status` is **not** offered as proof of that: the
production tree was already modified before this step by the Phase 5 implementation itself, so
`git status` cannot attribute a change to any one step. What *is* checkable is the direction of the
dependency: the driver compiles against the working tree with no `source_overrides` and reads
consumer members (`_phase5_had_ownership`, `_phase5_lease_deadline_us`, `_phase5_owned_token`) that
the pre-change tree does not have, so those members were present before this step, not added by it.

---

## 6. Command ledger

Every command below was run. `cwd` and `argv` are the real ones; `exit` is the real exit status. Logs
under `outputs/phase5_g005_construction/step9_logs/` carry a `cwd=`/`argv=`/`exit_code=` header where
the log is a scenario/tape log, and the subprocess record files list the rest.

| # | cwd | argv | exit | log |
|---|---|---|---|---|
| C1 | `outputs/phase5_g005_construction/step9_logs/reserved_vision_harness_build` | `g++ -std=gnu++17 -O1 -Wall -Wextra -Werror -I <…>/board -I <PX4>/platforms/common/include -I <PX4>/src -I <PX4>/src/lib -I <PX4>/src/lib/matrix -I <PX4>/src/modules/fw_att_control -I <PX4>/src/modules/fw_mode_manager -I <PX4>/src/modules/fw_mode_manager/runway_takeoff -o reserved_vision_harness <PX4>/test/phase5_reserved_vision_harness.cpp <PX4>/src/modules/fw_mode_manager/runway_takeoff/Phase5Rollout.cpp <PX4>/src/modules/fw_att_control/fw_wheel_controller.cpp <PX4>/src/lib/geo/geo.cpp` | 0 | `reserved_vision_harness_build/build_ledger.txt` |
| C2 | `…/reserved_vision_harness_build` | `./reserved_vision_harness first_frame_after_reservation` | 0 | `reserved_vision_harness_build/first_frame_after_reservation.log` |
| C3 | `…/reserved_vision_harness_build` | `./reserved_vision_harness same_token_update_is_one_ownership` | 0 | `…/same_token_update_is_one_ownership.log` |
| C4 | `…/reserved_vision_harness_build` | `./reserved_vision_harness allocation_refused_but_update_accepted` | 0 | `…/allocation_refused_but_update_accepted.log` |
| C5 | `…/reserved_vision_harness_build` | `./reserved_vision_harness consumer_self_clean_first` | 0 | `…/consumer_self_clean_first.log` |
| C6 | `…/reserved_vision_harness_build` | `./reserved_vision_harness manager_delay_and_dropped_cleanup_frames` | 0 | `…/manager_delay_and_dropped_cleanup_frames.log` |
| C7 | `…/reserved_vision_harness_build` | `./reserved_vision_harness old_receipt_refused_after_rebuild` | 0 | `…/old_receipt_refused_after_rebuild.log` |
| C8 | `…/reserved_vision_harness_build` | `./reserved_vision_harness rebuild_proof_both_orders` | 0 | `…/rebuild_proof_both_orders.log` |
| C9 | `…/reserved_vision_harness_build` | `./reserved_vision_harness complete_clear_and_native_nan` | 0 | `…/complete_clear_and_native_nan.log` |
| C10 | `<PX4>` | `python3 test/phase5_reserved_vision_production_test.py -v` | 0 | `reserved_vision_run.log` |
| C11 | `<PX4>` | `PHASE5_G005_EVIDENCE_DIR=<…>/step9_logs/g005_lifecycle python3 test/phase5_g005_production_test.py -v` | 0 | `g005_lifecycle_run.log` + `g005_lifecycle/*.log` |
| C12 | `<PX4>` | `PYTHONPATH=/opt/ros/noetic/lib/python3/dist-packages python3 <REPO>/ros_ws/src/phase5_landing_heading/tests/test_phase5_quality_edge_transport_matrix.py -v` | 0 | `step8_matrix_rerun.log` |
| C13 | `<REPO>` | `python3 outputs/phase5_g005_construction/step9_logs/run_consumer_boundary.py` | 0 | `consumer_boundary_run.log`, `consumer_boundary_build.log`, `consumer_boundary_commands.json` |
| C14 | `<PX4>` | `/usr/bin/time -f wall_seconds=%e build/px4_sitl_test/functional-Phase5G005Lifecycle --gtest_filter=Phase5G005Lifecycle.held_ownership_then_exit_and_rebuild` | 0 | `/tmp/leasetime_held_ownership_then_exit_and_rebuild.txt` |
| C15 | `<PX4>` | `python3 test/phase5_landing_full_chain_test.py -v` | 0 | `full_chain_run.log` (`Ran 27 tests in 257.054s` / `OK` / `exit_code=0`) |

`<PX4>` = `/home/raychill/FixedWing_Vision_Landing/PX4-Autopilot`,
`<REPO>` = `/home/raychill/FixedWing_Vision_Landing`.

Commands C1–C9 and C13 are the ones added by this step. C10–C12 and C15 are re-runs of existing
suites with the invocation header captured. The logs produced earlier in this same step by the
production-driver differential and the Phase-3 probe are
`step9_logs/step9_prod_{current,prechange}.log`, `step9_logs/step9_prod_diff.txt`,
`step9_logs/step9_probe_{current,prechange}.log`, `step9_logs/step9_probe_diff.txt`,
`step9_logs/step9_summary.json`, with the sources and their hashes in
`step9_logs/step9_commands.txt` and the subprocess records in
`outputs/phase5_g005_construction/production_driver_commands.json`.

---

## 7. Per-class coverage counts

Against the six boundaries the task asks about, per class:

| | (A) new target | (B) retained old target | (C) no frame |
|---|---|---|---|
| observed in execution by an **existing** facility | claim, lease start | claim (re-affirm), lease start, lease refresh | OWED raise, both closures |
| observed in execution only by the **step-9 driver** | freshness refusal, lease expiry | freshness refusal, lease expiry | lease expiry |
| not covered by any execution (source text only) | — | — | — |
| N/A for the class (with the executed line showing why) | OWED raise, closure | OWED raise, closure | claim, lease start, freshness refusal |

Boundary roll-up:

* **ownership claim** — covered, 2 of 3 classes produce it ((A) allocates, (B) re-affirms), (C)
  produces none. Existing facilities, executed. **COVERED.**
* **lease started** — covered for (A) and (B), executed by the step-9 driver with the deadline
  printed, and by the reserved-vision harness at the arbiter side. **COVERED.**
* **lease expiry (`:332`)** — **was NOT COVERED before this step**. Source text only, and unreachable
  in both facilities that run the consumer: the real-clock lifecycle module finishes in 70 ms of wall
  clock against a 1 s lease, and the navigator harness — which *does* drive the real consumer under a
  controlled clock — never creates the >1 s manager silence the boundary needs (the only increment
  over 1 s, `kManagerStaleUs` at `:3403`, is in the manager-only region before the consumer is
  constructed at `:5621`; the largest increment while the consumer exists is 250 ms, and every cycle
  covers it). Now executed by the step-9 driver. **COVERED, by a new facility.**
* **freshness refusal (`:357`)** — **was NOT COVERED before this step** (ordering assertions on
  source text; the existing probe reaches the guard's effect but cannot attribute it, because
  `frame_bound` is false on its cycle too). Now executed with unique ledger attribution.
  **COVERED, by a new facility.**
* **OWED raised** — covered, executed through the production `Phase5Rollout::evaluate` release path
  with `Inputs::phase5_registry` attached. **COVERED.**
* **obligation closed** — covered, both routes executed: `CLOSED_ACK` via `recordReceipt` and
  `CLOSED_BY_REBUILD` via `offerRebuildProof`, plus the idempotent repeat and the refused
  non-matching proofs. **COVERED.**

**The single most important thing that could not be observed by an existing facility, and why:** the
consumer's own lease expiry at `FixedwingAttitudeControl.cpp:332` — the boundary the whole "cycle with
no frame" case exists for. It could not be observed because the only facility that runs the real
module runs it against the real clock and finishes the entire scenario in 70 ms (measured), while the
lease is 1 s; and the only facility with a simulated clock never advances it more than 250 ms and
publishes a covering status every cycle. The one check written for it
(`test_the_lease_outlives_a_manager_that_stops_publishing`) reads the function body out of
`FixedwingAttitudeControl.cpp` and asserts the order of the guards with `index()`/`count()`. A
separate, smaller version of the same gap is the freshness refusal at `:357`, which the existing
probe can make *fail to fire* but cannot attribute, because on its cycle the pairing is also false.
Both are now executed by the step-9 driver (§5), whose tape shows the release firing exactly on the
deadline with `purpose=2 result=2 token=1` on the wire and the ledger deliberately unmoved.

---

## 8. Artifacts written by this step

* `/home/raychill/FixedWing_Vision_Landing/outputs/phase5_g005_construction/step9_downstream_observation.md` (this file)
* `/home/raychill/FixedWing_Vision_Landing/PX4-Autopilot/test/phase5_g005_consumer_boundary_driver.cpp` (test-only; sha256 above)
* `/home/raychill/FixedWing_Vision_Landing/outputs/phase5_g005_construction/step9_logs/` —
  `consumer_boundary_run.log`, `consumer_boundary_build.log`, `consumer_boundary_stderr.txt`,
  `consumer_boundary_commands.json`, `run_consumer_boundary.py`,
  `reserved_vision_run.log`, `g005_lifecycle_run.log`, `g005_lifecycle/*.log`,
  `step8_matrix_rerun.log`, `full_chain_run.log`,
  `reserved_vision_harness_build/{build_ledger.txt, reserved_vision_harness, *.log}`,
  `step9_prod_*`, `step9_probe_*`, `step9_summary.json`, `step9_commands.txt`, `step9_commands.json`

Not written or modified: `outputs/phase5_g005_construction/execution_record.md`; any file under
`PX4-Autopilot/src/`; any file under `ros_ws/`.

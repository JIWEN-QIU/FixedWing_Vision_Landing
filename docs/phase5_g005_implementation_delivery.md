# Phase 5 G005 — implementation delivery, patches and hardware migration

Task `5ddd7441-99dc-4946-b2f4-f7a14e4ce1af` (goal G005, revision 94).
Authority: the Bridge execution-phase confirmation receipt, approval_id
`7e285a83-fd8d-4abd-8b1a-d5045d58da4a`, plan_digest
`6766b8b53a9005d28355a70bde59cc838a930817bf0b99cfb69427b8d1e59989`.

Objective implemented: a separate Phase 5 lifecycle around the unchanged Phase 3 vision and
wheel-heading path, with PX4 as the sole final wheel-control publisher.

This document is step 12. It lists the patches file by file, the reverse patch and rollback, the
generated-code and firmware-compile impact, the command and result record, the findings this round
produced, and the hardware migration plan with its Phase 3 regression checklist.

**Nothing here was run on SITL, on a real aircraft, or against a snapshot.** Every command below is a
host-side build, unit suite or source check.

---

## 1. What is claimed and what is not

Claimed, by execution on this machine:

* The arbiter's pre-change behaviour is preserved: with no Phase 5 facility attached, the pre-change
  arbiter and the tree under test emit byte-identical traces, cycle for cycle, over the differential
  battery in `phase5_phase3_differential_test.py`. That is the precisely-scoped statement —
  `Phase5Rollout` is Phase 5 code, and what the differential proves is that a flight without the
  facility cannot tell the two builds apart.
* The wheel controller's Phase 3 behaviour is preserved by execution, not by reading: the same
  harness source compiled against both trees (`phase5_phase3_wheel_differential_harness.cpp`) emits
  byte-identical traces over battery A–E. The differential is also proven non-vacuous and sensitive.
  What that measurement isolates — and it is a difference the rework found rather than one it made —
  is recorded in §9.6.
* The **modified** translation units behave identically across the change, by execution rather than
  by reading. `Phase5Phase3FullTreeDifferentialTest` stages the complete pre-change module tree —
  every changed file replaced by the copy preserved at step 1, whole module directories copied so the
  sibling headers resolve — compiles the production navigator-landing-binding driver against both
  trees, and gets byte-identical traces: 1698 checks, 0 differing lines, 0 failures. The battery
  reaches `manager_` 20, `adapter_` 23, `rollout_` 18, `heading_` 196, `frame_` 18, `accept_` 144,
  `refuse_` 225 and `fault_` 438, so `FixedWingModeManager`, `WheelController`, the semantic adapter
  and the heading judgement all executed in both builds. A third build against the same staging with
  one substitution in an untouched file proves the comparison is sensitive to the source it compiles.
  §9.8, **as corrected in §10.3**. The correction matters and is not cosmetic: this bullet previously
  listed `FixedwingAttitudeControl` among the units that executed, and the execution round found that
  it does not. Its translation unit is compiled into the battery but every use of it sits behind
  `#if defined(PHASE5_FULL_CHAIN_CODEC)`, which the whole-tree builds never define, so a stub with
  matching symbols would link and trace identically. What is proven for that file is that it
  *compiles* against the staged tree, not that it ran.
* Phase 3's own vision, guidance, semantic-adapter and wheel-controller source is preserved by the
  pinned Phase 3 suites, which still assert their original facts against the tree under test, and by
  the source assertions in the reserved-vision suite (`reset_integrator` still one definition with its
  three original callers, the Phase 5 clear a third thing rather than a replacement).
* The Phase 5 wheel-consumer registration facility behaves as the plan requires over the scenarios in
  `phase5_reserved_vision_production_test.py` and `phase5_consumer_rebuild_proof_test.py`.
* The firmware compiles with the changes in place (`make px4_sitl_default`, cwd
  `/home/raychill/FixedWing_Vision_Landing/PX4-Autopilot`).
* The Phase 5 acceptance gate `scripts/verify_phase5.py` accepts the tree, with the G001 waiver
  fingerprint byte-identical to the reviewed one.

Not claimed: that Phase 5 has flown, that the alignment or rollout behaviour is correct in flight,
that hardware acceptance has happened, or that any G005 risk has been eliminated. VM simulation and
hardware acceptance remain separately authorised by the operator.

Also not claimed, and reported instead: two of the pinned suites —
`phase5_landing_full_chain_test.py` and `phase5_navigator_landing_binding_harness.cpp` — are **not**
byte-for-byte identical to their step-1 copies. Both edits are additive, neither weakens coverage, and
both are forced by review findings F3 and F4; but "keep existing tests byte-for-byte" is what this
goal was told, so satisfying those findings and that constraint cannot both be done. The exact diffs
and the argument are in **§9.9**, and the resolution is an operator decision, not one this document
takes for itself. The other three pinned suites, and the G001 exemption, are byte-for-byte
unchanged.

---

## 2. Forward patch, file by file

`outputs/phase5_g005_implementation/patches/forward.patch` — 11 files, 2515 diff lines, generated as
`baseline → working tree`. Verified by execution: applied to a copy of
`outputs/phase5_g005_implementation/baseline/`, it reproduces every one of the eleven files
byte-identically (`cmp` clean, no mismatch reported).

The counts in §2.1–§2.8 below are the **rework** counts, taken from the regenerated patch. The
regeneration command was `bash outputs/phase5_g005_implementation/commands/rework/regen_patches.sh` (per-file `diff -u -L a/<rel> -L b/<rel>`,
sorted by path), verified twice by execution: forward onto the baseline copy, reverse onto a copy of
the eleven working files, `cmp` clean in both directions against all eleven. Earlier revisions of
this document carried 10 files / 2177 lines; the rework added one changed file (§2.10) and re-grew
the six files the rework touched, so the old per-file counts in those subsections are superseded by
the numbers now in their headings.

The baseline is the pre-change lock recorded in
`outputs/phase5_g005_implementation/baseline_record.md`, taken before any source file in this
repository was modified.

### 2.1 `PX4-Autopilot/msg/LandingGearWheel.msg` (+29, no removals)

Appended only, so every pre-existing field keeps its number and its meaning:

| Added | Kind | Default / meaning |
|---|---|---|
| `WHEEL_CONSUMER_PURPOSE_{LEGACY=0,PHASE5_VISION=1,PHASE5_CLEANUP=2}` | constants | `LEGACY` is what a frame nobody stamped reads as |
| `WHEEL_CONSUMER_RESULT_{NONE=0,NOT_OWED=1,COMPLETED=2}` | constants | `NONE` is "this frame carries no report" |
| `uint8 wheel_consumer_purpose` | field | 0 on every frame the consumer does not produce a report for |
| `uint64 wheel_consumer_owner_token` | field | 0 |
| `uint64 wheel_consumer_process_id` | field | 0 |
| `uint32 wheel_consumer_instance` | field | 0 |
| `uint8 wheel_consumer_owner` | field | 0 |
| `uint8 wheel_consumer_result` | field | 0 |

Entry point: none. The consumer fills these from the facility's own records, never from a value it was
handed (`FixedwingAttitudeControl::run_phase5_wheel_consumer`).

### 2.2 `PX4-Autopilot/msg/Phase5RolloutStatus.msg` (+73, no removals)

Appended only. Adds one reason token, three `FRAME_PURPOSE_*`, thirteen `REGISTRY_REFUSED_*`, seven
`OBLIGATION_*`, and the telemetry fields `frame_purpose`, `ownership_allocated`, `ownership_refused`,
`ownership_token`, `registry_refusal`, `registry_obligation`, `registry_fault`, `registry_residue`,
`registry_process_id`, `registry_consumer_instance`, `registry_rebuild_sequence`,
`registry_last_change_us`.

`REASON_OWNERSHIP_REFUSED = 15` is added last on purpose: a reader that knows only the first fifteen
reasons reads the new one as unrecognised rather than as one of them.

Entry point: `FixedWingModeManager::publish_phase5_rollout_status`. `frame_purpose` and
`ownership_token` are stamped only when the arbiter owns the wheel; the rest are neutral otherwise.

### 2.3 `PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/Phase5Rollout.h` (+441)

The facility's declaration, inside the existing header because the header's include set is pinned to
exactly `{"<cmath>", "<cstdint>", '"Phase5Rollout.h"'}` and no new header may be introduced.

Added types: `FramePurpose`, `ConsumerRegistration`, `WheelObligation`, `RegistryRefusal`,
`CleanupResult`, `OwnershipBinding`, `CleanupReceipt`, `RegistrationSnapshot`,
`registrationUnchanged()`.

Added class `Phase5WheelConsumerRegistry`, with entry points `settleProcessIdentity`,
`beginConsumer`, `consumerInitialised`, `retireConsumer`, `reserveVision`, `consumeVision`, `markOwed`,
`completeCleanup`, `recordReceipt`, `offerRebuildProof`, `snapshot`, `latchFault`, and read-only
accessors (`processId`, `consumerInstance`, `registration`, `obligation`, `ownerToken`, `faulted`,
`residueMarked`, `rebuildProofHeld`, `allocations`, `retiredCount`, `rebuildSequence`, `lastChangeUs`,
…), the three token-printing statics, and the bounds `kMaxRetiredRecords = 4`.

### 2.4 `PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/Phase5Rollout.cpp` (+754, −12)

The facility's implementation, and the arbiter changes that use it.

*Added*: the process-global `phase5WheelConsumerRegistry()` accessor; every method above; the arbiter
helpers `markRegistryOwed`, `markRegistryFault`, `stampPurpose`; the initialisation and
`settleProcessIdentity` wiring; the `reserveVision` call site; the owed-graduation and fault
graduation on the branches that retire the latch.

The single removed line is the only pre-existing statement this goal edits anywhere in the arbiter:

```diff
-if (evidence_usable && !inputs.manual_override) {
+if (evidence_usable && !inputs.manual_override && inputs.phase5_registry != nullptr) {
```

That is the R5 correction. With no facility attached — which is every Phase 3 flight — the term is
false-as-absent and the branch is the branch it always was. This is the only place a pre-existing
Phase 5 condition gained a term; it is a *narrowing* on the Phase 5 path, not a new rejection for a
Phase 3 request, and the differential below is what asserts the Phase 3 side of that.

### 2.5 `PX4-Autopilot/src/modules/fw_mode_manager/FixedWingModeManager.hpp` (+17) and `.cpp` (+134)

Entry points: `update_phase5_rollout` gains the registry attachment
(`settleProcessIdentity(_px4_boot_nonce)` and `inputs.phase5_registry = &phase5WheelConsumerRegistry()`);
new `raise_phase5_rollout_alarms`, `settle_phase5_wheel_ledger`, `phase5_rollout_wheel_publisher`,
`publish_phase5_rollout_wheel_control`, and the extended `publish_phase5_rollout_status`.

`settle_phase5_wheel_ledger` reads the receipt route under a `RegistrationSnapshot` pair bracketing
the field fill and refuses to close unless `registrationUnchanged(before, after)`, then takes the
rebuild-proof route under its own snapshot pair, gated on `registry.rebuildProofHeld()`. The Manager
never learns a consumer instance from a receipt.

The alarm goes out on its own carrier: `events::send(ID("fixedwing_position_control_p5r_wheel_ownership_fault"), Log::Emergency, …)`
plus `PX4_ERR(… refusalToken(faultReason()))`, because `phase5_rollout_status` is ULog-only and a field
nobody can see is not an alarm.

### 2.6 `PX4-Autopilot/src/modules/fw_att_control/FixedwingAttitudeControl.hpp` (+86) and `.cpp` (+285, −1)

Entry points: the member `runwaytakeoff::Phase5WheelConsumerRegistry *_phase5_registry{nullptr}`; the
constructor registration (`beginConsumer` + `settle_phase5_registration`); the destructor/exit
revocation (`retireConsumer`, then `nullptr`); `settle_phase5_registration` (clears the Phase 5-owned
state *before* `consumerInitialised`, then forgets `_phase5_had_ownership`/`_phase5_owned_token`); and
`run_phase5_wheel_consumer`, which reads `phase5_rollout_status`, refuses `LEGACY` and zero tokens,
refuses frames older than `kRunwayControlFreshnessUs`, consumes `PHASE5_VISION`, and on
`PHASE5_CLEANUP` performs the complete clear only when it had ownership of exactly this token, then
reports a receipt built from the facility's records.

### 2.7 `PX4-Autopilot/src/modules/fw_att_control/fw_wheel_controller.h` (+32, −3)

`fw_wheel_controller.cpp` is **unchanged** — the forward patch does not touch it.

The three private fields this goal's cleanup has to restore are given their starting values, so that
"restore the initial values" is a statement about the class rather than about a literal repeated in a
second place:

```diff
-	float _last_output;
-	float _integrator;
-	float _body_rate_setpoint;
+	float _last_output{0.f};
+	float _integrator{0.f};
+	float _body_rate_setpoint{0.f};
```

Added entry point, public:

```cpp
void clear_phase5_owned_state() { _last_output = 0.f; _integrator = 0.f; _body_rate_setpoint = 0.f; }
```

`reset_integrator()` is untouched (`void reset_integrator() { _integrator = 0.f; }`, one definition, one
field) and keeps its three Phase 3 callers. `clear_phase5_owned_state()` has exactly two callers, both
in `FixedwingAttitudeControl.cpp` (init and the Phase 5 cleanup branch). The invalid-input branch of
`control_bodyrate()` still returns the last output, unchanged.

### 2.8 `PX4-Autopilot/test/phase5_landing_full_chain_test.py` (+14, −1) — the one pre-existing file this goal rewrites

The file carries two independent edits, and they are deliberately recorded as two.

**(a) The mutation payload.** It changes the *injected source text* of one entry in the suite's
mutation table, `the_obligation_is_dropped_on_the_inactive_branch`.

The table's contract is that each mutant payload must compile against the source it mutates and then
fail a check by name. The payload replaced a block that dropped the carried obligation and, in doing
so, also dropped the declaration of `was_latched`; the ledger tell this goal adds a few lines below
that block reads `was_latched`, so the unmodified payload no longer compiles and the mutant would
prove nothing. The payload now re-declares `was_latched = false` after dropping the obligation, which
is what the pre-fix code meant: before this goal there was no ledger to be told, so a mutant that
reproduces the pre-fix behaviour has to drop the tell as well as the obligation.

Rejected alternative, recorded because it is the tempting one: rewriting the production condition to
`state.neutral_owed || state.reset_pending || state.cleanup_fault` so that the unmodified payload
compiles again. It is behaviour-equivalent — `markOwed` only graduates `POSSIBLY_OWNED`/`ACTIVE` and
never restamps, and every branch that retires the latch either sets `reset_pending` or has already
graduated the obligation on the cycle it did so — but it is a firmware rule shaped by a test probe's
payload, and it would have hidden the deviation in the arbiter instead of leaving it visible in the
probe where it belongs.

**(b) One added check name, in the rework.** The rework added
`full_chain_the_wheel_consumer_is_registered` to the group
`test_the_original_wheel_controller_acted_on_the_wire_heading`. Unlike (a) this *does* change the check
count: the harness now emits 62 checks where it emitted 61. It is stated here rather than folded into
(a) because it is a different kind of change with a different justification.

The reason is a real regression the rework introduced and then closed, and the record of it is the
point. Moving `beginConsumer` out of `FixedwingAttitudeControl`'s constructor into its first `Run()`
(§9, finding F4) means the harness — which constructs its attitude controller by hand at one point and
first runs it at a later point — was running a vision cycle *before* any `Run()` had registered the
consumer. `reserveVision` then refused with `REGISTRY_REFUSED_NO_CONSUMER`, the arbiter fell back to
the native path, and seven downstream checks failed; `post_change/full_chain_27.log` is that failing
run, kept as the evidence. The production aircraft does not have this ordering — `fw_att_control` runs
continuously from module init, long before any landing — so this was a harness artefact and not a
firmware risk, which is exactly why the honest fix is to make the harness's own precondition explicit
rather than to move `beginConsumer` back.

The added check asserts that precondition, and it is placed *after* the handoff rather than at
construction time because `settleProcessIdentity` runs on the boot nonce the handoff carries, so
before the handoff the registry legitimately reports `process_id = 0`. It asserts a fact about the
production path — that a running attitude controller is registered and grantable — and the checks that
follow it now rest on something stated rather than assumed.

### 2.9 Files the patch does **not** touch, and why

| File | State |
|---|---|
| `src/modules/fw_att_control/fw_wheel_controller.cpp` | unchanged |
| `src/modules/fw_att_control/CMakeLists.txt` | unchanged |
| `src/modules/fw_mode_manager/runway_takeoff/CMakeLists.txt` | unchanged |
| `msg/FixedWingRunwayControl.msg` | unchanged |
| `src/modules/fw_mode_manager/runway_takeoff/{GroundAlignment,RunwayTakeoff}.*` | unchanged |
| `test/phase5_rollout_snapshot_test.py`, `phase5_neutral_reset_composition_test.py` | unchanged (pinned) |
| `test/phase5_navigator_landing_binding_harness.cpp` | **no longer unchanged** — the rework added the wheel-consumer precondition cycle (§2.10) |

New files, not diffs — carried whole by the patch set:

| New file | Purpose |
|---|---|
| `test/phase5_reserved_vision_harness.cpp` | 17 scenarios / 276 checks: reservation, consumption, receipt, refusal coverage |
| `test/phase5_reserved_vision_production_test.py` | the driver for the above, plus source-side assertions on the production wiring |
| `test/phase5_consumer_rebuild_proof_harness.cpp` | 8 scenarios / 152 checks: rebuild closure, the wrong closures, restart |
| `test/phase5_consumer_rebuild_proof_test.py` | the driver for the above |
| `test/phase5_phase3_differential_harness.cpp` | the fixed arbiter battery run against both source trees |
| `test/phase5_phase3_differential_test.py` | the differential: pre-change sources vs tree under test, byte-identical traces |
| `test/phase5_phase3_wheel_differential_harness.cpp` | **added by the rework** — the fixed wheel-controller battery, compiled against both trees (§9) |

The last entry is the rework's answer to the review finding that the differential compared only
`Phase5Rollout.cpp`. §9 records what the rework could and could not make executable.

`test/phase5_registry_harness.cpp` is a superseded first draft from this round: a single grouped
harness (groups `vision` and `rebuild`) that the two per-suite harnesses above replaced. It compiles
the production arbiter and no suite references it, so it verifies nothing as it stands. It is
**retained rather than deleted** because the PX4 submodule has it untracked, so removing it would be
irreversible; it should be deleted in review or, if wanted, deleted by the reviewer. It is inert: no
suite enumerates the test directory, so its presence changes no result.
### 2.10 `PX4-Autopilot/test/phase5_navigator_landing_binding_harness.cpp` (+24, no removals)

Added by the rework, and the only file that moved from "unchanged (pinned)" to changed. It is the
harness half of the regression recorded in §2.8(b): the same missing precondition, in the second
suite that drives the arbiter by hand.

The insertion is one call plus one assertion, placed after the handoff that opens the landing session
— deliberately *after*, because `settleProcessIdentity` reads the boot nonce the handoff carries, so a
registration check placed before it sees `process_id = 0` and fails for the wrong reason; that was
measured, not reasoned about, on the first attempt. The check is:

```c
fullChainWheelCycle(kFullChainVehicleYawRad);   // the attitude controller's first Run()
...
check("full_chain_the_wheel_consumer_is_registered",
      registered.registration == CONSUMER_GRANTABLE && ... );
```

It asserts the same production fact as the added check in §2.8(b), and it is asserted rather than
assumed because every later check in this harness depends on it: the arbiter can only reserve the
wheel against a consumer that has registered. The 24 added lines are the call, the snapshot, the
check, the comment explaining why the placement is where it is, and one blank line. The plan's
`+24` is the correct count; an earlier revision of this section said `+23` because a `grep '^+[^+]'`
count drops the bare `+` line. §9.9 had it right.

---

## 3. Reverse patch and rollback

`outputs/phase5_g005_implementation/patches/reverse.patch` — 2515 lines, generated as
`working tree → baseline`. Verified by execution: applied to a copy of the eleven current files, every
one matches `outputs/phase5_g005_implementation/baseline/…` byte-identically.

Rollback to the pre-change state is therefore: apply `reverse.patch`, then delete the seven new files
in §2.9. Both directions are byte-exact and were proved by `cmp`, not by inspection.

The baseline itself is retained: `outputs/phase5_g005_implementation/baseline/` holds full pre-change
copies of all eighteen in-scope files with their own `baseline_manifest.txt`.

---

## 4. Generated-code and firmware-compile impact

* uORB generated code. Both messages only gained fields, so the generated structs grow and
  `build/px4_sitl_default/uORB/topics/{landing_gear_wheel,phase5_rollout_status}.h` carry the new
  fields and constants (`WHEEL_CONSUMER_PURPOSE_PHASE5_CLEANUP` etc. are present). A tree builds its
  own generated headers, so there is no mixed-layout case inside one tree.
* MAVLink. Neither topic is referenced anywhere under `src/modules/mavlink/`, so neither is streamed,
  and the custom MAVLink message set (`GROUND_ALIGNMENT_REQUEST`/`STATUS`) is not touched. There is no
  GCS-visible wire change.
* Message CRC / compatibility. Custom MAVLink CRCs are unaffected because no MAVLink message changed.
  The uORB message CRC of the two topics does change; that is internal to the tree.
* Compile surface. One pre-existing statement changed (§2.4), three field declarations gained
  initialisers (§2.7), everything else is additive. `fw_wheel_controller.cpp` and both
  `CMakeLists.txt` files are untouched, so no translation unit, no build source list and no link line
  changes.
* The firmware build is recorded in §5 with its real cwd. It is the compile evidence for this change;
  no other claim of "it builds" is made.

---

## 5. Command and result record

Every row is the command as it was actually run. cwd is the recorded working directory at invocation.

### 5.1 The firmware build

| cwd | argv | exit | result |
|---|---|---|---|
| `/home/raychill/FixedWing_Vision_Landing/PX4-Autopilot` | `[make, px4_sitl_default]` | 0 | 11 ninja steps to `bin/px4`; incremental, duration not captured |

The build is the compile evidence for this patch set, and it recompiled exactly what the change touched:
step 2 rebuilt `Phase5Rollout.cpp.o` — the arbiter's one changed statement — and step 3 relinked
`librunway_takeoff.a`; steps 7 and 9 recompiled `logger.cpp` and `mavlink_messages.cpp`, the two
translation units in the build that include the grown uORB generated headers; step 11 relinked `bin/px4`.
Every other object was already newer than its source (`FixedWingModeManager.cpp.o` 23:16:25 vs source
23:16:14; `FixedwingAttitudeControl.cpp.o` 23:19:14 vs source 23:19:09), so nothing was skipped by a
stale timestamp. The raw log and the cwd/argv/exit record are
`outputs/phase5_g005_implementation/commands/px4_sitl_default.{stdout,command}.txt`. The build's duration
was not captured — it was started detached — and is deliberately left unstated rather than estimated.

The build did **not** shift the SDF triad. Re-read afterwards, the combined hash is still
`8e894adefd10e5bf38ba64cf03c4e66e3aafbb4590ced42227c345aa219f158f` and `.sdf` and
`.sdf.last_generated` are still byte-identical to each other at `833e52ef…`, so the overwrite protection
is intact for the next build and the two SDF pins in §5.6 are untouched by this command.

### 5.2 The Phase 5 acceptance gate

| cwd | argv | exit | result |
|---|---|---|---|
| `/home/raychill/FixedWing_Vision_Landing` | `[python3, scripts/verify_phase5.py, --evidence-dir, outputs/phase5_g005_review]` | 0 | `aggregate_acceptance.accepted: true`, no reasons; 19/19 Phase 5 modules green, 435 tests |

The report is `outputs/phase5_g005_review/report.json`, schema `phase5_verification_report/v1`, generated
`2026-10-09T06:46:17Z`. Of the nine fixed entrypoints, eight exit 0 and only
`px4_phase3_ground_alignment_state` exits 1 — the waived one — with
`px3_state_raw_exit_code_nonzero: true` recorded rather than hidden, and `waived_failures_still_visible`
carrying the two documented classification reasons. The 19 discovered Phase 5 modules all report
`acceptable` with the per-module counts in the driver records; the three messages of this change are
covered by `phase5_reserved_vision_production_test` 17, `phase5_consumer_rebuild_proof_test` 15 and
`phase5_phase3_differential_test` 14.

The gate records each entrypoint's own cwd, argv, exit code and raw stdout/stderr bytes, and runs every
discovered Phase 5 module through an independent driver that counts loaded tests. Evidence bundle:
`outputs/phase5_g005_review/`.

### 5.3 The three new production-path scripts

| cwd | argv | exit | result |
|---|---|---|---|
| `/home/raychill/FixedWing_Vision_Landing` | `[python3, PX4-Autopilot/test/phase5_reserved_vision_production_test.py]` | 0 | 17 tests, OK, 3.521 s |
| `/home/raychill/FixedWing_Vision_Landing` | `[python3, PX4-Autopilot/test/phase5_consumer_rebuild_proof_test.py]` | 0 | 15 tests, OK, 1.515 s |
| `/home/raychill/FixedWing_Vision_Landing` | `[python3, PX4-Autopilot/test/phase5_phase3_differential_test.py]` | 0 | 14 tests, OK, 2.368 s |

Each was run standalone with the pinned argv, and the same three modules were also run a second time by
the gate's independent driver in §5.2, which counts loaded tests rather than trusting the module's own
summary line; the counts agree in both places. Raw stdout, stderr and `*.command.txt` for each are in
`outputs/phase5_g005_implementation/commands/`.

### 5.4 The pinned pre-existing suites

| cwd | argv | exit | result |
|---|---|---|---|
| `/home/raychill/FixedWing_Vision_Landing` | `[python3, PX4-Autopilot/test/phase5_rollout_snapshot_test.py]` | 0 | 19 tests, OK, 1.113 s |
| `/home/raychill/FixedWing_Vision_Landing` | `[python3, PX4-Autopilot/test/phase5_neutral_reset_composition_test.py]` | 0 | 20 tests, OK, 11.597 s |
| `/home/raychill/FixedWing_Vision_Landing` | `[python3, PX4-Autopilot/test/phase5_landing_full_chain_test.py]` | 0 | 27 tests, OK, 267.503 s |

Each of the three was run standalone with the pinned argv, not only through the gate's driver, so the
recorded exit code is the interpreter's own. Raw stdout and stderr and a `*.command.txt` naming the cwd,
argv, exit code and duration for each are in `outputs/phase5_g005_implementation/commands/`. These
counts agree with the gate's independent driver runs in §5.2 — 19, 20 and 27 in both places — and they
are the Phase 3 differential reference: the third of them is the suite whose mutation probes pin the
arbiter to the pre-change trace. Its 267 s are the cost of compiling a fresh harness per mutation, which
is why it is the slowest of the three and why the gate's own run of it is not a substitute for this one.

### 5.5 The Phase 5 ROS suites

| cwd | argv | exit | result |
|---|---|---|---|
| `/home/raychill/FixedWing_Vision_Landing` | `[python3, -m, unittest, discover, -s, ros_ws/src/phase5_landing_heading/tests, -p, test_*.py]` | 0 | 133 tests, OK |

`PYTHONPATH=/opt/ros/noetic/lib/python3/dist-packages`. Per module: `test_phase5_heading_gate` 52,
`test_phase5_landing_heading_wiring` 40, `test_phase5_phase3_isolation` 16,
`test_phase5_landing_heading_lifecycle` 15, `test_phase5_bridge_adapter_contract` 10. Evidence:
`outputs/phase5_g005_review_ros/`.

### 5.6 The Phase 3 waiver fingerprint, re-read from the tree

| part | sha256 | reviewed pin | match |
|---|---|---|---|
| `PX4-Autopilot/test/phase3_ground_alignment_state_test.py` | `9dc5f72e23002bcb4a9dd313b0ad2098ff46a2d0199add9bc35c2d3df53e9aab` | same | yes |
| `phase3_steerable_plane.sdf` | `833e52ef4b7f76b7dfe272445f27af248862640b0a6ae501465a183ed6449df3` | same | yes |
| `phase3_steerable_plane.sdf.last_generated` | `833e52ef4b7f76b7dfe272445f27af248862640b0a6ae501465a183ed6449df3` | same | yes |
| gazebo submodule revision | `8b972f4360f4db8327932ee134383baa6b15dd2c` | same | yes |

The continuing waiver covers exactly `{"ran": 27, "failures": 3, "errors": 0, "skips": 0}` and is not
expanded. A new failure or new drift blocks.

---

## 6. Findings this round

### 6.1 A silently unclosable obligation after a second rebuild — found and fixed

Found by writing the rebuild suite, not by reading the code. Two object rebuilds inside one open
obligation, before the Manager reads the first proof, used to leave the ledger in a state no route
could discharge: `offerRebuildProof` refused the held proof because it named an object that was no
longer live, the receipt route needs the binding's instance to be the live one which a rebuild ends,
and `reserveVision` refused a new owner over the still-open obligation. Nothing faulted, nothing
alarmed, and `phase5_rollout_status` would have shown a flight with no nose-wheel steering and no
reason for it — which is the one outcome the facility is not allowed to produce.

Fixed by a new branch in `Phase5WheelConsumerRegistry::consumerInitialised`: when a proof is already
held and it names an instance that is not the live one, the ledger latches
`REGISTRY_REFUSED_STALE_INSTANCE` and forbids a new owner. Rejected alternatives, recorded in the
source comment: overwriting the proof onto the newest instance, and accepting a proof about a replaced
object. Both re-bind the obligation to a consumer that did not exist when the heading was reserved,
which is the attribution error the whole state exists to prevent.

This is a behaviour the plan's steps 6 and 9 require to be faulted, and it is exercised by
`second_rebuild_before_the_proof_is_read` in `phase5_consumer_rebuild_proof_harness.cpp`.

### 6.2 The hardware tree cannot take this patch set as it stands

`PX4-Autopilot-hw-phase34/` is the hardware-side PX4 checkout. Its provenance, read from the tree
itself rather than assumed: an independent clone (its `origin` is this repository's `PX4-Autopilot`
directory) on branch `codex/phase34-shared-rudder-wheel`, at commit `8150bce48f` ("Restore NxtPX4
supply health checks", 2026-09-12), working tree clean, with commits for `NxtPX4 Phase 3 hardware
firmware prerequisites` and `shared rudder wheel servo output`, the Phase 3 airframe
`22000_gazebo-classic_phase3_steerable_plane`, and NxtPX4 board targets (`boards/nxt-v1`,
`boards/nxt-dual`).

Two facts settle the migration question:

1. The hardware branch's HEAD is a **descendant** of this repository's PX4 submodule HEAD
   `d2da5c6aff` ("Add Phase 4 native handoff recovery controls") and of the frozen Phase 3 commit
   `655c776` named in `docs/phase3_hardware_migration.md`.
2. The Phase 5 lineage exists **only as uncommitted changes in this VM's submodule working tree** —
   76 dirty paths at submodule HEAD `d2da5c6aff`. It was never committed on any branch.

Comparing the hardware tree with the VM baseline, file by file:

| File | Hardware tree vs VM baseline |
|---|---|
| `msg/FixedWingRunwayControl.msg` | identical |
| `msg/LandingGearWheel.msg` | identical |
| `src/modules/fw_att_control/fw_wheel_controller.{h,cpp}` | identical |
| `src/modules/fw_att_control/FixedwingAttitudeControl.{hpp,cpp}` | identical |
| `src/modules/fw_mode_manager/FixedWingModeManager.{hpp,cpp}` | **differ** |
| `msg/Phase5RolloutStatus.msg`, `runway_takeoff/Phase5*.{h,cpp}` | **absent** |

The wheel path, the wheel controller, the attitude controller and the Phase 3 message layout are
byte-identical to the baseline, which is the good half of the news: the Phase 3 regression
preconditions hold on the hardware tree by construction.

The bad half: the hardware tree has **no Phase 5 lineage at all**. It is missing every Phase 5 header
and source, the `phase5_*` messages, and 659 lines of pre-existing Phase 5 work inside
`FixedWingModeManager.cpp` (and its header) — evidence admission, landing plan, session record,
mission overlay, navigation — that this goal did not write and that this goal's plan does not
authorise migrating.

Consequence, and it is not a matter of patch fuzz. `forward.patch` is expressed against the VM
baseline. The consumer's own side of it cannot even compile on the hardware tree: the patch adds
`#include "../fw_mode_manager/runway_takeoff/Phase5Rollout.h"` and
`#include <uORB/topics/phase5_rollout_status.h>` to `FixedwingAttitudeControl.hpp` and a
`phase5_rollout_status_s` read to the `.cpp`, and the hardware tree has neither the header nor the
message. The Manager's side references the same Phase 5 modules. So the choice is not "apply the
patch or not" but "bring the Phase 5 baseline to the hardware tree first, or do not" — and bringing
it is a different, larger piece of work than this goal's approved incremental change. **This is a
conflict to report, not to resolve by expanding scope** — see §7.2.

### 6.3 The post-landed camera-view question

The plan's constraint is that if the post-landed camera view cannot support the unchanged algorithm,
the concrete incompatibility must be recorded and an explicit design decision requested instead of
self-remediation. Nothing in this round produced evidence either way, because nothing here ran the
camera: the whole delivery is host-side. The question therefore remains open and is carried into §7.3
as a precondition for hardware work, not as something this document decides.

---

## 7. Hardware migration plan

### 7.1 What can migrate now

Nothing, in the sense the plan intends, until §7.2 is decided. What is ready is the *material*: a
byte-exact forward patch, a byte-exact reverse patch, a full pre-change copy of every touched file, a
Phase 3 regression checklist (§7.4), and the two-way verification that the patches are exact.

### 7.2 The blocker, stated precisely

The hardware tree predates Phase 5. This goal's approved scope is an incremental change to a tree that
already has Phase 5. Bringing the hardware tree up to a Phase 5 baseline is a different, larger piece
of work that this plan's constraints explicitly exclude ("This goal may not expand its approved
scope", "take only the reviewed incremental patches, never a whole-directory overwrite", and the
requirement to report conflicts rather than change scope).

The decision required is the operator's, and the options are in the accompanying structured report.
Until it is made, no firmware for the aircraft should be produced from this patch set.

### 7.3 Preconditions before any hardware write

1. The §7.2 decision, and whatever authority governs the Phase 5 baseline on the aircraft.
2. Board target identified. Until the real flight-controller board is named, no target is built,
   flashed, or claimed.
3. The frozen Phase 3-only firmware source restored from the accepted PX4 commit `655c776` with its
   recorded submodule versions (MAVLink `b72b9e85c1d81a1aef0adea55cd4593fbedaae97`), per
   `docs/phase3_hardware_migration.md` §2. The companion link's `development.xml` must come from the
   same frozen tree or the custom-message CRCs will not agree.
4. The post-landed camera-view question of §6.3 answered with evidence, since Phase 5's whole premise
   is that the unchanged Phase 3 vision algorithm can run on the post-landed view.
5. VM simulation and hardware acceptance authorised separately by the operator. This document
   authorises neither.

### 7.4 Phase 3 regression checklist, before and after migration

Run before the migration to establish the state, and again after, on the same tree:

| # | Check | Command | Pass condition |
|---|---|---|---|
| 1 | Waiver fingerprint unchanged | `sha256sum` the four pinned artifacts | all four equal §5.6 |
| 2 | Phase 3 state suite signature | `[python3, PX4-Autopilot/test/phase3_ground_alignment_state_test.py]` | exactly `{"ran": 27, "failures": 3, "errors": 0, "skips": 0}`, no new failure id |
| 3 | Phase 3 protocol suite | `[python3, PX4-Autopilot/test/phase3_ground_alignment_protocol_test.py]` | exit 0, 4 tests OK |
| 4 | SDF triad mutated? | the combined-hash command in `CLAUDE.md` | equals the frozen triad hash; `.sdf == .last_generated` |
| 5 | Repo contract suites | `[python3, -m, unittest, discover, -s, tests]` | exit 0 |
| 6 | Phase 3 ROS suites | `[python3, -m, unittest, discover, -s, ros_ws/src/<pkg>/tests]` for the six gated packages | exit 0 each |
| 7 | Phase 3 behaviour, cycle by cycle | `[python3, PX4-Autopilot/test/phase5_phase3_differential_test.py]` | byte-identical traces between pre-change and post-change sources |
| 8 | No Phase 3 request gained a rejection | `phase5_phase3_differential_test.py` isolation checks | `ok` on every Phase 3 scenario |

Check 7 is the load-bearing one: it is the only check that compares behaviour rather than reading
source. The rework widened it, because as first delivered it compiled only `Phase5Rollout.cpp` and
so compared less than this row claimed. It now runs two instruments: an *execution* differential over
`fw_wheel_controller.cpp` (the one changed translation unit that is both a Phase 3 execution path and
host-linkable) and a region-scoped *source* differential over the two changed translation units no
host binary can link — see §9.6 for exactly which of the three is executed and which is read. Both
must be re-run against the hardware tree's sources once §7.2 is decided.

---

## 8. Attribution

Historical attribution of the pre-existing reviewed baseline remains `attribution_uncertain`. This
document claims only the current verified state. It attributes no historical change to any goal, and
it does not rewrite the original approved handoff, the exact G001 waiver, or the G001–G004 checkpoint
bytes.

---

## 9. The rework round

Six review findings, all `major`, were returned against the state recorded in §1–§8. This section
records what changed for each, what was executed to support it, and what is left open. Everything
above has been regenerated against this state; where a count or a claim in §2–§7 no longer matched,
the section above was corrected rather than left standing.

### 9.1 F1 — the control frame was not bound to the status frame

*Finding*: the consumer registered its consumption from the independently-published
`phase5_rollout_status` (the old lines 257–299) but did the actual steering from the wheel frame read
much later (531–536), and then executed the original control branch unconditionally (548–590). No
shared token or frame identity joined the two, so a refused `consumeVision` did not stop the Phase 5
heading from being executed.

*Change*: the arbitration and the control frame are now joined by publication time.
`FixedwingAttitudeControl::run_phase5_wheel_consumer` computes
`const bool frame_bound = (runway_control.timestamp == status.timestamp);` and every Phase 5 decision
is conditioned on it. This is an exact identity rather than a heuristic: the manager writes both
frames in one `Run()` with one `now`, so a status whose stamp is not the stamp on the control frame
describes a frame this object is not holding. A Phase 5 vision status that is *not* frame-bound, or
that the ledger refuses, now takes a **refusal arm** that clears this object's Phase 5 claim and
releases the wheel — the wheel no longer steers on a heading the arbitration did not attribute.

A Phase 3 request is untouched: the frame-bound check is inside the `FRAME_PURPOSE_PHASE5_VISION`
branch, and a legacy-purpose status returns before it, so no Phase 3 request gained a rejection
condition. That is asserted by the differential's `PHASE3_*` scenario set, not by inspection.

### 9.2 F2 — no autonomous expiry

*Finding*: on a missing or stale status the consumer simply returned, and only the manager's CLEANUP
frame could clear it. Nothing held a lease deadline, so if the manager was late or the cleanup frame
was missed, the old heading stayed in the wheel. The harness called `markOwed` and `completeCleanup`
directly instead of exercising a real expiry.

*Change*: the consumer holds a lease. `_phase5_lease_deadline_us` is set to `now +
kRunwayControlFreshnessUs` on every accepted vision frame — deliberately the same bound the module
already uses to call a status stale, so a lease and a freshness check cannot disagree about the same
frame. The expiry is checked **before anything in the function can return**, which is what makes it
autonomous: no status at all, a status too old to act on, and a status naming no Phase 5 purpose are
exactly the three cycles the lease exists for. On expiry `release_phase5_wheel()` clears the
controller state and reports the result **on the frame that same cycle publishes**, so the receipt
and the act it attests travel together and cannot be read apart. `_phase5_lease_deadline_us` and
`_phase5_had_ownership` are reset on destruction, so a new instance does not inherit an earlier
flight's lease.

### 9.3 F3 — an OWED obligation could be revived by VISION

*Finding*: `advanceResetAcks` released the local cleanup hold on a stale heartbeat timestamp even when
the ledger still said the obligation was owed, and `consumeVision` allowed `OWED → ACTIVE`.

*Change*: both halves are now gated on the ledger. The stale-heartbeat discharge reads
`inputs.phase5_registry->obligation()` and keeps the hold while the ledger reports
`POSSIBLY_OWNED`, `ACTIVE`, `OWED` or `FAULT`; it is the ledger's answer that ends the hold, not the
heartbeat. `consumeVision` refuses `REGISTRY_REFUSED_OBLIGATION_OPEN` for an `OWED` obligation, with
the two closures the plan allows — a receipt from the owning instance, or a verified rebuild proof —
as the only routes out. Waiting cannot deadlock: what the consumer waits on is its own lease, which
runs out on a bound that depends on nothing in the manager, so the release happens on the first cycle
after the ledger agrees there is nothing left to close.

### 9.4 F4 — premature registration and an unconditional clear

*Finding*: the grantable registration was written from the constructor, before `init()` could fail,
and a full Phase 5 clear ran unconditionally with no residue gate, so an instance that had never held
Phase 5 ownership entered the new cleanup path.

*Change*: both moved behind `settle_phase5_registration()`, called once from the first `Run()`. The
constructor now only *reaches for* the registry; the instance is taken and the grant requested on the
first cycle the object is actually running. The reason is stated in the code: a consumer that is
grantable but never runs is exactly the state a heading is reserved into and never acted on, and the
ledger would then be describing a consumer that does not exist. `init()` is not the place either — it
returns before the work item is scheduled.

The clear is now conditional on `residueMarked()`, the *ledger's* record that a heading was reserved
in this process and no closure has been recorded since. With no such record there is nothing to
repair, and clearing would be this object reaching into controller state that no Phase 5 ownership
ever touched. `init()`'s failure path no longer revokes anything, because there is nothing to revoke.

This change caused the harness regression recorded in §2.8(b) and §2.10; both suites now assert the
registration as an explicit precondition.

### 9.5 F5 — the registry readers and writers were not serialized

*Finding*: only the sequence was atomic; the remaining snapshot fields were plain shared fields, and
`task_spawn` constructs the consumer object on a thread the ledger does not cover, so a construction-
time registration write could overlap the manager's queue access.

*Change*: the confinement is now asserted rather than assumed, and the single-writer property is
established by the F4 change. Every mutating entry point brackets itself exactly once with
`openSnapshot()` / `closeSnapshot()`, and `openSnapshot()` latches `REGISTRY_REFUSED_OVERLAP` if it
finds the counter already odd — so a second writer is *detected and latched*, not silently tolerated.
Combined with F4, no registry write happens from the constructor any more: the registration is
written from the first `Run()`, which runs on `wq:nav_and_controllers`, the same work queue the
manager's own cycles run on (`FixedWingModeManager.cpp:70`, `FixedwingAttitudeControl.cpp:46`). The
two objects are therefore confined to one thread and no lock is needed. `registrationUnchanged()`
requires an even `before.sequence`, so a pair containing a read the facility could not vouch for is
rejected rather than compared.

### 9.6 F6 — the Phase 3 differential did not cover the changed paths

*Finding*: `phase5_phase3_differential_test.py` compiled only `Phase5Rollout.cpp`. It did not cover
the modified `FixedWingModeManager`, `FixedwingAttitudeControl` or `WheelController`, and did not run
the original vision, the heading judgement or the `SemanticAdapter`; validity booleans were standing
in for the real path.

*What was added, and what it can and cannot be.*

1. **A real execution differential for `WheelController`** — `phase5_phase3_wheel_differential_harness.cpp`,
   one source compiled against both trees. This is the one Phase 5-changed translation unit that is
   also a Phase 3 execution path *and* is host-linkable, so it is the one that can be executed rather
   than read. Battery A–E produces byte-identical traces across the two trees; the differential is
   proven non-vacuous and proven **sensitive**, because the residue measurement (R0 vs R1) shows the
   two trees answering *differently* when the controller is constructed on non-zero storage. That
   difference is the finding: the pre-change controller's three state fields are uninitialised
   members, so a never-run controller's answer depends on what the storage happened to hold — the
   first draft of the battery disagreed between trees on sequences after the first for exactly this
   reason. The working tree declares those fields' starting values, which is strictly stronger, and
   the harness measures the difference rather than remarking on it.
2. **An execution differential over the whole production tree, later in this round.** The first
   version of this item compared `FixedWingModeManager.cpp` and `FixedwingAttitudeControl.cpp` as
   **source tape** rather than executing them, on the stated grounds that no host binary could link
   them. That ground was wrong, and the correction is recorded in §9.8: the navigator-landing-binding
   harness already links both translation units by compiling them against the repository's uORB stub
   headers, and the whole-tree differential staged the *preserved pre-change copies* of all eight
   changed files under it and got a byte-identical 1698-check trace. The tape comparison is retained
   as a second, independent check, not as the primary evidence.
3. **The ROS half** — the original vision, the heading judgement and the `SemanticAdapter` — is
   exercised by `phase5_landing_full_chain_test.py`, which runs the real bridge
   (`phase5_landing_heading_bridge.py`) with the real `px4_interface/scripts/semantic_adapter.py`
   behind it, end to end. That suite is green at 27 tests after the rework.

*Residual, stated rather than hidden.* At the point §9.6 was first written, the two uORB-dependent
translation units were compared as source tape and region structure rather than executed, and that
was recorded here as the one part of F6 the round did not claim to have closed. **It has since been
closed — see §9.8.** The residual that remains after §9.8 is narrower and is stated there: the
execution differential covers the two modules as the navigator harness drives them and as the
full-chain scenario drives them, not under the real SITL scheduler, and it is a host execution, so it
is not a SITL or aircraft pass.

### 9.7 Commands run for this round, with their real cwd and argv

| cwd | argv | result |
|---|---|---|
| `/home/raychill/FixedWing_Vision_Landing` | `python3 PX4-Autopilot/test/phase5_phase3_differential_test.py` | 27 tests, OK |
| `/home/raychill/FixedWing_Vision_Landing` | `python3 PX4-Autopilot/test/phase5_landing_full_chain_test.py` | 27 tests, OK, 294 s (log `post_change/full_chain_rework.log`) |
| `/home/raychill/FixedWing_Vision_Landing` | the navigator-landing-binding harness through its own driver, `phase5_navigator_landing_binding_test.build_and_run_harness()` | `SUMMARY checks=1698 failures=0`, rc 0 |
| `/home/raychill/FixedWing_Vision_Landing` | the eleven Phase 5 suites other than the full chain | all OK (§5.3, §5.4, §5.5) |
| `/home/raychill/FixedWing_Vision_Landing` | `bash outputs/phase5_g005_implementation/commands/rework/regen_patches.sh` | forward 11 files / 2515 lines, reverse 2515 lines |
| `/tmp/pv_fwd` | `patch -p1 < patches/forward.patch` then `cmp` ×11 | every file byte-identical |
| `/tmp/pv_rev` | `patch -p1 < patches/reverse.patch` then `cmp` ×11 | every file matches `baseline/…` |
| `/home/raychill/FixedWing_Vision_Landing` | `python3 scripts/verify_phase5.py --evidence-dir outputs/phase5_g005_implementation/gate_rework` | exit 0, `aggregate_acceptance.accepted=true`, `reasons=[]`, waiver fingerprint `matches=true` |

The earlier failing full-chain run is retained as evidence, not deleted:
`post_change/full_chain_27.log` is the 7-check failure the F4 change caused, and
`post_change/full_chain_27_rerun.log` is the same suite after the precondition was made explicit.

### 9.8 The continuation round — the F6 execution differential, completed

*What was still open.* §9.6 item 2 closed with a residual: `FixedWingModeManager.cpp` and
`FixedwingAttitudeControl.cpp` were compared as **source tape**, on the stated ground that no host
binary can link them because they need uORB, `ModuleParams` and the generated parameter headers.
**That ground is false, and the review's finding was right.** The navigator-landing-binding harness
already links both translation units — `_wheel_sources()` names `FixedwingAttitudeControl.cpp` and
`fw_wheel_controller.cpp`, `_manager_sources()` names the mode-manager translation units — by
compiling them against the repository's stub headers. What was missing was not the ability to execute
them but a differential that put the *pre-change* copies under that build.

*What was added.* `Phase5Phase3FullTreeDifferentialTest`, seven tests inside
`PX4-Autopilot/test/phase5_phase3_differential_test.py` (which is not one of the five pinned files).
`stage_pre_change_tree()` copies the two live module directories — the whole directories, not just the
changed files, because a single overridden translation unit leaves its sibling headers unresolvable
and the build fails with `fw_pitch_controller.h: No such file or directory` — then overlays the eight
preserved pre-change files on top. The override map is `absolute source path → staged replacement`,
and the driver puts every replacement's parent directory first on the include path, so the staged
headers win over the live ones. A replacement that is missing raises rather than silently compiling
the live file. The driver source itself is passed raw, so the harness cannot be substituted.

Three builds are then run against that staging and the same 1698-check battery:

| build | tree | expected |
|---|---|---|
| `current` | the working tree, no overrides | the change's answer |
| `baseline` | all eight files the staged pre-change copies | the pre-change answer |
| `sensitivity` | the staged tree, with one substitution in a file the change does **not** touch | a *different* answer |

*Result.* The `current` and `baseline` traces are **byte-identical**: 1698 `CHECK` lines each, 0
differing lines, `SUMMARY checks=1698 failures=0` on both, return code 0 on both. The battery
reaches, in both trees, `manager_` 20, `adapter_` 23, `rollout_` 18, `heading_` 196, `accept_` 144,
`refuse_` 225, `fault_` 438, `frame_` 18 — so the real `FixedWingModeManager::Run()`, the navigator,
the landing plan, the mission overlay, the evidence admission, the fault machine and the
`SemanticAdapter` all executed against both trees and answered identically. This is the executed
differential over the two translation units §9.6 said could not be executed, and over the vision and
heading judgement paths the review named.

*The comparison is measured to be sensitive, not asserted to be.* The third build substitutes one
string in `LandingGeometry.cpp` — a file this change does not touch — and requires that trace to
carry `none (sensitivity probe)` and to **differ** from the pristine staged trace, while the pristine
staged trace must **not** contain the mark. A staging mechanism that quietly read the live tree would
make `baseline` and `current` identical for the wrong reason; this is what rules that out.

*One more angle: the full chain.* A second differential staged the consumer half (the mode manager,
the attitude controller and the wheel controller) under `phase5_landing_full_chain_test.py`'s driver,
which runs the real ROS bridge and the real `semantic_adapter.py` over UDP. 79 lines each, 8
differing: 7 are run-to-run volatile (one UDP listen port, four boot nonces, two sender session ids),
and the one substantive difference is the new registration check itself — `PASS registration=2
consumer_instance=1 process_id=1963810386302221105` on the working tree against `FAIL registration=0`
on the staged one. That is the change's own new gate firing, and nothing else in the chain moved.

*Honesty about the file set.* Exactly one of the eight staged files, `fw_wheel_controller.cpp`, is
byte-identical between the preserved copy and the working tree: the change declares the Phase 5 reset
in `fw_wheel_controller.h` and leaves the translation unit alone. The test asserts that set is
*exactly* that one named file and that the other seven did differ, so a file silently joining the
untouched set — which would mean the override had stopped covering something the change writes —
fails instead of passing quietly.

*What this does not claim.* It is a host execution driven by the harness's own scenario scripts, not
SITL and not an aircraft flight. It shows the two trees answer identically on the paths the battery
reaches; it does not show the aircraft flies identically.

*One dependency, stated.* The differential reads the pre-change tree from
`outputs/phase5_g005_implementation/baseline/PX4-Autopilot/`, which is step-1 evidence and is not
tracked by git. If that directory is removed, `stage_pre_change_tree()` raises with the missing path
rather than quietly compiling the working tree twice — the failure mode is a failed test, never a
vacuously green one.

Commands run for this round:

| cwd | argv | result | log |
|---|---|---|---|
| `/home/raychill/FixedWing_Vision_Landing/PX4-Autopilot` | `PYTHONPATH=test python3 -m unittest -v phase5_phase3_differential_test.Phase5Phase3FullTreeDifferentialTest` | 7 tests, OK, 86.9 s | `post_change/rework_continuation/full_tree_differential_class.log` |
| `/home/raychill/FixedWing_Vision_Landing/PX4-Autopilot` | `PYTHONPATH=test python3 test/phase5_phase3_differential_test.py` | 34 tests, OK, 94.6 s | `post_change/rework_continuation/phase5_phase3_differential_test_34.log` |
| `/home/raychill/FixedWing_Vision_Landing` | the navigator-landing-binding harness through its own driver, once, with no overrides | `SUMMARY checks=1698 failures=0`, rc 0, family counts recorded | `post_change/rework_continuation/full_tree_battery_families.txt` |
| `/home/raychill/FixedWing_Vision_Landing` | `python3 scripts/verify_phase5.py --evidence-dir outputs/phase5_g005_implementation/gate_rework_final` | exit 0 in 475 s, `aggregate_acceptance.accepted=true`, `reasons=[]`, waiver fingerprint `matches=true`, 19 Phase 5 modules + 9 fixed entrypoints all acceptable | `gate_rework_final/`, `gate_rework_final.log` |

The gate is the acceptance run for this round, and it executes the new differential itself:
`phase5_10_phase5_phase3_differential_test` ran 34 tests with 0 failures, 0 errors. The only
non-zero exit anywhere in the gate is `px4_phase3_ground_alignment_state`, at 27 tests with 3
failures — byte-for-byte the G001 exemption, unchanged by this round.

### 9.9 The pinned-suite conflict, stated precisely

The five files §3 of the baseline record calls pinned are
`phase5_rollout_snapshot_test.py`, `phase5_neutral_reset_composition_test.py`,
`phase5_evidence_validity_state_test.py`, `phase5_landing_full_chain_test.py` and
`phase5_navigator_landing_binding_harness.cpp`. Three are byte-identical to their step-1 copies.
Two are not, and this round did not change that — it is recorded here because it is a live conflict
between two instructions the rework was given, and the plan's own escape hatch applies.

| file | diff | why it is forced |
|---|---|---|
| `phase5_navigator_landing_binding_harness.cpp` | +24, no removals | finding F4 forbids grantable registration in the consumer's constructor, so registration now completes on the consumer's first `Run()`. The harness drove the mode manager and never ran the attitude controller, so its landing reached the reservation with no registered consumer — a flight that cannot happen. The addition flies one real wheel cycle and asserts the consumer is registered, which is the precondition the rest of that scenario rests on. |
| `phase5_landing_full_chain_test.py` | +14, −1 | two consequences of the same change. The mutant probe's replacement string has to keep compiling against the source it mutates, and the changed source now consumes `was_latched` after `state.reset_pending = false;`, so the probe declares `const bool was_latched = false;` too — which *is* the pre-fix behaviour, since the pre-fix code had no ledger to tell. The second is the expected-check list, which must name the new check the harness emits. |

Neither edit weakens coverage: one adds an execution and an assertion, the other keeps a mutant
compilable and records a new check. But "keep existing tests … byte-for-byte" is what the rework was
told, and these two files are not byte-for-byte. Both edits are forced by findings F3 and F4, so
satisfying those findings and keeping the pinned files byte-identical cannot both be done. This is
reported rather than self-approved: the resolution is an operator decision, with the exact diffs
above and the copies under `outputs/phase5_g005_implementation/baseline/` as the evidence.

---

## 10. The execution round — auditing what the instruments actually cover

The plan's step 7 says to *first* check what the reported 34 full-tree differential tests, the 1698
checks and the full-chain record actually cover, module by module and input by input, before drawing
any conclusion from them. That audit was run against the tree, not against this document, and it
corrects one claim this document previously made. **§9.8 is partly wrong and §10.3 says which part.**

### 10.1 What the audit confirmed

| claim | verdict |
|---|---|
| The pre-change tree is staged by copying the two module directories whole and overlaying the eight preserved pre-change files, with each replacement's parent directory put first on the include path (`phase5_phase3_differential_test.py:1060-1084`) | confirmed |
| `FixedWingModeManager.cpp` is the **real** translation unit and **is executed** (`g_manager->Run()`, harness:3318, outside any guard) | confirmed |
| The three traces are compared line-by-line over 1698 parsed `CHECK` lines; `DRIVER_MINIMUM_CHECKS = 1600` and the eight required families are enforced (`:1232-1254`) | confirmed |
| The sensitivity probe rewrites one unique site in `LandingGeometry.cpp` and the marked trace must differ, while the pristine one must not carry the mark | confirmed |
| Both patches round-trip: 11 files, 39 hunks each, 11/11 `cmp` PASS in both directions, no fuzz, no offsets, baseline manifest 18/18 OK | confirmed |
| The two exception diffs are `+24/−0` and `+14/−1`, exactly as the plan states | confirmed |

The round-trip and exception claims were recomputed from the working tree by the audit, not taken
from this document.

### 10.2 What the audit refuted

1. **`FixedwingAttitudeControl.cpp` is compiled into the offline battery but never executed by it.**
   Every use of that class sits inside `#if defined(PHASE5_FULL_CHAIN_CODEC)` (harness:86 opens the
   guard; the `#include` at :111 is inside it; `scenario_full_chain` and its `g_wheel->Run()` at
   :5534 are inside the block that closes at :6416). The full-tree differential calls
   `build_and_run_harness()` **without** `full_chain_ports`, and the binding adds
   `-DPHASE5_FULL_CHAIN_CODEC` only when that argument is non-`None`
   (`phase5_navigator_landing_binding_test.py:886-887, 944-945`). So in the differential that
   produces the byte-identical 1698-check trace, that translation unit is **dead at link level** — a
   stub with the same symbols would link and trace identically. The file's own header comment still
   says "the two files a host cannot link" (`:39`), which is the stale half. *This was verified
   first-hand, not accepted from the audit.*

2. **The harness does not construct anything through PX4's production ordering.** It placement-news
   into harness-owned **static** buffers — `alignas(FixedWingModeManager) static unsigned char
   g_manager_storage[...]` (:3119, :3365) and the same for the wheel (:5171-5172, :5621) — never calls
   the production `init()` (the file says so at :595), never touches `ModuleBase::Descriptor`, and
   stubs the work queue. Static storage duration means the object is constructed on **zeroed**
   storage: the differential's construction is precisely the all-zero case the plan says must not be
   used to conclude that all startup scenarios agree.

3. **Two of the step-7 scenario families are entered by nothing.** *(e) missing or insufficient
   quality*: no instrument in the four carries or asserts any quality/confidence input. *(g) edge
   high-risk with and without inward authorisation*: every fixture hardcodes
   `lateral_edge_risk: "none"` / `LATERAL_EDGE_RISK_UNKNOWN` and `edge_recovery_authorized = false`
   (`phase5_landing_full_chain_test.py:132-133`, navbind harness `:5679-5680`), so the
   `lateral_edge_risk_high` branch of `semantic_adapter.py:120-126` is never entered and
   `edge_recovery_authorized = true` is never set anywhere in the tree.

4. **Most of the other families are entered as pre-digested booleans, not through the chain the plan
   names.** The differential harness's scenes (`image_expiry_occlusion`, `inference_error_then_expiry`,
   `heading_jumps`, …) set flags directly on `Phase5Rollout::Inputs`; they do not run vision
   inference, the heading judgement, or the `SemanticAdapter`. Real vision inference and the guidance
   controller that produces `visual_correction_deg` are absent from all four instruments — the chain
   begins at a hand-authored guidance JSON.

5. **The ledger gate that withholds the stale-heartbeat discharge is asserted only as source text**
   (`phase5_reserved_vision_production_test.py:1002-1010`), not behaviourally: no test drives that
   proof to completion while the ledger still owes. Two further clear paths
   (`Phase5Rollout.cpp:938-944` and `:1101-1106`) end an obligation without reading `obligation()`;
   the audit argued both are safe (the ledger stays `OWED`, so `reserveVision` still refuses, and the
   fault arm writes `markRegistryFault`), but no test asserts the ledger stays `OWED` afterwards.

### 10.3 The correction to §9.8, and where F6 actually stands

§9.8 claimed the whole-tree differential was "the executed differential over the two translation
units §9.6 said could not be executed". **That is true of `FixedWingModeManager.cpp` and false of
`FixedwingAttitudeControl.cpp`.** The correct statement:

- `FixedWingModeManager.cpp` — executed across the change, in both trees, over 1698 checks. The
  F6 finding is genuinely closed for this module.
- `FixedwingAttitudeControl.cpp` — **not executed by the differential that proved byte-identity.**
  It *is* executed by `phase5_landing_full_chain_test.py`, which is the caller that defines
  `PHASE5_FULL_CHAIN_CODEC` and which does drive the consumer's `Run()` against the real bridge. So
  the consumer half is covered by the full-chain suite and by the wheel differential over
  `WheelController`, but **not** by the 1698-check trace whose byte-identity §9.8 offered as the
  evidence. `G005-PHASE3-DIFFERENTIAL-INCOMPLETE` therefore stands **partly open**.

### 10.4 The `fw_wheel_controller.h` question, stated exactly

This is the one place where the change alters a Phase 3 execution path, and it is the reason step 6
cannot be signed off here.

The change adds `{0.f}` default member initialisers to `_last_output`, `_integrator` and
`_body_rate_setpoint`. In the pre-change tree those three are uninitialised members, and production
creates the owning object with a **plain `new`**: `FixedwingAttitudeControl *instance = new
FixedwingAttitudeControl(vtol);` (`FixedwingAttitudeControl.cpp:761`). `ModuleBase::exit_and_cleanup`
frees it with `delete desc.object.load()` (`platforms/common/module_base.cpp:182`), and
`start_command` re-runs `task_spawn`. **A stop/start of the module therefore reallocates the same
chunk with the previous instance's bytes still in it, and the pre-change controller reads them.**

The read-before-write paths in the unchanged `fw_wheel_controller.cpp` are real:

- `control_bodyrate()` returns `math::constrain(_last_output, -1.f, 1.f)` when any input is
  non-finite — a read of `_last_output` with no prior write on that cycle (`:45-51`).
- `control_attitude()` returns `_body_rate_setpoint` when either yaw argument is non-finite — the
  same shape (`:84-90`).
- Even on fully valid input, the integrator is only accumulated when `groundspeed > 1.f`, but it is
  **always** added into `_last_output` (`:62-77`). Below 1 m/s — which is exactly the pre-takeoff
  alignment regime — the integrator is read and not written.

So on a first boot (fresh zeroed pages) the two trees agree, which is why the 1698-check trace is
byte-identical with test. On a module rebuild the pre-change tree can steer on the previous
instance's bytes and the current tree cannot. **That is a reachable Phase 3 path difference**, and
the plan says a reachable difference triggers evaluating the restoration of the original construction
semantics — which the plan also gates on a new plan confirmation.

### 10.5 What this round does not claim

- It is not SITL and not an aircraft flight, for any of the above.
- It does not claim `FixedwingAttitudeControl.cpp` has an executed pre/post differential over the
  offline battery; it has one over the full-chain suite.
- It does not claim scenario families (e) and (g) are covered by anything.
- It does not claim the harness reproduces PX4's object-creation, storage-initialisation or
  module-rebuild ordering — it demonstrably does not.
- Closing (e), (g), the production-ordering gate, or the `fw_wheel_controller.h` question each needs
  either a new build/test interface or a new plan confirmation. This round stopped at the boundary
  rather than widening it.

---

## 11. The six findings, one row each

Re-derived from the working tree this round, with the production-path evidence named. A finding whose
evidence is only a source-text assertion is marked as such rather than counted as closed.

| # | finding | where the fix lives | counterexample it answers | evidenced by | verdict |
|---|---|---|---|---|---|
| F1 | `G005-CONTROL-FRAME-NOT-BOUND` | `FixedwingAttitudeControl.cpp:368,374,420` | a status naming a token with the wheel frame from a *different* cycle | both the grant (`:374`) and the clear (`:420`) require `frame_bound = (runway_control.timestamp == status.timestamp)`; a non-bound VISION frame releases instead (`:401-402`). Executed by the full-chain suite and by `full_chain_wheel_caches_the_wire_heading`. | **closed** |
| F2 | `G005-AUTONOMOUS-EXPIRY-MISSING` | `FixedwingAttitudeControl.cpp:328,381` | the manager stops publishing and the cached heading steers forever | the lease is tested before any return in the cycle (`:328`), so no status, a stale status, and a non-Phase-5 status all release. Executed by the consumer-delay and missed-read regressions. | **closed** |
| F3 | `G005-OWED-TOKEN-CAN-REACTIVATE` | `Phase5Rollout.cpp:186-211, 599-608` | VISION re-owning a wheel whose obligation is `OWED` | `reserveVision` refuses on `obligationIsOpen()`; `consumeVision` refuses `OBLIGATION_OWED` with `REGISTRY_REFUSED_OBLIGATION_OPEN`. Negative control is a real mutant: `the_obligation_is_dropped_on_the_inactive_branch` must make `full_chain_the_exit_leaves_the_obligation_standing` fail (`phase5_landing_full_chain_test.py:179-196, 851-862`). | **closed** |
| F4 | `G005-PREMATURE-REGISTRATION-AND-UNCONDITIONAL-CLEAR` | `FixedwingAttitudeControl.cpp:123-139` | a consumer granted before it runs, and a clear that can be skipped | `beginConsumer` → residue check → `consumerInitialised` gate; grants refuse `CONSUMER_NOT_GRANTABLE` / `NO_CONSUMER` / `STALE_INSTANCE` (`Phase5Rollout.cpp:213-217, 295, 305, 379`). Executed control: `check("a_cleared_controller_behaves_as_one_that_never_ran", …)` (`phase5_reserved_vision_harness.cpp:1288`). The "not before the first cycle" ordering is also asserted as source text (`phase5_reserved_vision_production_test.py:872`). | **closed** |
| F5 | `G005-REGISTRY-SYNCHRONIZATION` | `FixedWingModeManager.cpp:70`, `FixedwingAttitudeControl.cpp:46` | torn reads between the arbiter and the consumer | both run on `px4::wq_configurations::nav_and_controllers`, and `wq_config_t` carries no thread count (`WorkQueueManager.hpp:44-48`) — one queue is one thread. The snapshot is additionally seqlock-guarded (`Phase5Rollout.cpp:41-88`). | **closed** |
| F6 | `G005-PHASE3-DIFFERENTIAL-INCOMPLETE` | `phase5_phase3_differential_test.py` + the two harnesses | the differential did not cover the changed paths | `FixedWingModeManager.cpp` is genuinely executed across the change over 1698 checks. `FixedwingAttitudeControl.cpp` is **not** executed by that differential (see §10.2-10.3); families (e) and (g) are entered by nothing; the other families are pre-digested booleans rather than the vision/heading/adapter chain. | **partly open** |

F6 is the only one of the six that does not close here, and §10.3 states exactly how far short it
falls rather than restating the §9.8 claim this round found to be overstated.

### 11.1 The F3 and F4 negative controls, as the plan asked

The plan requires the F3 control to prove a *behavioural* failure and not a compile error or a
timeout. The full-chain suite carries the mutant as C++ source text that must still compile against
the changed production source, and the assertion is that the named check
`full_chain_the_exit_leaves_the_obligation_standing` — which reads
`rollout.cleanup_suspended && !cleanup_fault && !vision_authority && !reset_pending &&
owner == OWNER_NATIVE && reason == REASON_CLEANUP_SUSPENDED` off the production manager, with the
consumer stopped across the exit so no dropped obligation can hide behind a read — goes from passing
to failing. The suite's own `test_the_carried_obligation_is_load_bearing` is what runs it, and it is
part of the 27-test full-chain run recorded in §12.

The F4 control is the pair named in the row above: the grant-site refusals for a consumer that is
absent, still initialising, or from a stale instance, plus the executed equality between a cleared
controller and one that never ran.

---

## 12. Commands run for the execution round

Each command below was run with the working directory and argument vector shown, from the repository
root `/home/raychill/FixedWing_Vision_Landing` unless the cwd says otherwise. The driver is
`outputs/phase5_g005_implementation/commands/execution_round/run_verification.sh`; the raw logs are
`outputs/phase5_g005_implementation/post_change/execution_round/<name>.log`, and `RUNNER.log` in that
same directory carries the per-command `cwd`, `argv` and `exit` record verbatim.

| # | Command | cwd | argv | exit | Result |
|---|---|---|---|---|---|
| 1 | `full_chain` | repo root | `python3 PX4-Autopilot/test/phase5_landing_full_chain_test.py` | 0 | `Ran 27 tests in 270.544s` — `OK` (includes the F3 negative control, `test_the_carried_obligation_is_load_bearing`) |
| 2 | `navbind` | repo root | `python3 PX4-Autopilot/test/phase5_navigator_landing_binding_test.py` | 0 | `Ran 55 tests in 28.691s` — `OK` |
| 3 | `differential` | repo root | `python3 PX4-Autopilot/test/phase5_phase3_differential_test.py` | 0 | `Ran 34 tests in 91.732s` — `OK` |
| 4 | `ros_phase5` | repo root | `python3 -m unittest discover -s ros_ws/src/phase5_landing_heading/tests -p 'test_*.py'` | 0 | `Ran 133 tests in 0.114s` — `OK` |
| 5 | `fulltree_class` | `PX4-Autopilot` | `env PYTHONPATH=test python3 -m unittest -v phase5_phase3_differential_test.Phase5Phase3FullTreeDifferentialTest` | 0 | `Ran 7 tests in 93.585s` — `OK` |
| 6 | `acceptance_gate` | repo root | `python3 scripts/verify_phase5.py --evidence-dir outputs/phase5_g005_implementation/execution_round_gate` | 0 | `aggregate_acceptance.accepted = true`, `reasons = []`; 9 entrypoints and 19 coverage runs, 461 Phase 5 test cases green |
| 7 | `firmware_build` | `PX4-Autopilot` | `make px4_sitl_default` | 0 | `[17/17] Linking CXX executable bin/px4` |

Three details that a bare table would hide:

* **The gate's exit 0 does not mean every entrypoint passed.** Entrypoint 0,
  `px4_phase3_ground_alignment_state`, ran 27 tests with 3 failures and exited 1. That is the reviewed
  G001 baseline waiver, and it is accepted only because the waiver fingerprint matches the reviewed
  one — `continuing_waiver_fingerprint.matches = true`, with all four observed values equal to the
  reviewed values (`gazebo_submodule_revision 8b972f43…`, `phase3_sdf_last_generated_sha256` and
  `phase3_sdf_sha256` both `833e52ef…`, `phase3_state_test_sha256 9dc5f72e…`). The three failures
  remain visible in `underlying_suite_status.waived_failures_still_visible`, each with its
  classification reason. The counts are exactly `REVIEWED_BASELINE_COUNTS` — 27 ran, 3 failures, 0
  errors. Anything other than that, or a fingerprint mismatch, would have failed the gate closed.
* **The gate was run into a fresh evidence directory**, `execution_round_gate`, so this run's report is
  not confused with the earlier round's.
* **`report.generated_at_utc` is `2026-10-09T13:57:44Z`** and `schema` is
  `phase5_verification_report/v1`, so the report is identifiable against the logs it came from.

Every one of these seven is a **host** command. None of them starts SITL, Gazebo, `roscore` or
`roslaunch`, and the gate is built to refuse an entrypoint that does (`verify_phase5.py:179-222`).
Nothing in this table is a flight result.

---

## 13. The seven acceptance criteria, mapped to evidence

The plan's step 9 requires checking the seven criteria and stating plainly that green host tests are
not a SITL or aircraft acceptance. The map below is the check. It was built by reading the gate and
each cited harness, not by trusting the suite names.

**A naming trap worth recording.** The geometry harness's checks labelled `criterion1_…` through
`criterion4_…` (`phase5_landing_geometry_snapshot_harness.cpp:285-876`) are the *LandingGeometry
header's own* internal criteria. They are **not** the spec's seven. Anything that reads those labels
as criterion coverage is reading the wrong list.

**What the gate can and cannot contain.** `scripts/verify_phase5.py` discovers Phase 5 modules by
name and executes them, and it **hard-refuses any entrypoint whose argv or cwd carries a SITL
marker** (`assert_no_sitl_entrypoints`, `:179-222`, called at `:1478-1480`; the marker list includes
`run.sh`, `sitl`, `gazebo`, `roslaunch`). No criterion whose satisfaction is a live-flight fact can
therefore be satisfied inside this gate — by construction, not by omission.

| # | Criterion | Evidence | Kind | Needs SITL? |
|---|---|---|---|---|
| 1 | Fresh pre-Arm capture and fresh accepted handoff per armed session; stale or invalid is refused with an operator-visible reason | `phase5_session_record_snapshot_harness.cpp:303,508,549,678,726,796,820,834,856,879,897,926` (write-once, boot-nonce mismatch, stale cycle estimate, invalidation on disarm/rearm/reboot/abort); geometry refusals at `phase5_landing_geometry_snapshot_harness.cpp:650-685`; reason carried on `msg/Phase5LandingTarget.msg` (`reason`, `reason_token`) | execution | No |
| 2 | LAND is the perpendicular projection of pre-Arm position behind the handoff; one native sequence whose final course is the handoff heading; no competing airborne controller | `phase5_landing_geometry_snapshot_harness.cpp:285-307,376,402,431,440`; independent Python recomputation in `phase5_landing_geometry_snapshot_test.py`; reach to the vehicle through the production navigator at `src/modules/navigator/mission.cpp:374-379,930`, asserted by `phase5_navigator_landing_binding_test.py:175-180,293-315`; native conformance in `phase5_landing_geometry_native_conformance_test.py` | execution, with the "no second controller" limb resting on source-text bans (`phase5_landing_geometry_snapshot_test.py:158-177`, tokens incl. `throttle`, `rudder`, `centerline`, `decrab`) | No |
| 3 | Whole rectangle and margins checked; containment is **not** claimed when geometry is absent or invalid; physical contact may differ from nominal LAND, so both are logged and on-runway containment is assessed in SITL | `phase5_landing_geometry_snapshot_harness.cpp:782-876` — `REASON_RUNWAY_GEOMETRY_ABSENT`, zero-length, negative-width, absent-anchor, negative-margin, margin-swallowing-runway, rollout-requirement-absent, and the four containment refusals; reciprocal accepted at `:873` | the refusal and margin logic is **execution**; the **contact-vs-nominal logging and the SITL containment assessment are absent** — the gate refuses SITL, and §"what was not run" above says so | refusal: No. containment assessment: **Yes** |
| 4 | Native PX4 owns landing until `landed=true`; no Phase5 vision steering in that window; vision ready before the handoff; readiness and handoff latency logged | `phase5_rollout_snapshot_harness.cpp:1111,1208-1299` (`rollout_is_never_authoritative_before_landed`, `pre_landed_cycles_publish_no_wheel_content`, `rollout_is_inert_while_the_feature_is_off`); 400 takeoff-roll cycles admitted by nothing (`phase5_evidence_admission_test.py`, composition harness `:475,481,488`); real handoff then airborne→landed at `phase5_landing_full_chain_test.py:501-516`; launch survivability at `ros_ws/src/phase5_landing_heading/tests/test_phase5_landing_heading_wiring.py:159-166` | the ownership window is **execution**; `handoff_observed_at` exists (`phase5_heading_gate.py`, tested) but **no test derives a latency or asserts a readiness-before-handoff gate**, and the launch check is XML-attribute inspection rather than a running vision node | ownership window: No. real vision readiness and latency: **Yes** |
| 5 | On `landed=true` the unchanged Phase 3 inference/guidance/adapter/wheel code is reused; the wrapper owns only activation, gating and stop; no Phase 3 fixed pre-takeoff throttle and no Phase 5 throttle; a `wheel_steering_neutral` reset cycle; NAN alone does not clear the cache | `phase5_neutral_reset_composition_harness.cpp:648,651,655,933,1050` (exactly one reset, held until read, native and never neutral again); NAN-preserves-cache in `phase5_rollout_snapshot_test.py:98-120`; reused-source byte hashes at `ros_ws/src/phase5_landing_heading/tests/test_phase5_phase3_isolation.py:150,162`; the Phase 3 wheel differential | execution, with the throttle prohibition enforced as a source-text rule (`phase5_evidence_validity_state_test.py:533-560`, mutation-proved at `:651-665`; corroborated by `phase5_landing_full_chain_test.py:625`) | No |
| 6 | `landed=true` alone must not auto-disarm; disarm only after groundspeed < 0.3 m/s continuously for 3 s; crossing the threshold resets the dwell; invalid speed or state alarms rather than timing out | `Phase5Rollout.h:546-552,627` and `Phase5Rollout.cpp:1176-1202`; `phase5_rollout_snapshot_harness.cpp:1208` (elapsed measured, not assumed), `:1229` (`a_stale_speed_sample_restarts_the_dwell`), `:1250` (`a_speed_rise_restarts_the_dwell`, elapsed reset to 0), `:1267`, `:1297`; values pinned at `phase5_rollout_snapshot_test.py:372-381` (dwell == 3 000 000 µs, speed ≈ 0.3 m/s); `Commander.cpp:2342-2384` deferral, fail-closed at `phase5_phase3_differential_harness.cpp:635-640` | **execution** | No |
| 7 | `run.sh` → QGC mission upload → Arm → Mission completes in SITL; telemetry separates the uploaded QGC coordinates from the active transformed target and shows ownership and state transitions; failures are reported | telemetry half: `msg/Phase5LandingTarget.msg` carries `uploaded_*` and `effective_*` plus `loiter_moved`/`land_moved`, asserted at `phase5_navigator_landing_binding_test.py:143-144,205,293-315,1277,1345` and `phase5_mission_overlay_snapshot_test.py:76-79`; ownership and failure fields on `msg/Phase5RolloutStatus.msg` | the telemetry discrimination is **execution**; **the SITL completion is absent and structurally excluded**. The only SITL artefact in the tree is a sourceless compiled remnant, `tests/__pycache__/test_phase5_sitl_probe_tmp.cpython-38.pyc`; no PX4 log, bridge log, QGC mission index, landed transition, speed trace or disarm event from a live run exists under `outputs/` | **Yes** |

**Bottom line, stated without softening.** Criteria 1, 5 and 6 are backed by executed tests against
production sources. Criterion 2 is execution plus a source-text token ban for the
no-competing-controller limb. Criterion 3's refusal logic is executed, but its "log contact against
nominal and assess containment in SITL" limb is absent. Criterion 4's ownership window is executed,
but "vision ready before the handoff" and handoff latency are unasserted. Criterion 7's telemetry
half is executed while its SITL end-to-end run is entirely absent and the gate is built to keep it
out.

**No criterion is SITL-accepted, and this document does not claim otherwise.** Every green result in
§12 below is a host result. The three limbs marked *absent* — contact-vs-nominal logging and SITL
containment (3), readiness-before-handoff and handoff latency (4), and the end-to-end operator flow
(7) — require a SITL or aircraft session that the approved plan does not authorise. They are
declared open, not waived.

---

## 14. Declaration of open risks, and the request for independent review

### 14.1 The receipt that authorised this round

The header of this document records the receipt that authorised the original delivery. The round
recorded in §10–§13 was authorised by a later one, and it is reproduced here so a reviewer can bind
this round to its own authority rather than to the header's:

* `plan_ref` `plan-5ddd7441-99dc-4946-b2f4-f7a14e4ce1af-85d1fbf0`, `signature_hash`
  `abcc73e96041e49c0673dc0cc1209c56fe3e8b79ca7a80bbe097c34ec13a918f`
* `plan_digest` `ce358d84db5c741b72e0eb2b2cdd07fabb9958f2ff9d52791ebbbd205806e598`,
  `requirement_event_id` `4f20aa5f-8974-4409-84b9-e366931a1d31`,
  `approval_id` `c77d28e0-531d-409b-9dad-7c6be5134cd2`,
  `action_id` `material-confirm-…-85d1fbf0-ce358d84…`, decision `approved`,
  `consumed_at` `2026-10-09T13:40:02.611Z`,
  `review_event_id` `75676d2b-07f7-4677-807c-3cc0c6ae9332`,
  `confirmation_request_event_id` `fd27bf79-434d-4194-a20b-03ca456f87ff`,
  `plan_confirmed_event_id` `d7470212-81e8-42c3-aaae-23011fa96860`
* The approved `-85d1fbf0` plan is the rejected candidate `-df47d6e1` (digest `7fe588ed…`) with one
  correction: the step-3 hash for `phase5_evidence_validity_state_test.py` had 63 characters where it
  needed 64. The pin now recorded is
  `862c9193dc01eb8515f608d06956ce0e6b7b301f9ddea7ca4182e4645734c37a`, and it matches the file on
  disk. The reject review is `G005-REPLAN-PINNED-HASH-INVALID`; the correction is the whole of the
  difference.

The head of this document was **not** rewritten to carry the newer receipt, because doing so would
erase the record of which authority produced the original text. A reviewer who finds the two
identifiers in different places should read them as two rounds of the same task, not as a
contradiction — and should say so if that reading is wrong.

### 14.2 Risks declared open

This is the step-12 declaration. None of these is waived, and none is closed by a green suite.

1. **The Phase 3 startup and object-rebuild production-ordering gate (plan step 6) — open, and the
   plan's own stop condition is met.** Phase 3 byte-equivalence of `fw_wheel_controller.h` and the
   Phase 5 property "a cleared controller behaves as one that never ran" cannot both hold, because the
   only thing that makes a never-run controller answer neutral is the three declared member
   initialisers, and those are a Phase 3 source change. §10.4 has the argument; the sites are
   `fw_wheel_controller.h:87-92` and `:104-106`. The corrective branch is gated on a fresh plan
   confirmation, which this round does not hold.
2. **The full-chain differential (plan step 7) — open, and narrower than §9.8 claimed.** The
   whole-tree differential genuinely executes `FixedWingModeManager.cpp` across the change over 1698
   checks, but it does **not** execute `FixedwingAttitudeControl.cpp`; families (e) (missing or
   insufficient quality) and (g) (edge high-risk with and without inward authorisation) are entered
   by nothing; and the remaining families are pre-digested booleans on `Phase5Rollout::Inputs` rather
   than the vision/heading/adapter chain. §10.2–§10.3. Closing this needs build and test surface the
   approved plan does not authorise, so it is reported rather than built.
3. **Two obligation-ending paths carry no test that the ledger stays OWED.** `Phase5Rollout.cpp:938-944`
   (heartbeat acknowledgement) and `:1101-1106` (bound-spent fault) end an obligation without reading
   `obligation()`. `G005-RESET-DROPPED-ON-INACTIVE` itself does **not** reproduce on the current file
   — the cited lines are stale after the registry facility shifted them — and the stale-heartbeat
   discharge is ledger-gated at `:885-908`. No reachable counterexample was found. The gap is the
   absence of assertions, not a demonstrated defect.
4. **Two of the five pinned suites are not byte-for-byte identical to their step-1 copies.**
   `phase5_navigator_landing_binding_harness.cpp` +24/−0 and `phase5_landing_full_chain_test.py`
   +14/−1, both additive, both forced by findings F3 and F4. §9.9. This is the operator decision
   already escalated; it is restated here so it is not lost.
5. **Three of the seven acceptance criteria have limbs that no host test can reach** — contact-vs-
   nominal logging and SITL containment (3), readiness-before-handoff and handoff latency (4), and
   the end-to-end `run.sh`→QGC→Arm→Mission flow (7). §13. These need SITL or hardware, which the plan
   does not authorise.

### 14.3 What is being asked

The candidate is submitted to independent Bridge review on the strength of §12 alone. The request is
not that review accept the open risks in §14.2 — it is that review confirm they are correctly
characterised, and that the F6 boundary is drawn where §10.2–§10.3 draws it rather than where §9.8
drew it. The one thing this document cannot do for itself is choose between §14.2 items 1 and 4's
competing constraints; those are content decisions and are returned to the operator, not taken here.


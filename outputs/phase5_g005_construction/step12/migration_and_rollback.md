# Step 12 — migration and rollback, for *this* revision

Plan: `plan-5ddd7441-99dc-4946-b2f4-f7a14e4ce1af-34d29f9d`
Digest: `8c02c357dc1597a91913e40f7447226f22b9463d779d008e7250f10be5a72f01`
Receipt: `approval_id 822ccfe7-39fb-4faa-b90a-866bed6ce8ff`, decision `approved`, consumed
`2026-10-09T17:41:53.575Z`.

**Supersedes, for patch / rollback / migration purposes only:** §2 (forward patch, file by file), §3
(reverse patch and rollback), §4 (generated-code and firmware-compile impact) and §7 (hardware
migration plan) of `docs/phase5_g005_implementation_delivery.md`.

That document is **not** amended here. Step 10 of this round found seven places where its prose does
not match the tree it ships beside — including §2.7's `{0.f}` initialisers, which the tree does not
carry, and §2's per-file counts, which match neither the shipped pair nor the tree. The document
belongs to the review; this file is the correction beside it, and every number in it was measured on
this tree this round.

Everything below is a measurement. Where a claim is inherited rather than re-derived, it says so.

---

## 1. The patch pair

`outputs/phase5_g005_construction/step12/forward.patch` / `reverse.patch`, produced by
`regenerate_patches.sh` from the tree, over the pre-image at
`outputs/phase5_g005_implementation/baseline/`.

| | bytes | hunks | sha256 |
|---|---|---|---|
| `forward.patch` | 804954 | 59 | `f6910d70b6f9208c5a0fe4ddc03bed71112adc1160e9af7378db2c6ad24f09af` |
| `reverse.patch` | 804954 | 59 | `ef284ce41b8d83c1be6b7f7223d6bc85b8d4a7e9096aaccf1e3dfe664e485301` |

These are the **sixth** pair of this step, and the file count is the reason for every regeneration.
The second (`426153` B, 47 hunks, `1a48f299…` / `1ebf08f2…`) carried 19 files and was, by the standard
the record had written for itself, still incomplete: `run_verification.sh` executes three Phase 5
suites that it did not carry (`:64` `phase5_reserved_vision_production_test.py`, `:65`
`phase5_consumer_rebuild_proof_test.py`, `:66` `phase5_phase3_differential_test.py`), each of which
compiles a harness beside it. The eight files were re-derived against the command set rather than
against the snapshot, and §1.4 below says which eight and why. The third (`794000` B, 55 hunks,
`93291497…` / `fb6caeef…`) carried 27 and was still one short: it omitted
`phase5_session_record_snapshot_test.py`, which this round edits under plan `b2cc5ef3` (§9.3.1). The
fourth (`829108` B, 56 hunks, `f5e09e03…` / `fe0edc25…`) carried all 28 paths but carried the guard
**whole**: because the 18-file snapshot predates the guard, the fourth pair's pre-image lookup fell
through to `/dev/null` for that one path and emitted it as `@@ -0,0 +1,613 @@`, whose reverse is
`@@ -1,613 +0,0 @@` — an *emptying* of a 597-line file this revision merely edits. That is not a
rollback of the guard and it misattributes the guard to this revision; §1.5's mechanism, on a row
where the pre-image did exist and simply was not consulted. The fifth pair (`797285` B, 59 hunks,
`522637c1…` / `0e973601…`) used the guard's real
pre-change bytes — the step-5 capture, `guard_admission/pre_image/phase5_session_record_snapshot_test.py.pre`,
33 294 B, 597 lines, `5e318e65…` — so the guard row became an ordinary four-hunk edit
(`@@ -60,6 +60,20 @@`, `@@ -459,10 +473,11 @@`, `@@ -472,7 +487,7 @@`, `@@ -490,7 +505,8 @@`) and
its reverse restores those 597 lines, proved by `cmp` over the staged tree rather than by inspection.
The **sixth** pair — the one above — exists because the fifth was generated while
`test/phase5_g005_consumer_boundary_driver.cpp` still stood at 509 lines; the F1 pairing experiment
(§10.1, `execution_record.md`) later extended that driver to 616, so the pair had to be regenerated to
carry the driver this candidate actually ships. Its guard row is byte-for-byte unchanged from the
fifth's: the same 597-line pre-image, the same four hunks, both directions still equal to the
standalone `guard_admission/` pair, and `reverse_restores_pre_image=yes` re-proved by `cmp`.

The superseded pair and the log that produced it are preserved under `step12/superseded/` with a
README; the superseded pairs' numbers are kept so a review bundle containing one of them can be
identified. One archived file was overwritten during this rework — the fourth pair's `forward.patch`
(`f5e09e03…`, 829108 B) was clobbered by a mis-targeted `cp` — and it has since been **restored and
verified against that same hash**, so the superseded pair now stands in both directions. §10.2
records the recovery and the checks that back it, and the tooling is preserved beside the file.
**The pair that goes with this candidate is the 28-file, 804954-byte sixth pair above.**

The two byte counts being equal is arithmetic, not a copy: the `a/`–`b/` labels are the same length in
both directions and `+` and `-` are both one byte. `cmp` reports the first difference at byte 5 of
line 1 and the two sha256 values differ.

### 1.1 Per file

`preexist = yes` means the pair has a pre-image for the row and carries a diff; `no` means it has
**no pre-image** and carries the file whole (`@@ -0,0 +1,N @@`). For twelve of the thirteen `yes` rows
that pre-image is the snapshot; for the thirteenth — the guard — it is the step-5 capture
(`guard_admission/pre_image/phase5_session_record_snapshot_test.py.pre`, 597 lines, `5e318e65…`),
because the snapshot predates the file's G003-era creation and a snapshot miss would have fallen
through to `/dev/null` (§9.3.1, and the defect the fifth regeneration repaired).

`no` is a statement about the pre-image, not about the file's history: for fourteen of the fifteen
`no` rows the two coincide and the file really is this revision's creation; for the fifteenth they do
not. That row is marked `†` and §1.5 is about it.

| + | − | preexist | file |
|---|---|---|---|
| +35 | 0 | yes | `PX4-Autopilot/msg/LandingGearWheel.msg` |
| +84 | 0 | yes | `PX4-Autopilot/msg/Phase5RolloutStatus.msg` |
| +5 | 0 | yes | `PX4-Autopilot/src/modules/fw_att_control/CMakeLists.txt` |
| +327 | 1 | yes | `PX4-Autopilot/src/modules/fw_att_control/FixedwingAttitudeControl.cpp` |
| +100 | 0 | yes | `PX4-Autopilot/src/modules/fw_att_control/FixedwingAttitudeControl.hpp` |
| +34 | 0 | yes | `PX4-Autopilot/src/modules/fw_att_control/fw_wheel_controller.h` |
| +894 | 0 | no | `PX4-Autopilot/src/modules/fw_att_control/Phase5G005LifecycleTest.cpp` |
| +152 | 0 | yes | `PX4-Autopilot/src/modules/fw_mode_manager/FixedWingModeManager.cpp` |
| +18 | 0 | yes | `PX4-Autopilot/src/modules/fw_mode_manager/FixedWingModeManager.hpp` |
| +901 | 12 | yes | `PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/Phase5Rollout.cpp` |
| +500 | 0 | yes | `PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/Phase5Rollout.h` |
| +616 | 0 | no | `PX4-Autopilot/test/phase5_g005_consumer_boundary_driver.cpp` |
| +366 | 0 | no | `PX4-Autopilot/test/phase5_g005_phase3_legacy_status_probe.cpp` |
| +604 | 0 | no | `PX4-Autopilot/test/phase5_g005_production_driver.cpp` |
| +295 | 0 | no | `PX4-Autopilot/test/phase5_g005_production_test.py` |
| +14 | 1 | yes | `PX4-Autopilot/test/phase5_landing_full_chain_test.py` |
| +24 | 0 | yes | `PX4-Autopilot/test/phase5_navigator_landing_binding_harness.cpp` |
| +2174 | 0 | no `†` | `PX4-Autopilot/test/phase5_navigator_landing_binding_test.py` |
| +662 | 0 | no | `PX4-Autopilot/test/phase5_phase3_differential_harness.cpp` |
| +1551 | 0 | no | `PX4-Autopilot/test/phase5_phase3_differential_test.py` |
| +474 | 0 | no | `PX4-Autopilot/test/phase5_phase3_wheel_differential_harness.cpp` |
| +1434 | 0 | no | `PX4-Autopilot/test/phase5_reserved_vision_harness.cpp` |
| +1281 | 0 | no | `PX4-Autopilot/test/phase5_reserved_vision_production_test.py` |
| +688 | 0 | no | `PX4-Autopilot/test/phase5_consumer_rebuild_proof_harness.cpp` |
| +605 | 0 | no | `PX4-Autopilot/test/phase5_consumer_rebuild_proof_test.py` |
| +699 | 0 | no | `PX4-Autopilot/test/phase5_registry_harness.cpp` |
| +21 | 5 | yes | `PX4-Autopilot/test/phase5_session_record_snapshot_test.py` |
| +821 | 0 | no | `ros_ws/src/phase5_landing_heading/tests/test_phase5_quality_edge_transport_matrix.py` |

Raw log: `logs/patch_regeneration.log` (real cwd, argv, per-file counts, both directions).

### 1.2 The round trip, and what it did and did not prove

Staged a copy of the 28 files, applied `reverse.patch` **once** to the whole staged tree, compared all
28 against the pre-image the pair declares for each row (the snapshot; for the guard, the step-5
capture; empty for the fifteen with no pre-image), applied `forward.patch` once, compared all 28
against the live tree.

    roundtrip_rc=0    rev_ok 28/28    fwd_ok 28/28
    .rej: 0    .orig: 0    apply_rev.log: 0 bytes    apply_fwd.log: 0 bytes

`patch -s` still writes diagnostics to those logs, so an empty log is the statement that it had none.

The regeneration log is not the only witness. The shipped bytes were round-tripped a second time,
independently, on a fresh staging of the 28 live files in a temp directory: `reverse.patch` and then
`forward.patch` each applied `rc=0`, all 28 files came back byte-identical to the live tree (`cmp`,
0 differences), the guard file after the reverse was `33 294` bytes / `597` lines and `cmp`-equal to
the step-5 capture, exactly **15** files were emptied to zero bytes and still present, and **none**
was unlinked. The staged trees were removed afterwards.

The guard row is the one worth reading here, because it is the row that was wrong. Before the fifth
regeneration it was carried **whole** — `@@ -0,0 +1,613 @@` at `forward.patch:14809` — whose reverse,
`@@ -1,613 +0,0 @@`, *emptied* a 597-line file this revision only edits. That is the
`G005-GUARD-PATCH-WRONG-PREIMAGE` finding, and the reason the pair now diffs the row 597 → 613
(`+21 −5`, four hunks) against the file's real pre-change bytes. Two checks beyond the round trip were
run for it, both recorded in `logs/patch_regeneration.log`:

    guard_row:
      pre_image=…/guard_admission/pre_image/phase5_session_record_snapshot_test.py.pre
      pre_image_bytes=33294 pre_image_lines=597
      5e318e65a7cb554fb6dc83a173bf816a30dc44779d89d769008c5f2a3ca501d2  …/phase5_session_record_snapshot_test.py.pre
      reverse_restores_pre_image=yes (cmp, staged tree above)
      forward_block_equals_standalone_guard_patch=yes
      reverse_block_equals_standalone_guard_patch=yes
      guard_pair_forward_bytes=3285 guard_pair_reverse_bytes=3285
      da5b9836…/forward.patch   ac9e99d7…/reverse.patch

The first says the reverse restores those 597 bytes by `cmp` over the staged tree, not by inspection.
The second says the main pair's guard block is byte-equal, **in both directions**, to the standalone
`guard_admission/` pair the admission verification used. The second is recorded as a check and not as
the proof: a correct standalone guard patch does not by itself make the main pair reversible, which is
exactly the trap the finding named, so the claim rests on the `cmp` restoration.

`test/phase5_navigator_landing_binding_test.py` remains the one carried-whole row that is *not* a file
of this revision, named in the script's `UNSNAPSHOTTED_PREEXISTING` array and printed with
`PREEXISTING (no pre-image: reverse DELETES)`, so the round trip's success is not read as a claim
about its own history. The log carries the same statement, plus the guard row's now-reversible entry,
as a `ROLLBACK LIMITATION` block.

One precision about the reverse direction, because "rollback deletes the new files" is the phrase a
migrator will act on: the reverse patch **empties** a whole-file creation (`@@ -1,N +0,0 @@`) rather
than unlinking it, and the round trip compares it against an empty file rather than against
non-existence. That covers the fifteen `no` rows rather than seven — fourteen creations and the `†`
row. Deleting them is the separate, explicit step in §7 below, exactly as §3 of the delivery document
already said — with the single exception of the `†` row, because that one file was **not** created by
this revision and deleting it would not restore anything. §1.5 states what was measured about it and
§7 says what the migrator has to do instead.

A second precision about what the round trip proves, since it passed and it is easy to over-read:
`rev_ok`/`fwd_ok` are comparisons against **this pair's own declared pre-image** — the snapshot or the
step-5 capture where it has one, and emptiness where it does not. For the `†` row the pair's declared
pre-image is wrong (§1.5), and the round trip cannot see that, because it is the same declaration on
both sides of the comparison. The round trip proves the pair is internally consistent and byte-exact;
it is not evidence about the file's pre-G005 state.

### 1.3 Scope, stated so it cannot be mistaken for something larger

The pair is the **G005 delivery file set over the curated 18-file pre-image** at
`outputs/phase5_g005_implementation/baseline/`. It is **not** the whole Phase 5 delta against the
Phase 4 commit `3fa2d9e`: the Phase 5 messages other than `Phase5RolloutStatus.msg`, `LandingSession`,
`LandingGeometry`, `LandingPlan`, `LandingAbort`, `LandingFault`, `MissionOverlay`, `Phase5Evidence`
and the rest are not in it. The snapshot has pre-images for 18 files and the pair carries the 12 of
them that differ, plus a thirteenth `yes` row whose pre-image sits outside the snapshot — the guard,
taken from the step-5 capture because the snapshot predates it (§9.3.1); the other **15** rows are
files with no copy in the snapshot, carried whole. "Creates" is the honest word for **fourteen** of
the fifteen — the `†` row is the exception, which is why the table says "no pre-image" rather than
"new" (§1.5). For those fourteen none has a snapshot
copy, and the eight added by the third regeneration are files whose own text names this revision's
constructs (`P5R_EN`, `Inputs::phase5_registry`, the pre-change tree at
`outputs/phase5_g005_implementation/baseline`) — checked by reading them, not inferred from their
mtimes.

Six snapshot files differ nowhere and are correctly absent: `msg/FixedWingRunwayControl.msg`,
`src/modules/fw_att_control/fw_wheel_controller.cpp`,
`src/modules/fw_mode_manager/runway_takeoff/CMakeLists.txt`,
`test/phase5_neutral_reset_composition_test.py`, `test/phase5_rollout_snapshot_harness.cpp`,
`test/phase5_rollout_snapshot_test.py`.

### 1.4 Files that changed after the pre-image: which the pair carries, and which it does not

Measured, not asserted. Criterion, applied mechanically over `git status --porcelain` on
`PX4-Autopilot/`: *changed after the snapshot's mtime (2026-10-09T05:46:13Z) and no pre-image in the
snapshot.* The table is the finding as it was first derived — when the pair carried none of these
rows — because that is the state the decision below was taken against.

**Nine.** None of them is production behaviour; all nine are test or documentation material.

| changed (UTC) | file | executed by `run_verification.sh`? |
|---|---|---|
| 2026-10-09 06:03:20 | `test/phase5_registry_harness.cpp` | no — superseded draft |
| 2026-10-09 06:25:42 | `test/phase5_phase3_differential_harness.cpp` | yes, as an include of the next row |
| 2026-10-09 06:43:41 | `test/phase5_consumer_rebuild_proof_harness.cpp` | yes, as an include of the next row |
| 2026-10-09 11:29:16 | `test/phase5_consumer_rebuild_proof_test.py` | **yes, line 65** |
| 2026-10-09 11:46:15 | `docs/phase5_g005_implementation_delivery.md` | no — a stray copy inside the PX4 tree |
| 2026-10-09 16:38:15 | `test/phase5_phase3_wheel_differential_harness.cpp` | yes, as an include of the next row |
| 2026-10-09 16:39:03 | `test/phase5_phase3_differential_test.py` | **yes, line 66** |
| 2026-10-09 16:40:58 | `test/phase5_reserved_vision_production_test.py` | **yes, line 64** |
| 2026-10-09 16:43:50 | `test/phase5_reserved_vision_harness.cpp` | yes, as an include of the previous row |

**Eight of the nine are now in the pair; the ninth is not, and the two are different kinds of row.**

This mattered because the pair is stated to be the thing that reproduces the candidate. Three of the
nine are literally executed by the recorded command set, and three more are the harnesses those three
`#include`. A tree built from the snapshot plus that pair cannot run `run_verification.sh`. The
record's own standard — written when it caught the same class of omission twice for
`test/phase5_navigator_landing_binding_test.py` and `test/phase5_g005_production_test.py` — applies
here unchanged, so the pair was regenerated to carry all eight. Every one of them is a file of this
revision: `phase5_reserved_vision_harness.cpp` and `phase5_consumer_rebuild_proof_harness.cpp` open by
naming the Phase 5 ownership work they exercise, `phase5_phase3_differential_harness.cpp` compiles the
wheel controller from `outputs/phase5_g005_implementation/baseline` against the working tree, and the
three `*_test.py` rows are the runners `run_verification.sh` invokes. `phase5_registry_harness.cpp` is
carried with them even though no recorded command compiles it, because it is a file of this revision
and dropping it would make the pair describe a tree that is not this one; the class it belongs to is
"this revision's test material", not "the command set's closure". The re-run round trip is in §1.2.

It is *also* documented intent, not only an inference: §2.9 of the delivery document lists the
reserved-vision, consumer-rebuild-proof and phase-3-differential harnesses as "New files, not diffs —
carried whole by the patch set". The 19-file pair carried none of them, and the pair before it carried
**zero** whole-file creations at all (11 files, all modifications), so §2.9 was already false when it
was written. It is now true of the 28-file pair, which carries those three harnesses and the
`phase5_phase3_wheel_differential_harness.cpp` beside them whole.

**The ninth row is a stray, not an omission.** `PX4-Autopilot/docs/phase5_g005_implementation_delivery.md`
is an untracked 11713-byte early draft of the delivery document sitting inside PX4's own tracked
`docs/` directory. It is byte-different from `docs/phase5_g005_implementation_delivery.md` at the repo
root. It is not part of the delivery and it is not added to the pair; it should be deleted in review
or accounted for, and it is recorded here so a reviewer does not have to rediscover it.

**What this section's criterion cannot see, stated because it was found the hard way.** The sweep
above tests *changed after the pre-image* **and** *not carried by the pair*, so it classifies a file it
does not have to think about — which is exactly why it did not flag the `†` row of §1.1. That file
pre-existed the pre-image, is not in the snapshot and **is** carried by the pair, so it fails both
halves of the criterion and never entered this table. The criterion is about omissions from the pair;
it is blind to a mis-declared pre-image inside it. §1.5 is that case.

### 1.5 The `†` row: no pre-image in the snapshot, but not a file of this revision

One row of §1.1 breaks the equation `no pre-image ⇒ new file`, and it is the one with the largest
body: `PX4-Autopilot/test/phase5_navigator_landing_binding_test.py`, 128015 bytes, 2174 lines, 55
tests. It is carried whole (`@@ -0,0 +1,2174 @@`) because the curated 18-file snapshot has no copy of
it — but the file existed before the snapshot was taken, with different content, so the pair's
declared pre-image for this path is `/dev/null` when the truth is "the file, as it stood before this
revision's step 6 edited it".

**That it pre-existed is measured, on four independent grounds:**

* `outputs/phase5_g005_implementation/pre_change/battery.log` — the pre-change battery, mtime
  `2026-10-08 22:52 PDT`, six minutes **after** the snapshot's `22:46:13 PDT` — records
  `argv=[python3, test/phase5_navigator_landing_binding_test.py] … Ran 55 tests in 28.378s / OK`, from
  cwd `PX4-Autopilot`, exit 0. A file cannot be run before it exists, and 55 is the same count the
  live file reports.
* `outputs/phase5_g005_implementation/baseline_record.md` §4 ("Pre-change test battery") lists the same
  suite, `55 | OK`.
* `outputs/phase5_g003_evidence/mutation_probe_rework.stdout.txt` names it on `2026-09-29 18:42` —
  nine days before the snapshot.
* The live file carries this revision's step-6 edit (`driver_source=None, codec=None` in
  `build_and_run_harness`, live lines 842/859/866-869) — an edit presumes a prior version, and the
  other fourteen whole-file rows have no pre-snapshot reference at all.

**Consequences, all of them mechanical:**

* *Forward.* Applying the pair's `@@ -0,0 +1,2174 @@` hunk to a tree that already contains the file
  **appends** to it rather than replacing it. The pair therefore does not turn a pre-G005 tree into
  this tree for this one path.
* *Reverse.* The `@@ -1,2174 +0,0 @@` hunk **empties** the file (0 bytes, still present) instead of
  restoring its pre-change content. §7 below no longer lists it among the files to delete, because
  deleting it would remove a file the pre-change tree had.
* *The pre-change bytes are not retained anywhere in this delivery.* `baseline/` holds 18 files and
  this is not one of them; a filesystem-wide search finds no other copy of the name (only the live
  file, the staged copies under `/tmp`, and emptied copies left by the verifiers). So the pair cannot
  be repaired into a true pre-change↔live diff for this path **from anything on this machine**: the
  pre-image does not exist to be diffed against. This was re-searched under plan `b2cc5ef3` across ten
  further sources — Git objects and reflog, `git stash`, `git fsck --lost-found`, the `__pycache__`
  `.pyc` (compiled 75 s *after* the source's own mtime, so post-edit), the staged `/tmp/rt_*` and
  `/tmp/mut2` trees, editor sidecars, archives and bundles, and the host-shared `/mnt/hgfs/vm_share`
  (whose only Phase 3/4 archive is dated 2026-08-20 and contains zero `phase5` entries). Every one is
  ruled out with its reason in
  `outputs/phase5_g005_construction/guard_admission/pre_image_hunt.md`; the conclusion is unchanged and
  is registered, not waived.
* *This is a gap that predates step 12.* It belongs to the snapshot curation — the 18-file set was
  chosen for the files this revision rewrites, and this file was added to the delivery's patch set
  later, after the snapshot had been taken.

**Recorded as a limitation rather than repaired, and why that is the honest half of the fix.** What
step 12 can do is stop the delivery claiming something false about the file: the table no longer calls
it a creation (§1.1, §1.3), §1.2 says what the round trip does and does not prove for it, §7 gives the
migrator a rollback that does not destroy it, and the erratum below names the sentence in the delivery
document that still says otherwise. What step 12 cannot do is manufacture the pre-image. If a copy of
the pre-step-6 file is produced from anywhere — another machine, another snapshot — dropping it in as
`outputs/phase5_g005_implementation/baseline/PX4-Autopilot/test/phase5_navigator_landing_binding_test.py`
and re-running `regenerate_patches.sh` converts this row into an ordinary `preexist = yes` diff, and
the round trip then exercises it as one. Until then it stays a whole-file creation with a wrong
declared pre-image, and it is named in the round's return as the second item the executor did not
decide.

**Where the misclassification came from, checked rather than assumed.** It is step 12's own, and it is
not inherited from the delivery document. `docs/phase5_g005_implementation_delivery.md` never
classifies this path: its §2.9 "New files, not diffs — carried whole" table lists the seven reserved-
vision / consumer-rebuild-proof / phase3-differential files, and its §3 rollback operates on **its own
11-file patch**, which does not carry `phase5_navigator_landing_binding_test.py` at all — a reader
following the delivery document would neither create nor delete it. The "creation" label enters with
the pair this step generates: the previous step-12 pair carried the path as a whole-file creation, and
§1.1/§7 of this document repeated that classification. So the correction belongs here and in §7, and
the delivery document needs no erratum.

---

## 2. The three-declaration rollback

R1's second step restored the three `WheelController` state declarations to the bare form Phase 3 had.
Verified by direct `diff` of the baseline copy against the live file:

    baseline/…/fw_wheel_controller.h:74-76            live/…/fw_wheel_controller.h:108-110
        float _last_output;                               float _last_output;
        float _integrator;                                float _integrator;
        float _body_rate_setpoint;                        float _body_rate_setpoint;

`fw_wheel_controller.h` is `+34/−0` against its pre-image. The 34 added lines are the
`clear_phase5_owned_state()` method and its comment; **there is no initialiser delta, and no removed
line at all**. The delivery document's §10.4 and §14.2 item 1 still describe this revision as *adding*
`{0.f}` initialisers and call the concern they address open. Both are stale: the file carries no
initialiser in either tree, and §2.7's forward-patch excerpt showing `-float _last_output;` →
`+float _last_output{0.f};` describes a revision that was never merged.

Consequences for a migrator:

* **Rollback of the three declarations is a no-op.** There is nothing to revert; the live declaration
  is the Phase 3 declaration. The three fields are indeterminate before first use in *both* trees,
  which is the reason `clear_phase5_owned_state()` exists and the reason it is not a synonym for
  "never run".
* **Do not apply §2.7's excerpt.** Applying it would introduce an initialiser that neither the
  verified tree nor the differential's byte-identity claim was taken against, and
  `phase5_phase3_differential_test.py:931-954`
  (`test_the_three_state_declarations_are_byte_identical_to_the_pre_change_ones`) asserts the bare
  form explicitly.

---

## 3. Phase 5 increments — what changes aircraft behaviour

Of the 28 files, these are the ones whose changes could alter what the aircraft does. Everything else
in the pair is test or documentation material.

| File | What the increment is |
|---|---|
| `runway_takeoff/Phase5Rollout.{h,cpp}` | the ledger: reservation, consumption, receipts, rebuild proof, obligation states, and the refusals that keep an OWED obligation un-revivable by vision |
| `FixedwingAttitudeControl.{hpp,cpp}` | the wheel consumer inside the existing Phase 3 attitude controller: registry attach, the `frame_bound` binding of the control frame to the status frame, the freshness lease, the Phase 5 frame arm at `:708`, and `release_phase5_wheel()` |
| `fw_wheel_controller.h` | `clear_phase5_owned_state()` only — a new method, no behaviour change to any existing call |
| `FixedWingModeManager.{hpp,cpp}` | the ledger attach gated on `P5R_EN`, the wheel report the manager publishes, the cleanup fault, the readiness signals |
| `msg/LandingGearWheel.msg` | the wheel report gains the consumer purpose / result / token / instance fields |
| `msg/Phase5RolloutStatus.msg` | the rollout status topic |

Gates that bound all of it, read from the source rather than from a summary:

* `PARAM_DEFINE_INT32(P5R_EN, 0)` — the default is **off**. With `P5R_EN = 0` the manager publishes
  every status as `FRAME_PURPOSE_LEGACY` / token 0, the consumer's purpose guard returns, and no
  Phase 5 steering arm can be taken. `P5R_EN` appears only under `src/modules/fw_mode_manager/` —
  nothing in `ROMFS/` sets it, so no airframe enables it.
* The Phase 5 arm exists only behind `FRAME_PURPOSE_PHASE5_VISION` with a non-zero ownership token,
  younger than 1 s, and not accepted by the ledger.
* Phase 5 writes **no** throttle and **no** longitudinal setpoint. It contributes to the wheel path
  only; PX4 remains the sole final wheel publisher.

---

## 4. Messages and generated code

| | |
|---|---|
| `msg/LandingGearWheel.msg` | `+35/−0` — fields appended; no field removed, no field retyped |
| `msg/Phase5RolloutStatus.msg` | `+84/−0`, and a pre-image exists, so the file existed before this revision |
| `msg/CMakeLists.txt` | `+6`, **not in the pair** — see below |
| `src/modules/mavlink/mavlink/message_definitions/v1.0/development.xml` | **unmodified** (`git diff` empty) |
| generated `uORB/topics/*.h` | regenerated in-tree by each build; present in both `build/px4_sitl_default/` and `build/px4_sitl_test/` |

* **uORB generated code.** Both messages only gain fields, so the generated structs grow and the new
  constants appear (`WHEEL_CONSUMER_PURPOSE_PHASE5_CLEANUP` is present in
  `build/px4_sitl_default/uORB/topics/landing_gear_wheel.h`). Each tree generates its own headers, so
  there is no mixed-layout case inside one tree.
* **MAVLink CRCs are unaffected by the pair.** `development.xml` is unmodified, so no MAVLink message
  definition moves and no custom-message CRC changes. `PHASE5_LANDING_EVIDENCE` (id 42002) and
  `PHASE5_LANDING_STATUS` (id 42003) already exist at PX4 HEAD and carry no quality, edge-risk or
  edge-recovery field — the eight payload fields the bridge sends, plus `target_system` and
  `target_component`.
* **`msg/CMakeLists.txt` is a migration prerequisite outside the pair.** The live tree registers six
  `Phase5*.msg` files (`+6` against HEAD). The pair does not carry that file because the snapshot does
  not, and the snapshot does not because it is a curated 18-file pre-image rather than a tree copy.
  A migrator building from snapshot + pair must add the six registration lines themselves, or the
  Phase 5 topics are not generated at all. This is stated rather than fixed, because whether the
  registration lines belong to *this* revision or to an earlier one is not something the snapshot can
  settle.

---

## 5. The test-only build target

`src/modules/fw_att_control/CMakeLists.txt` `+5/−0`, the last lines of the file:

    px4_add_functional_gtest(SRC Phase5G005LifecycleTest.cpp LINKLIBS modules__fw_att_control modules__fw_mode_manager)

* `px4_add_functional_gtest` is **pre-existing** — it is defined at `cmake/px4_add_gtest.cmake:81` at
  PX4 HEAD and that file is unmodified (`git diff` empty). This revision does not add the macro.
* The macro opens with `if(BUILD_TESTING)` and builds via
  `add_executable(${TESTNAME} EXCLUDE_FROM_ALL …)`, so in a normal firmware configuration it is a no-op
  and the target is not even constructed. No board's firmware gains a translation unit or a link line.
* The test source lives inside the production module directory because that is where the macro builds
  its target from. It is the one `g005` file that touches `src/`, and it adds no production behaviour.
* The four other `g005` files under `test/` reach no `CMakeLists.txt` at all, so they add zero build
  surface.

---

## 6. Hardware version and board-type prerequisite

Read from the trees, this round:

| | |
|---|---|
| hardware tree | `PX4-Autopilot-hw-phase34/`, branch `codex/phase34-shared-rudder-wheel`, HEAD `8150bce48f` ("Restore NxtPX4 supply health checks"), working tree **clean** |
| lineage | `8150bce48f` is a descendant of both this repo's PX4 submodule HEAD `d2da5c6aff` ("Add Phase 4 native handoff recovery controls") and the frozen Phase 3 commit `655c776160` |
| Phase 5 present? | **no** — zero files under `runway_takeoff/` matching `Phase5*`, and `msg/Phase5RolloutStatus.msg` **absent** |
| Phase 3 airframe | `22000` present in the airframe lists |
| board targets | `boards/hkust/nxt-v1`, `boards/hkust/nxt-dual` — **not** `boards/nxt-v1`/`boards/nxt-dual` as §6.2 of the delivery document says |
| firmware artifacts | `build/hkust_nxt-dual_default/hkust_nxt-dual_default.{px4,bin,elf}`, dated **2026-09-12 11:30** |
| touched this round? | **no** — zero files under the hardware tree modified since 2026-10-09 00:00 |

So the hardware tree is exactly where §6.2 left it, and nothing this round built, flashed or wrote
anything into it.

**The migration is blocked, and the block is not patch fuzz.** `forward.patch` is expressed against a
tree that already has Phase 5. The hardware tree has none: the consumer's side of the patch adds
`#include "../fw_mode_manager/runway_takeoff/Phase5Rollout.h"` and
`#include <uORB/topics/phase5_rollout_status.h>`, and the hardware tree has neither the header nor the
message. Bringing the Phase 5 baseline to the hardware tree is a different, larger piece of work than
this goal's approved incremental change, so it is **reported, not done**.

### 6.1 Prerequisites before any hardware write

1. The Phase 5 baseline decision — whose work brings Phase 5 to the aircraft tree, and under what
   authority. This plan's constraints exclude it.
2. **The flight-controller board named.** The hardware tree carries `hkust/nxt-v1` and `hkust/nxt-dual`
   and has built `hkust_nxt-dual_default`, but nothing in this round establishes which board the
   aircraft actually carries. Until it is named, no target is built, flashed or claimed.
3. The frozen Phase 3-only source restored from `655c776160` with its recorded submodule versions
   (MAVLink `b72b9e85c1d81a1aef0adea55cd4593fbedaae97`), per `docs/phase3_hardware_migration.md` §2.
   The companion link's `development.xml` must come from the same frozen tree or the custom-message
   CRCs will not agree.
4. The post-landed camera-view question answered with evidence. Nothing this round ran the camera; the
   whole delivery is host-side, so the question is untouched and still open.
5. Simulation and hardware acceptance authorised separately by the operator. This document authorises
   neither, and no SITL session was started in this round.

---

## 7. Reversible rollback

To return the **28 files of the pair** to the state the pair declares as pre-change:

1. `patch -p1 -R < outputs/phase5_g005_construction/step12/forward.patch` from the repo root, or
   equivalently `patch -p1 < …/reverse.patch`. **This single command covers all 28 rows, the guard
   included.** The pair diffs `PX4-Autopilot/test/phase5_session_record_snapshot_test.py` against its
   real pre-change bytes (`+21 −5` over the 597-line step-5 capture) and its reverse restores them
   byte-for-byte by `cmp` (§1.2). Do **not** additionally apply
   `guard_admission/reverse.patch`: its guard block is byte-identical to the block this patch already
   applies, compared in both directions (§1.2), so running it as a second step is a double revert, not
   belt-and-braces. The earlier shape of this pair *did* need a separate guard step, because it
   *emptied* the guard rather than reverting it — the `G005-GUARD-PATCH-WRONG-PREIMAGE` finding — and
   the standalone pair is now a redundant copy kept for the admission verification, not a step in this
   ordering.
2. Delete the **fourteen** files that have no pre-image — the reverse patch empties them, it does not
   unlink them:
   * `PX4-Autopilot/src/modules/fw_att_control/Phase5G005LifecycleTest.cpp`
   * `PX4-Autopilot/test/phase5_g005_consumer_boundary_driver.cpp`
   * `PX4-Autopilot/test/phase5_g005_phase3_legacy_status_probe.cpp`
   * `PX4-Autopilot/test/phase5_g005_production_driver.cpp`
   * `PX4-Autopilot/test/phase5_g005_production_test.py`
   * `PX4-Autopilot/test/phase5_phase3_differential_harness.cpp`
   * `PX4-Autopilot/test/phase5_phase3_differential_test.py`
   * `PX4-Autopilot/test/phase5_phase3_wheel_differential_harness.cpp`
   * `PX4-Autopilot/test/phase5_reserved_vision_harness.cpp`
   * `PX4-Autopilot/test/phase5_reserved_vision_production_test.py`
   * `PX4-Autopilot/test/phase5_consumer_rebuild_proof_harness.cpp`
   * `PX4-Autopilot/test/phase5_consumer_rebuild_proof_test.py`
   * `PX4-Autopilot/test/phase5_registry_harness.cpp`
   * `ros_ws/src/phase5_landing_heading/tests/test_phase5_quality_edge_transport_matrix.py`
3. **Do not delete `PX4-Autopilot/test/phase5_navigator_landing_binding_test.py`**, and do not treat
   step 1 as having restored it. It is the fifteenth `no` row and it is **not** a file of this
   revision (§1.5): the reverse patch empties it to 0 bytes rather than restoring the content it had
   before this revision's step-6 edit, because the pair's pre-image for that path is `/dev/null` when
   the truth is "the file as it stood before step 6". Deleting it as well would leave the tree without
   a file the pre-change tree had. Its pre-change bytes are **not retained anywhere in this delivery**
   and are not recoverable from this machine, so a rollback that has to restore *that* path needs the
   pre-change copy from outside this delivery. Everything else in the tree is unaffected: the pair is
   byte-exact in both directions for the other **27** files — including the guard, which is one of
   them now — and the 27 are proved by `cmp` over a staged copy, not by inspection (§1.2).

Both directions are byte-exact and were proved by `cmp` over a staged copy, not by inspection
(§1.2). The `†` row is the one place where "byte-exact" is exactness against a declaration that is
itself wrong, which is why it is called out here rather than folded into the count.

The pre-change state itself is retained: `outputs/phase5_g005_implementation/baseline/` holds full
copies of the 18 in-scope files, with `baseline_manifest.txt` as its sibling at
`outputs/phase5_g005_implementation/baseline_manifest.txt` (not inside `baseline/`).

---

## 8. Evidence classes

Stated explicitly, because the three are not interchangeable.

| Class | What this round has |
|---|---|
| **Automation / host execution** | everything. The command set, the six lifecycle scenarios, the production driver differential, the Phase 3 differential, the lifecycle gate, the acceptance gate, and the ROS matrix all run on this host against host-built binaries. |
| **Simulation (SITL / Gazebo)** | **none.** No `gzserver`, `gzclient`, PX4 SITL binary or MAVLink session was started in this round; the recorded command sets were scanned for all four and contain none. A no-competition-controller limb, a readiness-before-handoff limb, a contact-vs-nominal limb and an end-to-end SITL run remain absent, as §13 of the delivery document says. |
| **Real aircraft** | **none**, and none is claimed. No aircraft was connected, no firmware was built for a board, nothing was flashed, and the hardware tree was not written to. |

---

## 9. Command set results

`step12/run_verification.sh` was run once, on the finished candidate, from `18:10:38Z` to `18:29:20Z`
(1122 s wall). Every row below is the exit status that command actually returned; the per-command cwd,
exact argv, `PATH`, `PYTHONPATH`, `timeout` bound, start and end timestamps and raw output are in
`logs/<name>.log`, and the console record is `logs/run_verification.console`.

| # | command | exit | s | log |
|---|---|---|---|---|
| 1 | `pins` — the five frozen files, re-hashed | 0 | 0 | `pins.log` |
| 2 | `pinned_binding_suite` | 0 | 27 | `pinned_binding_suite.log` |
| 3 | `pinned_evidence_validity` | 0 | 0 | `pinned_evidence_validity.log` |
| 4 | `pinned_neutral_reset` | 0 | 11 | `pinned_neutral_reset.log` |
| 5 | `pinned_rollout_snapshot` | 0 | 2 | `pinned_rollout_snapshot.log` |
| 6 | `pinned_full_chain` | 0 | 259 | `pinned_full_chain.log` |
| 7 | `reserved_vision_production` | 0 | 10 | `reserved_vision_production.log` |
| 8 | `consumer_rebuild_proof` | 0 | 2 | `consumer_rebuild_proof.log` |
| 9 | `phase3_differential` | 0 | 94 | `phase3_differential.log` |
| 10 | `fulltree_class` | 0 | 84 | `fulltree_class.log` |
| 11 | `evidence_admission` | 0 | 29 | `evidence_admission.log` |
| 12 | **`session_record_snapshot`** | **1** | 4 | `session_record_snapshot.log` |
| 13 | `landing_geometry_snapshot` | 0 | 1 | `landing_geometry_snapshot.log` |
| 14 | `landing_geometry_native` | 0 | 3 | `landing_geometry_native.log` |
| 15 | `mission_overlay_snapshot` | 0 | 1 | `mission_overlay_snapshot.log` |
| 16 | `landing_fault_snapshot` | 0 | 1 | `landing_fault_snapshot.log` |
| 17 | `ros_phase5_all` | 0 | 1 | `ros_phase5_all.log` |
| 18 | `ros_matrix` | 0 | 1 | `ros_matrix.log` |
| 19 | `lifecycle_build` | 0 | 1 | `lifecycle_build.log` |
| 20 | `lifecycle_gate` | 0 | 6 | `lifecycle_gate.log` |
| 21 | `production_driver` | 0 | 59 | `production_driver.log` |
| 22 | **`acceptance_gate`** | **1** | 505 | `acceptance_gate.log` |
| 23 | **`phase3_state_test`** | **1** | 0 | `phase3_state_test.log` |
| 24 | `triad_hash` | 0 | 0 | `triad_hash.log` |
| 25 | `firmware_build` | 0 | 21 | `firmware_build.log` |

`overall_rc=1`: twenty-two of the twenty-five exit 0, and the three that do not are commands 12, 22
and 23 — one cause between them, since command 22 is the gate whose refusal command 12 causes, and
command 23 is the waived Phase 3 failure §9.2 describes. Command 1 re-hashes the five pins in place
rather than copying step 11's table; all five match byte-for-byte.

### 9.1 Command 24 — the frozen triad has not moved

`8e894adefd10e5bf38ba64cf03c4e66e3aafbb4590ced42227c345aa219f158f`, computed this round from the
three on-disk files. The three files date to 2026-09-24 (`.jinja`) and 2026-09-29 (`.sdf`,
`.sdf.last_generated`) — all four weeks before this revision began — so this is a Phase 3 asset this
revision did not touch, which is what §8 of the delivery document claims and what the plan's third
prohibition requires.

### 9.2 Command 23 — `phase3_state_test` fails, and the failure is reviewed and waived

`Ran 27 tests … FAILED (failures=3)`, exit 1. The three are
`test_front_contact_plane_matches_the_measured_rear_contact_depth`,
`test_front_steer_mapping_preserves_the_verified_phase3_sign` and
`test_phase4_passive_trace_is_built_and_sdf_is_synchronized` — the SDF assertions that CLAUDE.md
records as having "historically lagged the SDF and fail until synced".

This is **pre-existing, not caused by this revision**, and it is *already waived*:
`scripts/verify_phase5.py` carries the operator addendum `.omx/plans/phase5-g001-baseline-waiver-20260929.md`,
and the gate report from command 22 states it explicitly —

    "px3_state_raw_exit_code_nonzero": true,
    "waived_failures_still_visible": [ { "entrypoint": "px4_phase3_ground_alignment_state",
        "raw_exit_code": 1, "waived_failure_ids": [ …the same three… ] } ]

— with `continuing_waiver_fingerprint.matches: true`, matching the reviewed fingerprint on all four
components (SDF, `.last_generated`, the test file and the Gazebo submodule revision). The evidence that
it cannot be this revision's doing is independent of the waiver: the test file's mtime is
`2026-08-17T00:57`, the two SDF files' is `2026-09-29T01:51`, the `.jinja`'s is `2026-09-24T10:52`,
none of the three is in the patch pair, and the test reads those files and no Phase 5 source. The
waived-and-still-visible check is the gate working: it is designed to keep a waived failure in view
rather than convert it into a silent pass.

**Independent verification added the strongest form of that evidence, and it needs no waiver to
read.** The same suite was run as part of the **pre-change battery** on `2026-10-08 22:52 PDT`, before
any of this revision's edits existed, and it failed the same way:

    outputs/phase5_g005_implementation/pre_change/phase3_ground_alignment_state_test.out
    ...FF.............F........
    FAIL: test_front_contact_plane_matches_the_measured_rear_contact_depth
    FAIL: test_front_steer_mapping_preserves_the_verified_phase3_sign
    FAIL: test_phase4_passive_trace_is_built_and_sdf_is_synchronized
    Ran 27 tests in 0.004s
    FAILED (failures=3)

Diffing that file's three failure blocks against this round's `logs/phase3_state_test.log` — the
tracebacks, not just the test IDs — reports **no differences**. So the failure is not merely "waived";
it is the identical failure, at the identical three assertions, with the identical 27-test count, on
both sides of this revision. That is what makes it pre-existing in the strict sense rather than in the
"it was already like that when we looked" sense, and it is why the gate's waiver is the right
disposition rather than a convenience.

### 9.3 Command 12 — the blocker: a new reader of the session record

`phase5_session_record_snapshot_test.py` exits 1 with exactly one failure:

    FAIL: test_the_record_has_exactly_one_kind_of_px4_consumer_and_it_only_derives_geometry
    AssertionError: Lists differ: [] != ['PX4-Autopilot/test/phase5_g005_production_driver.cpp']
    Ran 16 tests … FAILED (failures=1)

**Cause, located exactly.** That test is a source-text closure check: it walks `src/`, `msg/`,
`ROMFS/`, `boards/` and `test/` and fails on any file outside its allowlist whose text contains the
string `phase5_session_record` (`phase5_session_record_snapshot_test.py:457-500`). This revision's
own step-6 production driver is such a file. It reads the manager's published session identity to
build its verdicts and says so:

    PX4-Autopilot/test/phase5_g005_production_driver.cpp:233-239
        // The identity the manager published for this flight, read back off the topic it publishes it
        // on, so every verdict below is built from the manager's own session rather than from a value
        // this driver chose.
        phase5_session_record_s record{};
        const bool record_read = sim_read(ORB_ID(phase5_session_record), record);

The driver's reads are only `record.armed_session_id` and `record.px4_boot_nonce`, and they go into
*test verdicts* — never into a setpoint. So the invariant the guard's docstring protects ("the record
is still an observation") is not violated; the closure rule it enforces is, and the test says so in
its own words: "a new file that starts reading the record fails here".

**Why it was not seen before.** This is the first time the command set has been run against this
revision. The guard is not one of the five pinned files and is not in the patch pair at all — this
revision does not modify it — and no earlier round executed it, so the prior revision's `partial`
status was carried without this result.

**Why it is a blocker for the gate.** `scripts/verify_phase5.py` discovers 21 Phase 5 modules
including this one, and the gate report records the consequence directly:
`phase5_coverage.runs[14].verdict = {acceptable: false, classification: "rejected"}` and
`aggregate_acceptance.accepted: false`. Every other reported failure in the gate is the waived Phase 3
one of §9.2; this is the only unwaived one.

**What is not done about it, and why.** Two repairs exist and neither is taken here:

* *Admit the driver to the guard's allowlist.* One name in `PX4-Autopilot/test/phase5_session_record_snapshot_test.py`,
  with a comment in the style the G003 entries already use. This is the remedy the test's own header
  describes ("G003 moved this boundary deliberately … its files are listed above") — but it was taken
  by a *review* then, and editing a pre-existing check so that one's own new file passes it is not an
  executor's call.
* *Stop the driver reading the record.* Costed, not taken: the guard matches the bare substring, so
  the driver cannot even name the type `phase5_session_record_s`, and `managerVerdict()` — the
  harness's shared verdict builder, in a **pinned** file — takes that type as its parameter. Avoiding
  the token therefore means re-implementing `managerVerdict()` inside the driver, which duplicates the
  builder the driver exists to share with the binding suite. It is also worth recording what the
  probe found while costing this option: the identity *is* available on this revision's own
  `phase5_rollout_status` (the manager fills both fields from the same session record at
  `FixedWingModeManager.cpp:3104-3105` in the pre-change tree and `:3630-3631` here), and a probe
  build printed byte-identical values from both topics in both `P5R_EN` batteries
  (`armed_session_id=1`, `boot_nonce=5eed1234`). The identity source is therefore not what is
  contested; the guard's closure rule is.

The decision was therefore put to the operator rather than taken, and it was the reason this delivery
was returned as `needs_operator_decision` rather than `completed`. It has since been decided and
implemented — see §9.3.1.

### 9.3.1 Resolution — the driver is admitted, under plan `b2cc5ef3`

The operator content decision (`source=bridge:technical-plan-revision:20261010:G005:driver-guard-order-R1`,
`request_id=d3507a0e-c0f0-497b-913f-896e197306e8`) selected **`admit-driver-to-guard`**. The first
ordered revision of the follow-up plan was then rejected by independent plan review with finding
**R1 (major)** — it placed plan review and confirmation *after* the implementation steps, a
confirmation-dependency cycle. Plan `b2cc5ef3` is the order-corrected revision; its
`material_confirmation` was consumed at `2026-10-09T19:13:38.932Z`.

The first option above was implemented, and only it. The driver is admitted **by exact path**
(`G005_RECORD_CONSUMERS`), with a comment in the G003 style; `search_roots`, the scanned-suffix set,
the `"phase5_session_record_snapshot" in path.name` exemption, every other allowlist entry and every
other assertion are unchanged. There is no directory-wide, extension-wide or prefix-wide exemption.
Re-reading the driver at `:236-237` confirms what §9.3 asserts: `armed_session_id` and `px4_boot_nonce`
feed **test verdicts**, never a setpoint.

Evidence, with real cwd/argv/exit in `guard_admission/logs/`:

| run | result |
|---|---|
| positive: full guard | `Ran 16 tests … OK`, exit 0 |
| negative control: one unadmitted reader under `test/` | `FAILED (failures=1)`, exit 1, offender list `[] != ['…/phase5_g005_unadmitted_reader_probe.cpp']` — **1** element, exactly the probe |
| after removing the probe | `Ran 16 tests … OK`, exit 0 |

The negative control is what keeps this from being "a whitelist widened for one's own file": a new
reader placed in the same directory the admitted driver occupies is still refused, and refused alone.
Guard pre-image `5e318e65…` (33 294 B) → post-image `86371d19…` (34 349 B); the change reverses
byte-for-byte in both directions via `guard_admission/forward.patch` / `reverse.patch`.

**The gate then accepts.** Re-running the full acceptance gate on the repaired candidate
(`step12_after_guard/logs/acceptance_gate.log`, same cwd/argv, `2026-10-09T19:18:54Z`, `elapsed_s=488
exit=0`) gives `aggregate_acceptance.accepted: true` with `reasons: []` — empty, from length 1. The
`continuing_waiver_fingerprint` still matches and the three Phase 3 IDs remain listed under
`waived_failures_still_visible` with raw exit 1, so §9.2's classification is untouched and the gate
still reports underlying suite status separately from aggregate acceptance.

**Consequence for this manifest, stated because it is a migration instruction and not a note:** the
28th row of the pair, `test/phase5_session_record_snapshot_test.py`, is one this round *edits*. The
pair carries it as a four-hunk diff against the step-5 capture (§1.1, §1.2), so the reverse patch
reverts it like any other edited file and §7 needs no separate guard step. The pre-image was the whole
of the defect — the earlier pair emptied it because its pre-image lookup had fallen through to
`/dev/null` — and the fix is `regenerate_patches.sh` consulting the capture, not a special case
anywhere in the rollback.

**The negative control's argv record.** `guard_admission/verify_guard_admission.sh` now writes each
run's header from the `"$@"` array it actually executed, so the recorded argv *is* the executed argv by
construction. The earlier hand-written logs said `python3 -m unittest …` while the script's line 66
runs `python3 test/phase5_session_record_snapshot_test.py` followed by the two closure case names: the
expected refusal is genuinely logged and the verdict stands, but the argv text did not come from the
call. Those originals are preserved unaltered under `guard_admission/logs/pre_rework/` with their
sha256 values and an `ARGV_RECORD_PROVENANCE.md` note stating exactly this, so the audit trail shows
both the original record and its correction rather than the correction alone.

### 9.4 The two build commands and the two ROS commands

`lifecycle_build` (command 19) built `px4_sitl_test` and `functional-Phase5G005Lifecycle` inside the
plan's 2400 s cap and exited 0; `lifecycle_gate` (command 20) then ran the R2 wrapper, which drives the
six scenarios one process each under its own 120 s per-scenario bound — 0. `firmware_build` (command
25) built `px4_sitl_default` in 21 s. `ros_phase5_all` (17) and `ros_matrix` (18) both exited 0.

Note what command 19 does *not* say: `px4_sitl_test` is a **host test configuration**, not SITL. No
`gzserver`, no `gzclient`, no MAVLink session and no PX4 SITL binary was started by any command in this
set — the same statement §8 makes, and this round it is measurable rather than asserted.

---

## 10. The independent verification, reconciled

Step 12's output was handed to an independent verification pass — eleven agents, one per claim
dimension, each adversarial: a dimension's claim survives only if no agent can falsify it, and every
finding is then handed to a separate refutation stage whose default is "refuted unless it reproduces".
It ran read-only against the tree; where it applied a patch it staged a copy under `/tmp`. Its journal
is the workflow's, not this document; what follows is the disposition of everything it returned, with
the two items that changed the delivery named first.

**Repaired — the eight-file omission (§1.4).** Confirmed, not refuted: the pair on disk carried 19
file headers and named none of the eight files that `run_verification.sh` executes or compiles. The
pair was regenerated to 27 files and round-tripped 27/27 in both directions, rc 0 (§1.2). All three of
that pair's file-set derivations, and both omissions they caught, are in §1.4. (Superseded later: the
fourth regeneration took it to 28 files and the sixth — the pair in §1 — round-trips 28/28 with rc 0;
the 27 above is what *that* pass did.)

**Not repaired — the `†` row (§1.5).** Confirmed, not refuted: `phase5_navigator_landing_binding_test.py`
pre-existed the pair's declared pre-image, so the pair carries it as a creation and neither direction
is a true pre-change↔live patch for that path. There is nothing on this machine to repair it *with* —
the pre-change bytes are retained nowhere. §1.1, §1.2, §1.3, §1.5 and §7 were corrected so that the
delivery no longer claims the file is new and no longer tells a migrator to delete it; that is the
whole of the repair available here, and the file is named in the round's return as one of the two
items the executor did not decide.

**Refuted — "this revision edited the frozen Phase 3 sources".** The measurements reproduce exactly
(three of the four `FROZEN_PHASE3_SHA256` files are ` M` against HEAD, and the frozen digests equal the
modified working tree, so the freeze asserts "Phase 5 did not move them" rather than "nobody ever
edited them"). What does not survive is the defect characterisation: the three edits belong to the
separate Phase 3 hardware-migration workstream, are absent from this revision's change set, and the
record already qualifies the claim this way at `execution_record.md:675-680` and
`docs/phase5_g005_review_addendum.md:22-26`. Pre-existing, plan-declared out-of-scope state — not a
finding against this candidate. Nothing changed here; it is recorded because a reviewer will meet the
same three dirty files.

**Refuted — "the reverse patch does not delete the whole-file creations".** The mechanism is real and
ordinary GNU `patch` semantics (without `-E` a hunk that empties a file truncates it and leaves it), and
this document already says so in §1.2 and prescribes the delete step in §7 — which is what the
finding's own evidence concedes. Not a defect; §1.2 now states it for fifteen rows rather than seven.

**Reproduced, no defect.** The five-pin lock (all five hashes match), the step-8 matrix's production
tokens, and the step-9/10 claims all verified. Four things came out of those passes as **notes about
evidence rather than about behaviour**, and they are recorded here because a reviewer should have them:

* *One pinned file has no retained baseline copy.* `baseline/` holds four of the five pinned files;
  `phase5_evidence_validity_state_test.py` is not among them and is not in `baseline_manifest.txt`, so
  its "unchanged" status rests on the pre-change hash recorded at `baseline_record.md:43`
  (`862c9193…`, equal to the live file), not on a byte comparison against a retained artifact.
* *A superseded baseline records different hashes for two of the "unchanged" files.*
  `outputs/phase5_g005_corrected_baseline/baseline_snapshot.json` (2026-10-03) records
  `e140e8eb…` for `phase5_evidence_validity_state_test.py` and `5de8ada8…` for
  `phase5_rollout_snapshot_test.py`. Against the baseline this delivery names — the Oct 8
  `outputs/phase5_g005_implementation/` set — both are unchanged, so the claim holds; measured against
  the Oct 3 snapshot a reviewer would wrongly read drift. The lock is against the Oct 8 baseline.
* *The "five pinned files" set is defined by the record, not by the plan.* Neither
  `.omx/plans/ralplan-handoff-phase5-landing-heading-v3.json` nor the test spec pins any file; the
  binding definition is `baseline_record.md` §2 together with `run_verification.sh`, and both pin the
  same five. The claim holds, but the plan cannot be cited as its authority.
* *Two counts in the execution record were wrong and are corrected.* The mavlink-mentioning records in
  `step9_commands.json` are 16 (8 case-sensitive), not 12; and `step9_downstream_observation.md` is
  40 724 bytes, not 36 146. Both were re-measured here before the correction; neither touches a
  conclusion, and both corrections are in place.

**One thing the verification could not do, and the command set did instead.** It confirmed the
differential's `35 tests … OK` from the recorded artifact rather than by re-running it, because the
build trees were held by `run_verification.sh` for the whole of its window. That gap is closed by the
command set itself: command 9 re-ran the same suite against the tree this candidate ships —
`logs/phase3_differential.log`, `Ran 35 tests in 93.773s`, `OK`, exit 0 — so the suite is executed
evidence for this revision and not only a recorded artifact. The verification's own caveat is kept
here because it is the correct way to read anything that *only* the artifact covers.

### 10.1 The bounded rework review, reconciled

A second, bounded review followed the §9.3.1 work and returned three findings. Two are fixed, one is
executed — and for that one the *status* is deliberately left where it was.

| finding | severity | disposition |
|---|---|---|
| `G005-GUARD-PATCH-WRONG-PREIMAGE` | major | **fixed.** `regenerate_patches.sh` resolves the guard row's pre-image from the step-5 capture instead of falling through to `/dev/null`; the row is now an ordinary four-hunk diff, its reverse restores the 597 captured bytes by `cmp`, and §7's rollback ordering covers it in a single command. §1, §1.1, §1.2, §1.3, §7, §9.3.1. |
| `G005-F1-PAIRED-EXPERIMENT-MISSING` | major | **executed; F1 stays open.** The paired per-cycle experiment the plan's step 10 asked for was designed and run; the counterexample is now attributed by measurement. The experiment, its tape and its venue limitation are in `execution_record.md`; the finding's status is *not* closed here, because closing it is the independent implementation review's call. |
| `G005-NEGATIVE-CONTROL-ARGV-MISMATCH` | minor | **fixed.** The runner now writes each run's header from the argv it actually executed; the hand-written originals are preserved under `guard_admission/logs/pre_rework/` with shas and a provenance note. §9.3.1. |

**The F1 experiment, in one paragraph.** `test/phase5_g005_consumer_boundary_driver.cpp` grew a
`section=pairing` that holds one real reservation (`reserveVision` → `allocated=1`, `token=3`,
obligation `possibly_owned`) and then drives two cycles identical in session, token, purpose, heading,
freshness, process, instance and registration, differing **only** in whether the VISION status
timestamp equals the `fixed_wing_runway_control` timestamp (`bound=1` at offset 0, `bound=0` at offset
1 µs), with the registry's own verdict on that token printed between them
(`PAIR_VERDICT before_unbound token=3 result=ok`). The bound cycle granted — setpoint `0x3ecccccd` =
0.40, the frame heading, actually acted on, `frame_refused=0`, obligation → `active`; the unbound cycle
refused — setpoint `0x3fd9999a` = 1.70, the vehicle yaw, released, `frame_refused=1`, cleanup report
`2/2/3`, ledger still `active` with `last_refusal=ok`. Since the ledger accepted that token a moment
earlier, the refusal on the second cycle is attributable to the pairing alone, which is what F1's
counterexample needed to have excluded. Tape and build:
`step9_logs/consumer_boundary_run.log` (67 entries, 44 873 B, 25 `LEDGER` lines, exactly one `bound=0`
cycle), with the pre-experiment tape preserved under `step9_logs/pre_pairing/`.

**Two limitations this round did not remove**, both stated rather than smoothed over:

* *The pairing tape has no two-tree differential.* The production driver cannot host the experiment:
  the pre-change tree at `outputs/phase5_g005_implementation/baseline/` has **zero** `phase5`
  occurrences in `FixedwingAttitudeControl.hpp` and no registry in `Phase5Rollout.h`, so the grant arm
  is structurally unreachable there and no trajectory it prints could carry a discriminating `bound`
  column. The comparison is therefore working-tree-only, on the facility that holds a real reservation
  and a per-cycle ledger; adding a constant column to the production driver was rejected because it
  would invalidate the reviewed differential evidence without adding discriminating power.
* *One superseded `forward.patch` was overwritten and, for a time, believed lost.* The fourth pair's
  `forward.patch` (`f5e09e03…`, 829108 B) was overwritten in place by a mis-targeted `cp` during this
  rework, and no copy of those bytes existed as a file on this filesystem. Its identity is fixed by the
  surviving pre-fix `reverse.patch` (`fe0edc25…`, which still carries the `@@ -1,613 +0,0 @@` hunk that
  emptied the guard) and the pre-fix regeneration log (`58fd0d57…`). **Superseded by §10.2: the file
  has since been restored, and its bytes meet the `f5e09e03…` recorded here.** The incident happened
  exactly as this entry describes, and at the time the loss was real; what §10.2 removes is only the
  conclusion that the bytes had to stay gone.

**Re-run after the fix, because a patch change is not evidence until the checks that depend on it run
again.** Real commands, cwd, argv and exits throughout; earlier runs preserved rather than overwritten.

* *The guard.* `guard_admission/verify_guard_admission.sh` re-run at `19:47Z`:
  `positive_exit=0`, `negative_exit=1`, `negative_named_the_probe=3`, `after_removal_exit=0`,
  `verdict_rc=0` — the verdict file is identical to the pre-re-run one apart from the timestamps and
  the per-run elapsed seconds. The three logs now carry their `arg[]`/`argv_replay=` headers written
  from the invocation. Originals moved to `guard_admission/logs/pre_step11_rerun/` with `SHA256SUMS`.
* *The acceptance gate.* `python3 scripts/verify_phase5.py --evidence-dir
  outputs/phase5_g005_construction/step12_after_rework/gate`, same cwd/`PATH`/`PYTHONPATH` and 1800 s
  bound as the `step12_after_guard` run, `19:47:48Z`, `elapsed_s=370`, **`exit=0`**. Result:
  `aggregate_acceptance.accepted: true` with `reasons: []`; all **21** Phase 5 modules discovered,
  run and `passed` (the pre-repair gate had `runs[14]` `rejected`); `continuing_waiver_fingerprint
  .matches: true` on all four components; `px3_state_raw_exit_code_nonzero: true` with the one
  waiver record carrying its **three** `waived_failure_ids` intact, so the G001 waiver is still exact
  and still visible rather than absorbed. The frozen triad hashes to
  `8e894adefd10e5bf38ba64cf03c4e66e3aafbb4590ced42227c345aa219f158f`, unchanged. Both runs' dirty-state
  fingerprints are byte-identical (`project 6226f1a2…`, `px4 7a5bdee6…`, 84 PX4 entries), so the
  rework moved no file's tracked or untracked status.
* *The five pinned suites.* Three hashes still match their reviewed values exactly; the two that differ
  are the two exact differences this round is authorised to carry
  (`phase5_landing_full_chain_test.py`, `phase5_navigator_landing_binding_harness.cpp`), and both are
  the rows the pair carries.

Where a re-run's number differs from a number recorded earlier in this document, the re-run is the one
that describes the tree this candidate ships.

### 10.2 The overwritten audit patch — restored and hash-verified

`G005-AUDIT-PATCH-OVERWRITTEN` [major] held that registering the loss of
`superseded/20261009_pre_guard_preimage_fix/forward.patch` does not discharge the plan's requirement
to preserve the superseded pair and its audit, that a registered loss is not a preservation, and that
the executor may not waive the requirement itself: the bytes had to come back, or Bridge had to rule
the requirement infeasible. They have come back.

**What was never true.** The incident account was accurate and stands: a mis-targeted `cp` did
overwrite that path with the fifth pair's `forward.patch`, the fifth pair's own `reverse.patch` and
log were lost to the same regeneration, and no *copy* of the `f5e09e03…` bytes existed as a file
anywhere reachable. That last point was re-searched in this round across every mount rather than the
root filesystem alone — including the VMware host share, which the earlier hunt's `find / -xdev`
would not have entered — with the same result. What was wrong was the conclusion drawn from it. Those
bytes were never gone; they were present the whole time inside the surviving `reverse.patch`, in a
different encoding.

**Why they were recoverable.** `regenerate_patches.sh` emits the two halves from one per-file diff
with the two `--label` arguments exchanged (`:182–183`), so the halves are the same content under a
mechanical re-encoding: exchange the two header labels, exchange each hunk's two ranges, and — since
a unified diff prints a change region as every `-` line and then every `+` line — exchange the two
groups of each change region while flipping their signs. Every body byte of one half is a body byte
of the other; no line is invented and none is dropped. `recovery/mirror_patch.py` performs the
re-encoding, and it is proven rather than assumed: applied to the **current** pair, both of whose
halves exist on disk, it regenerates `forward.patch` from `reverse.patch` byte for byte — `cmp` clean
across the whole 804954-byte stream, 28 files, 59 hunks, `f6910d70…` on both sides. Only then was it
pointed at the fourth pair's surviving half.

**Verification of the recovered file.** `recovery/verify_recovery.py`, log in
`recovery/verify_recovery.log`:

| check | result |
|---|---|
| bytes / hunks / sha256 against the recorded identity | `829108` / `56` / `f5e09e0318f91a24af3904f9823acbacc1f6912167ce3bf8ddfbb5642fb660c7` — all three MATCH |
| every row re-derived from the real baselines with the real `diff` | **27 of 28** byte-identical |
| the one row that differs | `test/phase5_g005_consumer_boundary_driver.cpp`, whose live file was extended 509→616 after the fourth pair was cut; its recovered `+509` lines flip-match the surviving reverse's `-509` and the pre-fix log's `+509 -0` |
| the recovered file applied as a real patch to a staged pre-image tree | exit 0; 27/28 rows equal the live tree |
| the surviving `reverse.patch` then applied back | exit 0; **28/28** rows restored to their pre-image |

The hash is the load-bearing part. `f5e09e03…` was committed in three places before the loss — the
pre-fix regeneration log (`:36`), the directory README, and the reviewer's finding — so bytes that
meet it are the committed bytes, and a re-encoding that meets it is that file. The line numbers agree
as well, and independently of the transform: the README cites the guard's whole-file hunk at
`forward.patch:14809`, and the recovered file carries `@@ -0,0 +1,613 @@` on exactly that line — the
defect the fourth pair exists to document, once again readable in the first direction and not only
the second.

**That archive is whole again.** This round claims nothing more than that: the **fourth** pair is
preserved in both directions and its audit is complete. Its numbers, its guard defect, and its
supersession by the fifth pair stand as recorded elsewhere in this document and in
`execution_record.md`. The recovery tooling and its log are preserved beside the pair under
`superseded/20261009_pre_guard_preimage_fix/recovery/`, so the restoration can be re-run rather than
taken on trust. The fifth pair is dealt with separately in §10.3, and it is not whole.

### 10.3 The fifth pair — `reverse.patch` restored and hash-verified; its log an accepted single-file audit exception

`G005-AUDIT-HISTORY-STILL-MISSING` [major] held that the fifth pair's `reverse.patch` and its
regeneration log were both still missing, that the fourth-pair restoration and the current 28-file
round-trip do not satisfy the plan's requirement to preserve the superseded pairs and their audit, and
that the executor may not register the loss as a limitation and treat the task as done. The patch half
is now restored and verified against a *pre-loss* commitment; the log half went to the Bridge and has
been accepted there as a recorded single-file audit exception. Both outcomes are recorded here so
neither can be read as silent.

**The patch half: restored.** The earlier README argued the reverse had to stay unfiled because only
its byte count, hunk count and an 8-hex prefix survived. That was wrong — the full digest survives, in
a machine record rather than in a file. The prior agent session that drove the fifth regeneration
transcript `/home/raychill/.claude/projects/-home-raychill-FixedWing-Vision-Landing/abad3df1-7db8-4784-a488-4f947cc114e3.jsonl`
captured the fifth run's own `sha256sum` output at **line 13383, `ts=2026-10-09T19:35:55.738Z`**, and
again at **line 13472, `ts=2026-10-09T19:37:56.688Z`** — both before the truncating sixth run, whose
`start=2026-10-09T19:43:07Z` is read from the log now on disk — each carrying
`0e9736018bf18598eda142fcd8c6f03863bdab777e6aa124c617c46321e0d0f4` for `.../step12/reverse.patch`.
The bytes were re-derived from the surviving `forward.patch` by the same label-exchange law used for
the fourth pair, and `superseded/20261009_fifth_pair_partial/recovery/verify_recovery.sh` **reads that
commitment back** from the record rather than restating it, takes the transform through two positive
controls whose answers are independently known (`mirror(sixth reverse) == sixth forward`, `f6910d70…`;
`mirror(fourth reverse) == fourth forward`, `f5e09e03…`), and files the result only if the derived
digest equals the committed one and `mirror(mirror(f)) == f`. It does: `797285` B, `59` hunks, `28`
file headers, `0e973601…`. The pair is now preserved in both directions, as §1.5 and §9.3.1 describe
it.

Two limits on that claim, stated rather than left to be inferred. The fifth pair is a historical
artifact — the tree has moved on since, so a fresh 28-file round-trip of *this* pair cannot be re-run;
its round-trip (`rev_ok=28`, `fwd_ok=28`, `roundtrip_rc=0`) is the one captured pre-loss, and its
identity now rests on the digest. And the verification is only as durable as the transcript it reads:
if that record is pruned, the bytes remain correct but the check falls back to constants.

**The log half: not restorable, and accepted as a single-file audit exception.**
`superseded/20261009_fifth_pair_partial/logs/patch_regeneration.log` is gone and is not recoverable to
the standard the patch halves meet. A log is not a diff, so no mirroring law re-encodes it; and no
pre-loss digest of it is recorded in any evidence reachable from this machine — every 64-hex digest
recorded for the fifth pair belongs to a patch, which is precisely the difference from §10.2, where a
committed digest made the bytes provable rather than plausible. A search of this repository, of `/tmp`
and `/var/tmp`, and of the agent machine records turns up only three files of this kind: the sixth log
on disk, the fourth log (preserved), and a partial stdout capture of the fifth run. That search is
evidence, not proof of universal absence — a finite search cannot establish that no other copy exists —
and this section does not claim it does. The original is also run-ambiguous, since two fifth runs
printed the identical `797285` pair and differ only in their random `roundtrip_dir=` value.

Under this rework's rule that an executor may not waive the requirement itself, the unmet half went to
the Bridge rather than being registered as a limitation and closed. The operator decided it as
`accept-documented-loss` — Bridge operator content decision, request_id
`255fbbea-2582-4e85-8e4e-c5ce649430fc`, decision_digest
`9ce759bf063b28ddbac7fa0d8eb21ba6f57820313a455a45f7060c167db29419`, bound to plan
`plan-5ddd7441-99dc-4946-b2f4-f7a14e4ce1af-cec783a8` (approval_id
`151dd0e9-a6c7-4132-a539-b6214ec89f1e`, consumed `2026-10-10T04:38:18.314Z`). The exception is scoped
to that one path. It accepts a *recorded* single-file audit absence; it is **not** a technical
recovery, it does **not** close G005, and it does not relax the retention obligation on any other
historical patch or audit. Nor does it touch the separately-open items, which for explicitness —
an earlier revision of this paragraph pointed at "§10.2 and §10.3's close", where no such list exists,
and an independent audit of this record caught the dangling citation — are these eight:

* the binding test `phase5_navigator_landing_binding_test.py` still has no trustworthy real pre-change
  bytes;
* the migration / reverse-patch unrecoverable scope;
* F1's attribution status;
* control safety;
* the guard closure;
* the five pinned test boundaries;
* the original seven acceptance criteria;
* the exact G001 waiver fingerprint.

The same eight are enumerated in the fifth pair's own README, under "What the decision does and does
not mean", and in `execution_record.md` under the corresponding heading. The corresponding item in
`G005-AUDIT-HISTORY-STILL-MISSING` may be closed only after the independent implementation review
verifies this decision against the preserved evidence.

What the audit needs from that log is preserved as evidence, filed honestly labelled. The fifth run's
stdout survives at `superseded/20261009_fifth_pair_partial/recovery/surviving_captures/regen_console_stdout_fifth_run.txt`
(`261f48e6319a2a79b38cbf0a64cd3a58e3d2cfbe2bef638a2a1599874286ff78`, 2092 B), copied out of `/tmp`
before it is cleared, carrying the guard row verbatim (`pre_image_bytes=33294`, `pre_image_lines=597`,
`5e318e65…`, `reverse_restores_pre_image=yes`, both `*_block_equals_standalone_guard_patch=yes`, the
two `guard_admission/` digests, `final_rc=0`) and the `ROLLBACK LIMITATION` block. It is not renamed
`patch_regeneration.log`, because it is not that file.

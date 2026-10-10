# G005 plan revision (R1/R2) — construction execution record

Plan: `plan-5ddd7441-99dc-4946-b2f4-f7a14e4ce1af-34d29f9d`
Digest: `8c02c357dc1597a91913e40f7447226f22b9463d779d008e7250f10be5a72f01`
Prompt version: `prompt-5ddd7441-99dc-4946-b2f4-f7a14e4ce1af`
Approved artifact bundle SHA-256: `8bd3d049d242418f4da14d825d17cf004fd9182b4a7d2bbcd14fc0eb78369191`
Bridge material-confirmation receipt: `approval_id 822ccfe7-39fb-4faa-b90a-866bed6ce8ff`, action
`material-confirm-5ddd7441-…-34d29f9d-8c02c357…`, decision `approved`, consumed
`2026-10-09T17:41:53.575Z`, review event `1e428c3e-…`, signature
`7cfea2afa7d0720cd1971284e13b2444bf6bf99834f0ceee6ea2a04124f8e980`.

An earlier revision of this record carried `plan-…-c3bd4348` / digest `687a3d1f…` / receipt
`fc76e18c-…`. That was the previous revision of the same task's plan; the confirmation above is the
one that authorises this execution, and the entries below were produced under it.

Everything below was observed on this machine in this session. Timestamps are UTC.

## Step 4 — BUILD_TESTING-only functional target (done, verified)

`PX4-Autopilot/src/modules/fw_att_control/CMakeLists.txt` ends with
`px4_add_functional_gtest(SRC Phase5G005LifecycleTest.cpp LINKLIBS modules__fw_att_control modules__fw_mode_manager)`.
A normal firmware configuration is unchanged: the macro is a no-op outside `BUILD_TESTING`.

Build (real cwd/argv/exit, raw log `ninja_functional_lifecycle.log`):

    cwd=/home/raychill/FixedWing_Vision_Landing/PX4-Autopilot
    argv=[make, px4_sitl_test]                                   exit 0
    argv=[ninja, -C, build/px4_sitl_test, functional-Phase5G005Lifecycle]  exit 0

Configure used cmake 3.25.3 (`test/fuzztest/CMakeLists.txt` requires >= 3.19; `/usr/bin/cmake` is 3.16.3),
prepended to `PATH` for this command only. Binary: `build/px4_sitl_test/functional-Phase5G005Lifecycle`.

## Step 5 — six scenarios, one process each (done, verified)

Each scenario launched as `./build/px4_sitl_test/functional-Phase5G005Lifecycle
--gtest_filter=Phase5G005Lifecycle.<scenario>` from `PX4-Autopilot`, raw logs in `lifecycle_manual/`
and `lifecycle_wrapper/`.

| scenario | exit |
|---|---|
| `no_ownership_create_and_rebuild` | 0 |
| `held_ownership_then_exit_and_rebuild` | 0 |
| `differing_allocation_and_storage_residue` | 0 |
| `old_topic_read_before_new_instance_registration` | 0 |
| `init_failure_gets_no_grantable_registration` | 0 |
| `consumer_and_manager_rebuilt_in_either_order` | 0 |

Four defects in the file as first written were found by running it and fixed in the file, not worked
around:

1. `hrt_work_queue_init()` was called without including `<hrt_work.h>` (posix's own header; the
   platform-common `workqueue.h` carries only `work_queues_init()`). Compile error.
2. `differing_allocation_and_storage_residue` waited on `cleanupsCompleted()` for the *consumer's*
   clear. `Phase5WheelConsumerRegistry::completeCleanup` is a read — it builds a receipt and writes
   nothing — so that counter cannot see a consumer clear at all; it moves in `recordReceipt`, i.e. on
   the manager's next line. Replaced with an observation of the consumer's real output: the
   `landing_gear_wheel` report carrying `PURPOSE_PHASE5_CLEANUP` / `RESULT_COMPLETED` for the token,
   sampled in a tight loop because the next cycle overwrites it with `NOT_OWED`.
3. `consumer_and_manager_rebuilt_in_either_order` reserved a new owner while the previous round's
   obligation was still open, and got `REGISTRY_REFUSED_OBLIGATION_OPEN`. That is the designed
   behaviour — an open obligation refuses a new owner in *either* order — so the scenario now asserts
   the refusal and closes the obligation with the rebuild proof before reserving.
4. `init_failure_gets_no_grantable_registration` asserted a graceful `stop` of a module whose first
   cycle never ran. `should_exit()` is read in `Run()`, so the stop is necessarily forced, and the
   forced stop takes the process's controller work queue with it. The scenario is now ordered so the
   cases that need a working queue come first and the never-ran case is last, and it asserts the
   forced stop (`EXPECT_NE(stop_module(), PX4_OK)`) instead of tolerating it.

Step 5's "assert the dedicated complete clear is not invoked when there is no residue" is now carried
by `no_ownership_create_and_rebuild`: the granted cycle's own wheel report is `PURPOSE_LEGACY` /
`RESULT_NONE` with token 0 and instance 0, and `cleanupsCompleted() == 0` and `receiptsAccepted() == 0`.

The C++ file deliberately does **not** prepare controller state before the first cycle and does not
seed the three `WheelController` fields — per R1, the real first undefined read stays exposed here and
is not masked by the differential's preparation order. Checked mechanically rather than taken from the
file's own comment: over the whole 894 lines, `grep -nE "memset|= 0\.f|_last_output|_integrator|
_body_rate_setpoint|reset_integrator|prepare|seed"` returns **one** hit — the doc comment at `:62`
that explains the absence — and no statement in the file writes or zeroes any of the three fields.

## Step 6 (partial) — verifier-discoverable wrapper (done, verified)

`PX4-Autopilot/test/phase5_g005_production_test.py` is a plain `unittest` module. It holds the fixed
six-name list, cross-checks it against the binary's `--gtest_list_tests` in both directions, launches
each scenario in its own process with `--gtest_filter`, and records real cwd / argv / exit code / raw
stdout+stderr. It fails on a missing binary (quoting the build command), a missing or extra scenario, a
run that executed zero tests, a non-zero exit and a failure line, and it negative-controls the filter
with a name that matches nothing.

    cwd=/home/raychill/FixedWing_Vision_Landing/PX4-Autopilot
    argv=[python3, test/phase5_g005_production_test.py]    4 tests, OK

`scripts/verify_phase5.py` needs no change: `discover_phase5_tests()` now returns 20 modules, up from
19, and the new one is `PX4-Autopilot/test/phase5_g005_production_test.py`. Its path carries none of
`SITL_HAZARD_MARKERS`. This closes R2.

> **Superseded later in this same step-sequence — the final count is 21, not 20.** This paragraph was
> written at step 6, before step 8 added
> `ros_ws/src/phase5_landing_heading/tests/test_phase5_quality_edge_transport_matrix.py`, which the
> same four-root `*.py` walk also discovers. Left as written because it is the measurement that
> closed R2 at that point; re-measured on the finished candidate, `discover_phase5_tests()` returns
> **21** and the list contains both new modules. The 20-vs-21 pair is not a contradiction, it is two
> dates — but it reads as one on a cold read, so it is flagged here rather than left to be found.

**Now done: `phase5_g005_production_driver.cpp` and the `driver_source`/`codec` switches.** See
"Step 6 (completed)" below.

## Step 6 (completed) — the executed production differential

`PX4-Autopilot/test/phase5_g005_production_driver.cpp` (sha256 `36f21ba5…011d4`) includes the harness
TU with `main` renamed and then really calls `FixedWingModeManager::Run()`,
`FixedwingAttitudeControl::Run()` and `WheelController::control_attitude()` /
`control_bodyrate()`, counting entries and printing raw per-cycle values as bit patterns.
`PX4-Autopilot/test/phase5_navigator_landing_binding_test.py` (non-pinned, sha256 `22871dac…14f1d`)
gained optional `driver_source=None` / `codec=None` defaults; its shape pins were re-checked by
direct count and no invocation or literal was added. No production file was touched.

Entry counts, identical in both builds: manager 25 + 25, attitude 10 with 7 wheel-branch frames,
`control_attitude` 7, `control_bodyrate` 7.

**The comparison detected a real difference** — `production_driver_diff.txt`, 36 lines in two hunks,
both on the bound Phase 5 vision-frame cycles (wheel 8 and 9). On one cycle the current tree reports
`steering_wheel_yaw_setpoint 3f333332` where the pre-change tree reports `3e800000`: the live tree's
`_phase5_frame_refused` arm (`FixedwingAttitudeControl.cpp:708`) refuses a frame the ledger will not
attribute, where the pre-change tree has no consumer at all and steers the frame heading. Manager
batteries, event tapes and the plain wheel-controller battery are byte-identical.

**A correction I owe this record.** I first reported that the driver's three `std::memset(…, 0, …)`
calls masked the only `fw_wheel_controller.h` delta, and told the implementing agent the pre-change
tree gave those fields `{0.f}` initialisers. **That premise was wrong, and the agent was right to
push back.** The pre-change baseline declares them bare, exactly as the live tree does:

    74:	float _last_output;
    75:	float _integrator;
    76:	float _body_rate_setpoint;

(`outputs/phase5_g005_implementation/baseline/PX4-Autopilot/src/modules/fw_att_control/fw_wheel_controller.h:74-76`,
matching live `:108-110`). The `fw_wheel_controller.h` delta between the two trees is the added
`clear_phase5_owned_state()` method and its comments — not initialisers. There was no initialiser
delta for a memset to mask.

The change was still made and is still worth having: all three objects are now placed over
`kStoragePoison = 0x3f` (`g005Poison()`, `:132-136`), every run prints
`storage_poison=3f`, and `production_driver_zeroed_vs_poisoned.txt` shows the previously-masked
fields reading `3f3f3f3f` instead of `00000000` — so the poison is *executed*, not argued. My original
"identical stdout" observation came from an earlier revision of a file that was still being written
at the time; it is gone.

**Declared not covered**, per object, rather than reported as agreement
(`production_driver_coverage.txt`):
* `FixedWingModeManager::Run` — the fault edge
  `fixedwing_position_control_p5r_wheel_ownership_fault` (`FixedWingModeManager.cpp:3401`) fired in
  neither run, because the driver hands the ledger a neutral wheel report every cycle.
* `FixedwingAttitudeControl::Run` — the granted-ownership path. `_phase5_had_ownership` is never
  true, so `release_phase5_wheel()` returns at its guard, `completeCleanup()` is never asked for a
  receipt, and the frame's `wheel_consumer_*` fields stay 0. Reaching it needs a token the ledger
  actually reserved, which this driver does not mint.

Verified by me, not taken from the agent's report: all five pinned hashes still equal the plan's
values exactly; `python3 -m unittest phase5_navigator_landing_binding_test` → **Ran 55 tests, OK,
exit 0**; driver and binding-test sha256 match the values above.

## Step 10 — the F1–F6 and seven-criteria re-verification, and the document defects it found

Independent re-verification of F1–F6 and the seven acceptance criteria found seven places where the
*document* does not match the tree it ships beside. Six are stale citations or stale accounting; one
(§13's criterion-4 row) is wrong in a file that has never moved. All seven are findings against
`docs/phase5_g005_implementation_delivery.md`, not against the code, and they are recorded here
rather than silently corrected in the document — the document belongs to the review, not to me.

1. **§10.4 describes a tree state that R1 removed.** It states "The change adds `{0.f}` default
   member initialisers to `_last_output`, `_integrator` and `_body_rate_setpoint`", and concludes
   "the current tree cannot [steer on the previous instance's bytes]". The documented forward patch
   at §2.7 does show that edit (`-float _last_output;` → `+float _last_output{0.f};`), but the
   current tree does **not** carry it: baseline `:74-76` and live `:108-110` are both bare. R1
   restored the original Phase 3 declarations, which *closes* §10.4's concern — both trees now
   construct exactly as Phase 3 did — but §10.4 and §14.2 item 1 still present it as open. The
   document's own tests assert the bare declaration:
   `phase5_phase3_differential_test.py:931-954`
   (`test_the_three_state_declarations_are_byte_identical_to_the_pre_change_ones`, "each must carry
   no initialiser").
2. **§11's F4 row cites a check that does not exist.** It names
   `check("a_cleared_controller_behaves_as_one_that_never_ran", …)` at
   `phase5_reserved_vision_harness.cpp:1288`. That string occurs nowhere in the tree, and line 1288
   is a comment. The real check is
   `check("a_cleared_controller_behaves_as_one_that_was_cleared_before_anything", identical)` at
   `:1338`, and it compares a driven-then-cleared controller against one cleared before anything —
   not "one that never ran". The executed control exists; the cited name and line are both stale.
3. **F1 and F2 are executed only on the happy path.** F1's counterexample — a status whose timestamp
   differs from the `fixed_wing_runway_control` frame's — is not driven by any check; the refusal arm
   is asserted as source text (`phase5_reserved_vision_production_test.py:877-906`). F2's cited
   execution evidence is the arbiter's evidence lease in `phase5_neutral_reset_composition_test.py`,
   which never instantiates `FixedwingAttitudeControl`; F2's own evidence is the source-text test
   `test_the_lease_outlives_a_manager_that_stops_publishing`
   (`phase5_reserved_vision_production_test.py:908-953`). The fixes themselves are present and
   correct (`FixedwingAttitudeControl.cpp:372,378,405-406,424`; `:332,385`); what is weaker than the
   document implies is the *kind* of evidence.

4. **§11's line numbers for `FixedwingAttitudeControl.cpp` are uniformly 4 lines low, and the cause
   is benign — but it means the numbers must be re-derived before anyone follows them.** F1 cites
   `:368,374,420`; the code is at `:372,378,424`. F2 cites `:328,381`; the code is at `:332,385`.
   F4 cites `:123-139`; `beginConsumer` really is at `:123`, but `consumerInitialised` is at `:143`,
   outside the range. All four are exactly 4 lines low, so I looked for a single insertion rather
   than four mistakes, and found it: **`FixedwingAttitudeControl.cpp:131-135`** — the five-line
   comment paragraph *"The reason is the boundary and not the controller's contents…"*, which is R1's
   step-2 correction to exactly the `fw_wheel_controller.h` question this record discusses above.
   Confirming evidence, measured not assumed. Counting the shipped
   `outputs/phase5_g005_implementation/patches/forward.patch` hunk by hunk for that file gives
   **+323/−1**; the live file against its baseline copy gives **+327/−1**. The four-line delta is
   exactly the comment paragraph at `FixedwingAttitudeControl.cpp:131-135`, and it is present only in
   the live file. The same reconciliation settles the sibling file: the patch carries
   `fw_wheel_controller.h` at **+33/−3** and the live file is **+34/−0** — the three removed lines are
   precisely the `{0.f}` initialisers R1's step 2 restored, and the one added line is the comment it
   wrote. Both the patch pair and the document therefore predate R1, and the citations below the
   insertion moved together.
   F1's, F2's and F4's *claims* all resolve correctly once shifted by 4; what is wrong is only the
   numbers. F5's citations in the same file (`:46`) and in `FixedWingModeManager.cpp` (`:70`) are
   above the insertion and are exact.
5. **The named checks behind F1, F3 and F4 all exist; only the F4 name in the table is wrong.**
   Re-derived by grep, not by reading the table: `full_chain_wheel_caches_the_wire_heading`
   (`phase5_navigator_landing_binding_harness.cpp:5837`, asserted at
   `phase5_landing_full_chain_test.py:533`); `full_chain_the_exit_leaves_the_obligation_standing`
   (`…harness.cpp:6178`, asserted at `…full_chain_test.py:582,862`) with
   `test_the_carried_obligation_is_load_bearing` at `…full_chain_test.py:851`, which the table cites
   correctly; and `a_cleared_controller_behaves_as_one_that_was_cleared_before_anything`
   (`phase5_reserved_vision_harness.cpp:1338`). Only §11's F4 name resolves to nothing.
6. **§2's "forward patch, file by file" counts match neither the patch it ships beside nor the tree.**
   Counting the shipped `forward.patch` hunk by hunk and the live files against their baseline copies
   gives, for four spot-checked files: `msg/LandingGearWheel.msg` — §2.1 says **+29**, patch says
   **+35**, tree says **+35**; `FixedWingModeManager.cpp` — §2.5 says **+134**, patch says **+152**,
   tree says **+152**; `FixedwingAttitudeControl.cpp` — §2.6 says **+285/−1**, patch says
   **+323/−1**, tree says **+327/−1**; `fw_wheel_controller.h` — §2.7 says **+32/−3**, patch says
   **+33/−3**, tree says **+34/−0**. §2 is therefore an accounting from a revision *earlier than the
   patch pair in the same delivery*, and §2.6/§2.7 disagree with the patch on the very
   `fw_wheel_controller.h` question this record spends the most care on. Nothing here shows the code
   is wrong; it shows §2 cannot be used as the description of what the patch does, and a migrator who
   read §2.7 would expect `{0.f}` initialisers that the tree does not carry. Regenerating the patch
   pair from the tree (step 12) is what resolves it.
7. **§13's criterion-4 row points at criterion 6's code, and this one cannot be explained by
   staleness.** The row cites `phase5_rollout_snapshot_harness.cpp:1111,1208-1299` for
   `rollout_is_never_authoritative_before_landed`, `pre_landed_cycles_publish_no_wheel_content` and
   `rollout_is_inert_while_the_feature_is_off`. Those three `report()` calls are at `:289`, `:316`
   and `:318`. Lines `:1111` and `:1208-1299` hold criterion **6**'s material —
   `the_dwell_restarts_across_a_session_change` at `:1111`,
   `the_dwell_approves_only_after_continuously_valid_settled_speed` at `:1208`, and the airborne-dwell
   check at `:1297` — which the document also cites, correctly, under criterion 6. And the file is
   **byte-identical to its baseline copy**, so it has not moved: this is not a line number that drifted
   under a later edit, it was wrong when written. The criterion itself still holds — the three checks
   exist and the suite runs them — but the pointer a reviewer would follow does not lead to them.

**The F1–F6 re-verification, row by row.** What I re-derived myself this round, against the tree and
not against the document:

| # | fix present? | counterexample mechanism present? | my verdict |
|---|---|---|---|
| F1 | yes — `frame_bound = (runway_control.timestamp == status.timestamp)` at `FixedwingAttitudeControl.cpp:372`, required by the grant at `:378` and by the clear at `:424`, with the non-bound VISION frame taking the release at `:406` | yes, as executed code, and the named check exists | **closed**, but the *counterexample* is driven only on the happy path — the refusal arm is asserted as source text, so the executed coverage of the counterexample itself is thinner than §11 implies |
| F2 | yes — the lease test at `:332` precedes every return in the cycle (`:344`, `:357`, `:362`), and the deadline is set at `:385` from `kRunwayControlFreshnessUs` | yes, in the release path at `:335` | **closed**; the cited execution evidence in the table is the wrong lease (see defect 3) even though the mechanism is real |
| F3 | yes — `obligationIsOpen()` at `Phase5Rollout.cpp:100-104` covers `ACTIVE` and `OWED`; `consumeVision` refuses `OBLIGATION_OWED` via `REGISTRY_REFUSED_OBLIGATION_OPEN` at `:599`/`:608`; `reserveVision` refuses on the same predicate at `:205`/`:211` | yes — the mutant is a real behavioural negative control, not a compile error | **closed**; the `Phase5Rollout.cpp` citations in §11 are exact |
| F4 | yes — `beginConsumer` `:123` → residue check `:136` → `consumerInitialised` gate `:143`; the grant refusals at `Phase5Rollout.cpp:214` (`NO_CONSUMER`), `:217` (`CONSUMER_NOT_GRANTABLE`), `:295`/`:305`/`:379` (`STALE_INSTANCE`) | yes, and the cleared-vs-cleared-before-anything equality is executed | **closed** on the mechanism; the table's cited check name is wrong (defect 2) |
| F5 | yes — both objects are on `px4::wq_configurations::nav_and_controllers` (`FixedwingAttitudeControl.cpp:46`, `FixedWingModeManager.cpp:70`), plus the seqlock guard | n/a — this one is an argument, not a counterexample, and it is a sound one | **closed** |
| F6 | partially — `FixedWingModeManager.cpp` is genuinely executed across the change; `FixedwingAttitudeControl.cpp` is not executed by that differential | the step-6 driver above now executes the changed `FixedwingAttitudeControl.cpp` paths and *found* the difference | **open**, correctly declared open by §11 itself |

**The seven acceptance criteria, re-read.** I checked each of §13's evidence citations against the
tree rather than against the criterion's wording. Criteria 1, 5 and 6 rest on executed harnesses that
exist; criterion 2's geometry is executed and its no-competing-controller limb is a token ban over
source text, which §13 says; criterion 3's refusal logic is executed and its contact-vs-nominal and
SITL-containment limb is absent; criterion 4's ownership window is executed and its
readiness-before-handoff/handoff-latency limb is absent; criterion 7's telemetry half is executed and
its end-to-end SITL run is absent. **The three absent limbs are genuinely absent from the tree** — I
searched for any SITL artefact under `outputs/` and found none from a live run, and §13's statement
that `verify_phase5.py` structurally refuses any entrypoint carrying a SITL marker
(`scripts/verify_phase5.py:179-222`, called at `:1478-1480`) is accurate. So the criterion map is
neither overstated nor hiding a limb, and the "no criterion is SITL-accepted" sentence is correct.

Also confirmed by that pass, so not defects: §9.9's pinned-suite conflict is accurately described
(two exceptions at exactly +24/−0 and +14/−1; three byte-identical); F3's fix and its compile-and-run
mutant negative control are real; F4's fix and F5's serialization are present as described; and the
three acceptance-criteria limbs §13 declares absent are genuinely absent from the tree.

## Step 7 — Phase 3 per-cycle differential (done, verified)

`PX4-Autopilot/test/phase5_phase3_differential_test.py` (with `phase5_phase3_differential_harness.cpp`
and `phase5_phase3_wheel_differential_harness.cpp`): **35 tests, OK, exit 0**
(`differential_test_stdout.txt` / `differential_test_stderr.txt`). The wheel differential builds its
defined state in R1's order — `reset_integrator()`, a finite `control_attitude()`, then the first
`control_bodyrate()` at or below the integration gate — before any numeric comparison.

## Step 8 — the quality / edge-risk boundary matrix (now done, in ROS)

`PX4-Autopilot/test/phase5_reserved_vision_harness.cpp` +
`phase5_reserved_vision_production_test.py`: **24 tests, OK, exit 0** (`reserved_vision_stdout.txt` /
`reserved_vision_stderr.txt`). These cover the OWED/rebuild/clear families, not the quality or
edge-risk matrix.

Family (e) quality and family (g) edge risk have **no representation on the PX4 side of the Phase 5
landing-heading / rollout chain**. Evidence (independent search over `PX4-Autopilot/msg/`,
`src/modules/fw_mode_manager/`, `src/modules/mavlink/`, and the ROS packages):

* (e) quality is computed at `ros_ws/src/runway_state_estimator/scripts/runway_state.py:216` with
  reasons `quality_unavailable` / `quality_below_minimum` (`:227`, `:229`), consumed by
  `ros_ws/src/fixedwing_visual_guidance/scripts/takeoff_heading_guidance.py:249-250`, and **stops
  there**. `SemanticAdapter._validate_command` (`ros_ws/src/px4_interface/scripts/semantic_adapter.py:182-214`)
  reads `schema_version, available, availability_reason, correction_units,
  positive_correction_convention, target, freshness, stability, visual_correction_deg,
  lateral_edge_risk, edge_recovery_authorized` and **no `quality` key**. No `quality` field exists in
  `Phase5LandingEvidence.msg`, `Phase5Evidence::Inputs` (`Phase5Evidence.h:141`) or
  `Phase5Rollout::Inputs` (`Phase5Rollout.h:588-673`).
* (g) edge risk is computed at `runway_state.py:94-104` and authorised inward at
  `takeoff_heading_guidance.py:106-124`. It gates the Phase 5 send at **`semantic_adapter.py:202-214`
  only** -- an earlier revision of this record also cited `phase5_landing_heading_bridge.py:120-128`
  as a send gate, and that citation was **wrong**: those lines are `_numeric_param`, a ROS param
  coercion helper. The bridge's own gates are the status/eligibility/freshness returns in
  `consume_guidance` (`:157-174`) and the `request_tx_enabled` return (`:198-200`). Edge risk never
  crosses to PX4 anyway: `phase5_landing_heading_bridge.py:230-239` sends only `px4_boot_nonce,
  flight_session_id, sender_session_id, sequence, vehicle_heading_timestamp,
  target_ground_heading_rad_ned, relative_ttl_us, protocol_version`, matching
  `PHASE5_LANDING_EVIDENCE` (id 42002) in `development.xml:605-617`. `lateral_edge_risk` /
  `edge_recovery_authorized` exist on the PX4 side only as fields of `GroundAlignmentRequest.msg:11-12`,
  read by `GroundAlignment.cpp:98-105` — the **Phase 3 pre-takeoff** path, whose `acceptRequest` this
  plan forbids touching.

The repository already records the gap at `docs/phase5_g005_implementation_delivery.md:909-915` and
`:1150-1154` ("families (e) … and (g) … are entered by nothing").

**It is nevertheless executable, at the boundary the fields actually have.** Because both fields stop
at ROS, the honest observable is *whether a frame left and what it carried*. Step 8 is therefore
closed in ROS, per the operator's revision, by
`ros_ws/src/phase5_landing_heading/tests/test_phase5_quality_edge_transport_matrix.py`:
**21 tests, OK, exit 0**. Each case enters through the real chain
(`build_runway_state` → `build_guidance` → the imported `SemanticAdapter` → the real
`Phase5LandingHeadingBridge` → a recording transport that captures the eight wire fields), in both
pre-states (no old target / retainable old target).

Measured, not assumed — three outcomes are all results, and the matrix contains all three:

| case | pre-state | producer reason | adapter reason | outcome | frames |
|---|---|---|---|---|---|
| quality_missing | either | `quality_unavailable` | `guidance_unavailable` | no_frame | 0 |
| quality_below_minimum | either | `quality_below_minimum` | `guidance_unavailable` | no_frame | 0 |
| high_edge_risk_unauthorised | no old target | `ok` | `lateral_edge_risk_high_no_cached_advice` | no_frame | 0 |
| high_edge_risk_unauthorised | old target retained | `ok` | `lateral_edge_risk_high_retained_request` | **retained_old_target** | 1 |
| high_edge_risk_authorised | either | `ok` | `ok` | new_target | 1 |

The one row that sends on a retained target is labelled as such and is not counted as fresh visual
input: its target is asserted **equal to the primed frame's target and unequal to the target a new
request would carry** (the case's heading error has the opposite sign), while its `sequence` is
re-allocated (2) and its `vehicle_heading_timestamp` is the *current* status stamp, not the primed
one. Retention expiry is recorded from outside at the adapter's own `cached_advice_timeout_sec`: a
send at half the timeout, none past it.

Two configuration facts are recorded rather than assumed:
* `min_quality` defaults to `0.0` and the Phase 5 launch does not set it
  (`runway_state_estimation.py:73`, launch sets only `max_age_sec`), so **the below-minimum case is
  unreachable at the deployed default** — it is run at an explicitly recorded
  `min_quality = 0.5`, set through the existing config interface with no production change. The
  default's own behaviour is asserted separately: confidence 0.3 stays `ok`, and only a negative
  confidence reaches the branch.
* The wire frame's field set is asserted to be exactly the eight fields, so no quality or edge field
  is claimed to be on it.

`scripts/verify_phase5.py` needs **no change** for this: `discover_phase5_tests()` now returns **21**
modules, up from 20, and the new one is discovered by rule `phase5_named_test_module` under
`ros_ws/src/phase5_landing_heading/tests/`. The suite runs both with a real ROS on `PYTHONPATH` and
with no ROS at all (it stubs `rospy` only when genuinely absent, and removes the stubs afterwards).

The module was also put through the verifier's own embedded driver
(`PHASE5_DRIVER_SOURCE`, `verify_phase5.py:1160`), not just discovery, because `evaluate_entrypoint`
requires the driver's JSON to agree with the printed summary: result
`{"loaded": 21, "tests_run": 21, "failures": 0, "errors": 0, "skipped": 0, "success": true}` against a
printed `Ran 21 tests` / `OK`, exit 0. Loaded equals tests run, and there are no skips — which matters
here, because a skipped case would look like a pass while proving nothing.

Re-run by me, not inherited, after all edits to it were finished and before this record was written:
the suite above, at
`cwd=/home/raychill/FixedWing_Vision_Landing/ros_ws/src/phase5_landing_heading/tests`, argv
`[python3, -m, unittest, -v, test_phase5_quality_edge_transport_matrix]`, exit 0, raw log
`outputs/phase5_g005_construction/step8_matrix_rerun.log`, reproducing the eight rows byte for byte.

## Step 9 (first half) — downstream observation of the three transport classes

Step 8 produced three classes per case: **A** a new target is sent (1 frame), **B** the adapter's
retained old target is sent (1 frame), **C** nothing is sent (0 frames). This step observes what each
class does downstream — ownership, lease, freshness, expiry, OWED — using the existing production
driver, the Manager/consumer suites and the real `phase5_rollout_status` publish cycle. Evidence:
`step9_logs/consumer_boundary_run.log` (65 real `Run()` entries, 41109 B, stderr empty **as first
recorded**; re-run for the pairing experiment under the F1 heading below, where it is 67 entries and
44 873 B, with the first tape preserved byte-for-byte under `step9_logs/pre_pairing/`) and its
recorder `run_consumer_boundary.py`, which reuses the existing builder
`phase5_navigator_landing_binding_test.build_and_run_harness` with `driver_source=` and records every
subprocess's real cwd, argv and exit code.

**A and B are the same message downstream, and that is by construction.** `send_evidence` takes
exactly eight keyword fields — `px4_boot_nonce, flight_session_id, sender_session_id, sequence,
vehicle_heading_timestamp, target_ground_heading_rad_ned, relative_ttl_us, protocol_version` — and
its docstring says the positional mapping is explicit "so it can be audited against
`development.xml` field by field, and so that a future field inserted into the message cannot be
silently defaulted into a live send". There is no provenance field at any layer, and the plan forbids
adding one. So the honest statement is: **a retained old target cannot be distinguished from a newly
computed one at the PX4 boundary, and the distinction exists only in the producer/adapter.** What
makes class B safe is therefore not a label but two mechanism facts, both readable in
`phase5_landing_heading_bridge.py`:

* `_withhold()` is what runs across a window boundary, so retention cannot cross one — it is the
  adapter's retention rule that is kept, and only how the retained target is *labelled* changes.
* the frame is re-labelled **per send**: `wire_sequence = self._sequence + 1` (`:229`) is allocated
  here and "never a number the adapter happened to store", because PX4 refuses a repeated sequence by
  design and re-sending the stored one would make an otherwise-authorised retained target be
  discarded as a replay; and `vehicle_heading_timestamp=status.vehicle_heading_timestamp` (`:235`) is
  the PX4 heading sample the decision rests on *now*, not the one that built the retained request —
  "what must not be carried forward is a claim about which heading sample authorized it. PX4 ages
  exactly that claim."

That is the opposite of disguising a retained target as fresh visual input: the retained object is an
absolute ground heading, which is legitimate to carry inside the window, while the *authorisation
claim* is deliberately not carried and is re-stated against the current sample so that PX4's own
freshness bound is what ages it.

**Per class, observed.** Class A and B, on a bound fresh VISION frame: `consumeVision` returns
`REGISTRY_OK`, the consumer takes ownership and the lease, and the ledger moves
`possibly_owned → active`. Measured, verbatim: `CONSUMER claim_two had_ownership=1 owned_token=2
lease_deadline_us=92280000` at `now_us=91280000` — a lease of exactly
`kRunwayControlFreshnessUs` = 1 000 000 µs — with `FRAME … purpose=1 result=0 token=2 … owner=1` and
`LEDGER after_claim_two … obligation=active`. Class C sends nothing, and the two frame-dependent
guards (missing status `:341`, LEGACY/zero-token `:345`) return.

**But a frame-less cycle still expires the lease — measured, not inferred.** The lease check at
`:332-337` sits *upstream* of both of those guards, and the source says why: the no-status, too-old
and no-Phase-5-purpose cycles "are exactly the cycles on which the arbitration has stopped covering
this wheel". The driver drives 60 consecutive frame-less cycles across the deadline:
`FRAMELESS_BEGIN deadline_us=91060000 now_us=90060000 cycles_to_deadline=50`, and the result is
**exactly one** `fired=1`, at cycle 49 where `under_deadline_us=0` — the release fires at
`now >= deadline`, inclusive — after which `was_deadline` reads `0` for all 10 remaining cycles, so
the release zeroes the deadline and cannot fire twice. That expiry is observable downstream: the
release writes the consumer report `purpose=2 result=2` (CLEANUP / COMPLETED) on the frame this very
cycle publishes, which is the single `purpose=2 result=2` line in the run, and the ledger reaches
`obligation=closed_ack` with `cleanups=1 receipts=1/1 residue=0`. The wheel is cleared on the
object's own initiative; the *announcement* is the facility's to build and is empty when the receipt
does not name this instance's token (`FixedwingAttitudeControl.cpp:195-197`), so an obligation
nothing here can close is left to the route that can close it.

**OWED is not reached by this driver, and I am recording that as a gap rather than papering over it.**
`consumer_boundary_run.log` contains no `owed` token and all 25 `LEDGER` lines read
`last_refusal=ok`; the run exercises registration → reserve → stale/fresh frames → consumption →
lease expiry → closure by receipt → a second reservation under token 2 (and, since the pairing
experiment below, a third — still with no `owed`). OWED *is* exercised
elsewhere, by execution: `Phase5G005LifecycleTest.cpp:467, :474, :799, :808, :871, :877` assert
`OBLIGATION_OWED` in the real module lifecycle, including that an OWED obligation with no consumer
refuses a new reservation and that the rebuild proof is the manager's to read;
`phase5_consumer_rebuild_proof_test.py` covers the rebuild route. The OWED-versus-VISION refusal is
additionally pinned in `phase5_reserved_vision_production_test.py:1071-1096` — but by **source-text
assertions** (`assertIn` over the `Phase5Rollout.cpp` text), which is the same evidence class I
flagged as defect 3 in Step 10. So: real coverage, and one limb of it is text rather than execution.

**OWED closure routes, read from the ledger rather than asserted.** Entry: `markOwed()` only from
`POSSIBLY_OWNED` or `ACTIVE`, and a second call is deliberately not a restamp. Closure: only (i) a
receipt whose result is `CLEANUP_COMPLETED` or `CLEANUP_NOT_OWED` (`:307`, `:646`) — the route
`release_phase5_wheel()` takes at `:193` — or (ii) the verified rebuild proof. Refusal: `reserveVision`
on any open obligation returns `REGISTRY_REFUSED_OBLIGATION_OPEN` (`:211`), and `consumeVision` on an
OWED token returns the same refusal (`:608`) on the arm that exists precisely because "the checks that
would otherwise pass are exactly the ones an owed token passes". So visual evidence can neither
re-affirm nor resume an OWED token: the plan's "visual evidence must not close OWED" holds as an
enforced refusal in the ledger, not as a convention.

### Step 9 (first half), appended — the independent downstream pass, and what it corrected

A second, independent pass over the same question produced
`step9_downstream_observation.md` (40 724 B), with its own runner and a new test-only tape driver.
I re-derived its load-bearing numbers from the raw logs rather than accepting its summary. **Verified
exact:** the `:332` crossing tape (`FRAMELESS_LINE cycle=48 … under_deadline_us=-20000 … fired=0`;
`cycle=49 … under_deadline_us=0 was_deadline=91060000 fired=1`; `cycle=50 … was_deadline=0 fired=0`);
`CONSUMER nolink … report=2/2/1`; `LEDGER at_crossing … obligation=active … receipts=0/0 residue=1`;
exactly one `FRAME nolink published=1 purpose=2` in the whole run; the reserve/fresh/closure ledger
lines (`possibly_owned` → `active` → `closed_ack` with `cleanups=1 receipts=1/1 residue=0`); the
`:357` attribution pair (same token, same session, `bound=1` on both, 2 000 000 µs vs 0 µs of age →
`possibly_owned` vs `active`); the rollout line numbers (`markOwed` `:248`; the five production
callers `:1141/:1239/:1335/:1424/:1474`; `recordReceipt` `:265`, `offerRebuildProof` `:360`,
`consumeVision` `:571`, `reserveVision` `:164`); the evidence message's field list, which carries no
provenance for the target; and the reserved-vision harness `CHECK` lines it quotes.

**One error in it, corrected here.** It states the driver is "15 845 bytes". It was **24 343 bytes**
when that pass measured it. The sha256 it gives (`790c77c1…`) was correct for that file, and the
run-time `driver_sha256` recorded in `consumer_boundary_commands.json` equalled the on-disk hash, so
the tape *was* bound to that exact file — the byte count was a transcription slip in prose, not a
mismatch in evidence.

**Re-measured after the pairing experiment (see the F1 heading), by byte and by hash rather than
carried forward.** The driver is now **31 905 bytes / 616 lines / sha256 `3c5219ec…`**, and the
recorded `driver_sha256` in `consumer_boundary_commands.json` equals that on-disk hash with
`exit_code: 0` — so the regenerated tape is bound to the file that produced it, exactly as before.
The pre-experiment file keeps its `790c77c1…` identity in the preserved tape's own record under
`step9_logs/pre_pairing/`.

**Two boundary claims it makes that sharpen, rather than duplicate, the text above.** Both already
appear above as covered; the difference is *how* they were covered before.

* The consumer lease expiry at `:332` and the freshness refusal at `:357` were, before this step,
  **source text only**. The check written for `:332`
  (`phase5_reserved_vision_production_test.py:931`) is literally
  `lease = run.index("if (_phase5_had_ownership && _phase5_lease_deadline_us != 0 && hrt_absolute_time() >= _phase5_lease_deadline_us) {")`
  followed by `assertLess(...)` on the extracted function body — an ordering assertion on a string. It
  executes nothing. The reason no existing facility could execute it is structural and now measured:
  the only facility that runs the real module against the real clock finishes in **68 ms** (`[ OK ]
  Phase5G005Lifecycle.held_ownership_then_exit_and_rebuild (68 ms)`, `wall_seconds=0.07`) against a 1 s
  lease — 14× out of reach; and the only facility with a simulated clock never advances it past
  `kFullChainTtlUs + 50'000` = 250 ms (`kFullChainTtlUs = 200'000`, `kFullChainCycleUs = 20'000`),
  publishing a covering status every cycle. So the step-9 tape driver is what makes these two
  boundaries *executed* rather than *asserted*, and that is the honest headline of that report.
  The pre-existing probe reaches the shape but cannot attribute it. **The reason first written here
  was wrong** and is corrected below on the independent verification's measurements (Step 12, "The
  reconciliation item"): `probeCycle` back-dates **only** the status (`phase5_g005_phase3_legacy_status_probe.cpp:177`,
  `s.timestamp = runway.timestamp - status_age_us`), while the runway stamp is at `g_now` — not both
  together. It is a suggestive control, not an attribution, and the ground is named below.

* **When the ledger actually closes.** My text above says the run reaches `obligation=closed_ack`
  after the lease release. That is true of the run but not of the *release*: on the crossing cycle the
  ledger is deliberately unmoved — `LEDGER at_crossing … obligation=active … receipts=0/0 residue=1` —
  and `closed_ack` arrives only at `LEDGER after_closure_one` (`:462`), after the manager's
  `RECEIPT one` / `RECORD one` (`:460-461`). The release is the consumer's act and its own receipt;
  closing the obligation is the manager's act. Recording the sharper form because the looser one could
  be read as the consumer closing its own ledger entry, which is exactly the coupling the design
  forbids.

* **A caveat on the OWED coverage claimed above.** The `Phase5G005LifecycleTest.cpp` assertions I cited
  for OWED are real execution, but at least one of them reaches `OWED` through a **direct**
  `ledger().markOwed(...)` call (`held_ownership_then_exit_and_rebuild`), not through the production
  call site. The production route *is* executed — through `Phase5Rollout::evaluate`'s release path
  with `Inputs::phase5_registry` attached, in
  `reserved_vision_harness_build/manager_delay_and_dropped_cleanup_frames.log` (`unread_frames_leave_the_obligation_owed
  PASS expected=owed actual=owed`) — but the two should not be conflated, and my earlier sentence did
  not separate them. It does now.

**What this does to Step 10's defect 3 — half closed, and only half.** Defect 3 was that F1 and F2 are
executed only on the happy path: F1's counterexample (a status stamp differing from the
`fixed_wing_runway_control` stamp) and F2's lease were both asserted as **source text**. Splitting it
by which half the execution actually reaches:

* **F2 — closed.** The lease at `:332` is now driven to expiry by execution, with the release firing
  exactly on the deadline and the route pinned by `status=0` on that cycle. The source-text check is
  no longer the only evidence for it.
* **F1 — still open.** The counterexample needs `frame_bound` false *with a status present*. Checking
  rather than assuming: the probe **does** drive that shape — `step9_probe_current.log`, `CYCLE p5ctl
  9/10 … status=1 bound=0 published=1` — so the pairing-mismatch path is reached in execution. But
  those two cycles are the back-dated ones, and the step-9 tape driver never drives `bound=0` with a
  status present at all (`grep 'bound=0' … | grep -v 'status=0'` over `consumer_boundary_run.log`
  returns nothing). So F1's counterexample is *reached* but not *uniquely attributed*, which is exactly
  the distinction defect 3 was about. It stays open, and it stays on the list for review rather than
  being quietly re-labelled as covered.

  *Superseded by execution, later in this record:* the "F1 — the paired frame-pairing experiment"
  heading below builds the missing pair in `phase5_g005_consumer_boundary_driver.cpp` and drives
  `bound=0` with `status=1` on a cycle the ledger accepts, so the attribution this bullet says the
  tape cannot make is made there. The bullet is left as written because it is what the state was
  before that experiment ran.

  **Why it is not attributed, corrected.** As first written this paragraph blamed freshness ("the
  freshness staleness is live on the same cycle"). The tape says otherwise, and the reconciliation
  below reads it off the values rather than the cycle flags: on `p5ctl 9` the `setpoint` is
  `3f800000` = **1.0** = the vehicle's yaw while the frame heading is `3e800000` = **0.25**, so the
  frame-refused arm was taken — and a stale status cannot produce that, because it returns the frame
  heading (`p5ctl 10`, `status_age_us = 1'500'000`, is the cycle that does: `setpoint = 3e800000`).
  The 1 s lease is not expiring on `p5ctl 9` (`status_age_us = 1'000`, set at
  `phase5_g005_phase3_legacy_status_probe.cpp:294`). What actually blocks the attribution is that the
  arm does not require `frame_bound` to be false at all: `p5ctl 8` carries `status=1 bound=1` and takes
  the same arm (`setpoint 3f666666` = 0.9 = its yaw, with the frame heading still 0.25), so the
  observable is produced by the ledger's refusal of that cycle's frame on its own. Seeing the arm taken
  on a `bound=0` cycle therefore isolates nothing — a ledger refusal is sufficient, and the tape cannot
  separate "one cause" from "two". The verdict — F1 open — is unchanged; only the reason for it was.

## Step 9 (second half) — does the Phase 5 differential alter a Phase 3 execution path?

**Verdict: DOES NOT ALTER Phase 3.** Report: `step9_phase3_noninterference.md`. The claim rests on a
source-level impossibility plus two independent executions, and I re-derived every load-bearing
number below from the raw logs and the live source rather than accepting the summary.

**The gate is `:345`, and it is a structural one.** The flag has exactly two writes and one read:
`hpp:179` (default member initialiser), `FixedwingAttitudeControl.cpp:319` (unconditional clear, the
first executable statement of `run_phase5_wheel_consumer()`), and `:405` (set). Between `:319` and
`:405` sit, in order, the registry guard `:321-323`, the **lease check `:332-337`**, the status copy
`:341-343`, and the **purpose/token guard `:345-351`**, which returns for
`frame_purpose == FRAME_PURPOSE_LEGACY` **or** `ownership_token == 0`. So `:405` is unreachable
without a non-LEGACY purpose *and* a non-zero token; then `:374` narrows it further to
`FRAME_PURPOSE_PHASE5_VISION`, `:357` requires the status to be younger than 1 s, and `:405` is
reached only when `frame_bound && consumeVision(...) == REGISTRY_OK` does *not* hold. I read all of
these on the live tree; the chain as stated is exact.

**The producer cannot generate such a status in a Phase 3 session.** The purpose and token are
written only inside `if (ledger_attached)` where
`ledger_attached = _param_p5r_en.get() != 0` (`FixedWingModeManager.cpp:3644-3651`), and
`PARAM_DEFINE_INT32(P5R_EN, 0)` (`fw_mode_manager_params.c:963`) is the default. I grepped
independently: `P5R_EN` appears **only** under `src/modules/fw_mode_manager/` — nothing in `ROMFS/`
(no airframe sets it), nothing in `ros_ws/`, nothing in `scripts/`. With `P5R_EN = 0` every status
the manager publishes is LEGACY/token-0 by value-initialisation (`:3575`), the guard at `:345`
returns, and the arm cannot be taken. This is not a measurement that could have come out otherwise.

**And the read is same-invocation.** `run_phase5_wheel_consumer()` has one call site, `:671`, inside
`Run()`; the read is `:708` in the same `:477` block with no `return` between them. The value read is
always the value the same invocation wrote at `:319`/`:405` — there is no cross-cycle carry, and the
flag is a non-static member, so a rebuilt instance starts `false` and is cleared again before any
read.

**Execution evidence, and why the obvious artifact was not enough.** The production driver's re-run
reproduced the step-6 artifacts **byte for byte**: `production_driver_diff.txt` and
`step9_logs/step9_prod_diff.txt` share sha256 `33178048a3bc970db0015ec5c084f0dccedfe61ed4c2fb86ca4626b126df359d`,
and both log pairs hash equal (`ae0e4ea214feaa151ad008701c4305bd5b2781a695e47a5bb7832214660d33fe` current,
`c140aff763ba7335ee383615604a1da7868175969c606f0bb4b4cae911894adb` pre-change) — the driver is
deterministic run to run, which is what makes a two-tree comparison meaningful. The `mgr_p5r_off`
battery is 226 tagged lines, byte-identical, sha
`23510011c2e2f917c3c70288407ba4782ccdfeac906497d0dcf2320b8e1bbdc3` in both trees, and of the wheel
trace only `VALUE wheel 8` and `VALUE wheel 9` differ (the two VISION-bound cycles).

**But wheels 0–7 are not the Phase 3 shape.** They *withdraw* `phase5_rollout_status` (driver
`:382-389` publishes only when a status is passed, else `sim_withdraw`), so they return at the
*missing-status* guard `:341`, never reaching the purpose guard `:345` that is the actual Phase 3
gate. A real Phase 3 session has a **fresh LEGACY/token-0 status present on every cycle**, because
the manager publishes one (`FixedWingModeManager.cpp:3666`) with the purpose and token left at zero.
Nothing in the tree drove that cycle, so a probe was written:
`PX4-Autopilot/test/phase5_g005_phase3_legacy_status_probe.cpp`
(sha256 `b67b63e2fc11de8ec1fbe9ba3df03be1df96316a1c26077b7cea44defb785239`). It includes the
navigator-landing-binding harness translation unit with its `main` renamed, drives the real
`Run()` on both trees, and — deliberately — never names `_phase5_frame_refused`, because that member
does not exist in the pre-change header. It makes the arm observable through its only externally
visible effect: the arm is the one route by which the cached heading becomes the *vehicle's* yaw
while a finite `wheel_steering_heading_rad` is handed over, so every cycle is driven at a yaw
different from the frame heading and all three columns are printed in hex bit patterns. I read the
probe source and confirmed all of that, including that nothing references it from `src/`, `ros_ws/`
or any `CMakeLists.txt`.

**Probe result, re-derived by me from the two raw logs.** `step9_probe_diff.txt` is a single hunk,
`@@ -66,89 +66,89 @@`, over 134 lines; line 1 is the `PROBE` header and lines 2–65 are the whole `p3`
section — 8 cycles × 8 lines. I compared all 64 `p3` lines across the trees myself: **all 64
identical**, including `last_output`, `integrator`, `body_rate_setpoint` and the published
`normalized_wheel_setpoint`, and both binaries report `ENTRY … Run calls=19`. On every discriminating
`p3` cycle the setpoint is the frame heading (`3e800000`) and never the vehicle yaw printed beside
it (`3e4ccccd`, `3e99999a`, `3ecccccd`, …).

**The comparison is a measurement and not a no-op build**, because the same binaries' controls do
fire: `p5ctl 8` (bound, ledger-refused VISION) reads setpoint `3f666666` = its yaw, `p5ctl 9`
(unbound VISION) reads `3f800000` = its yaw, and both differ between the trees while the pre-change
tree reads the frame heading `3e800000`. The `stale` section does the same across a cycle boundary:
arm-taken at 11, 14, 17; the immediate LEGACY/token-0 and no-status followers read `3e800000`, so the
flag does not survive the cycle.

**Two honest qualifications I am adding to the agent's table, not inheriting it.** (1) Two of the
eight `p3` cycles are non-discriminating: cycle 0 is the neutral/reset cycle and cycle 3 hands over a
non-finite frame heading, so in both the setpoint is decided by the chain's other arms and the
"is the setpoint the yaw?" test cannot decide anything. The conclusion does not rest on those two —
it rests on (a) byte-identity of all 64 lines including controller state and (b) the source
impossibility at `:345` — but a reader should not read eight independent confirmations where there
are six. (2) Where the `p5ctl`/`stale` sections differ beyond the setpoint column (cycles 10, 12, 13,
15, 16, 18), the cause is accrued `WheelController` state from the arm-taken cycles in the same run,
not the arm: those cycles' *setpoints* are identical across the trees. This is the same carry-over
visible in the driver differential. It does not touch Phase 3, because a Phase 3 session has no
arm-taken cycle to carry from — which is exactly what the `p3` section's byte-identity shows, that
section being upstream of every arm-taken cycle.

**The boundary, stated rather than implied.** The arm is not dead code. It fires on any cycle whose
status names `FRAME_PURPOSE_PHASE5_VISION` with a non-zero token, younger than 1 s, that the ledger
refuses or that is not bound to this cycle's frame — all of which requires `P5R_EN = 1` first. The
one adjacent configuration where that could matter is a VISION status left on the topic by a
previous consumer instance (nothing withdraws the topic when a consumer retires — the state probed
by `Phase5G005LifecycleTest.cpp:601`) being read within the 1 s freshness bound after the vehicle
switches to a Phase 3 alignment in the same process. Even then `release_phase5_wheel()` returns
immediately without ownership (`:175-177`), so the worst case is one cycle of holding the current
yaw. A Phase 3 session with `P5R_EN = 0` cannot produce it.

**Resource and scope compliance, verified.** The runner spawned 36 subprocesses
(`step9_commands.json`, 312776 B), every one `exit_code == 0`, total wall 116.4 s. `argv[0]`
basenames are `python3` (24), `gcc` (4), `g++` (4) and the harness binary (4); **zero** of them is
`gzserver`, `gzclient`, the PX4 binary, `sim_vehicle.py` or any MAVLink session. The records whose
*arguments* mention `mavlink` — **16** by a case-insensitive match, 8 of them by a case-sensitive one,
recounted during the independent verification because an earlier draft of this sentence said "12",
which is neither — break down as 8 `px_generate_uorb_topic_files.py` lines carrying `MavlinkLog.msg`
or `MavlinkTunnel.msg`, 4 naming `src/modules/mavlink/` as an include or source path, and 4 `g++`
lines naming systemlib's `mavlink_log.cpp`; no bucket is a session. I checked them individually after
a loose first regex flagged them, because
"evidence of a live session" and "a compile flag naming the mavlink directory" are very different
findings and only the second is true. Nothing under `PX4-Autopilot/src/` or `ros_ws/` was edited.
One test-only file was added; nothing references it.

**A correction to this record's own prompt.** The step-9 instruction named
`phase5_phase3_wheel_differential_test.py`. That file does not exist — the wheel differential is
`phase5_phase3_wheel_differential_harness.cpp`, driven by `phase5_phase3_differential_test.py`; I
confirmed both. It carries no `phase5_rollout_status` at all (zero matches), so it could never have
settled the question the probe settles, which is the agent's point and not an evasion.

## The plan's prohibitions, checked against the tree rather than asserted

Three of the plan's "must not" clauses are checkable mechanically, so they were, this round, on this
tree:

* **No new Phase 5 production field for quality, lateral edge risk or edge-recovery authorisation.**
  `grep -iE "quality|lateral_edge_risk|edge_recovery"` returns **zero** matches across
  `msg/Phase5*.msg`, `msg/LandingGearWheel.msg` and each of the four `struct Inputs`
  (`Phase5LandingFault.h:122`, `Phase5LandingPlan.h:180`, `Phase5Rollout.h:588`,
  `Phase5Evidence.h:141`). The two raw fields therefore stop at the ROS boundary, which is what the
  step-8 matrix's first test asserts from the other side.
* **`GroundAlignment::acceptRequest()` is neither called nor modified.** It is defined at
  `GroundAlignment.cpp:89` and its only call site in the whole tree is `GroundAlignment.cpp:242`, the
  state machine calling itself; `FixedWingModeManager.cpp:41` mentions it in a comment explaining that
  the Phase 5 gate is deliberately *not* a reuse of it. `git status --porcelain` over
  `src/modules/fw_mode_manager/runway_takeoff/` and `src/modules/ground_alignment/` reports no
  modification to either `GroundAlignment.h` or `GroundAlignment.cpp`.
* **No Phase 3 algorithm, mapping, validity rule, wheel controller, launch parameter or one-way
  handoff was edited.** Two independent checks, both run by me:
  `test_phase5_phase3_isolation.Phase3SourcesAreFrozenTest` — `cwd=ros_ws/src/phase5_landing_heading/tests`,
  argv `[python3, -m, unittest, -v, test_phase5_phase3_isolation.Phase3SourcesAreFrozenTest]`,
  **Ran 2 tests, OK, exit 0** — confirms the four reused Phase 3 sources
  (`px4_interface/scripts/semantic_adapter.py`, `ground_alignment_bridge.py`,
  `ground_alignment_mavlink.py`, `runway_vision/scripts/runway_vision_node.py`) still hash to the
  values frozen in `FROZEN_PHASE3_SHA256`; and the frozen SDF triad's hash is re-checked in step 12.
  Note what this does and does not say: several of those Phase 3 files carry uncommitted edits from
  *earlier* phases, so the freeze is against the revision Phase 5 was verified against, not against
  the Phase 4 commit — the claim it supports is "Phase 5 did not move them", which is the claim the
  plan makes.

## Step 11 — the pin lock, re-read from the tree

Re-derived by `sha256sum` this round, not copied from the earlier table:

| file | sha256 | vs baseline | equals the plan's value? |
|---|---|---|---|
| `phase5_navigator_landing_binding_harness.cpp` | `8ffab62b4387f81bdb730738bed0b63bc5918c87650f7691cad5f1156ae84791` | +24/−0 | yes — exception 1 |
| `phase5_landing_full_chain_test.py` | `6ac0f092c6653529496a32ba8d85662c2516c4be01d0f9b4ea3397e2ac069e88` | +14/−1 | yes — exception 2 |
| `phase5_evidence_validity_state_test.py` | `862c9193dc01eb8515f608d06956ce0e6b7b301f9ddea7ca4182e4645734c37a` | — | yes — unchanged |
| `phase5_neutral_reset_composition_test.py` | `7f39128dc81e6cf98b620315a7b9d73adf94c4bfe8807684a7db71e2a1d4825e` | +0/−0 | yes — unchanged |
| `phase5_rollout_snapshot_test.py` | `1baf5fa2fcd04d6a48b26e55118edd61bd3226d503c1b45d9c085bddccdf7ed8` | +0/−0 | yes — unchanged |

The two permitted differences are exactly +24/−0 and +14/−1, measured with `diff` against the
baseline copies, and the other three are byte-identical to their baselines. The files this round
added or changed outside the pinned five, for the same record:
`test/phase5_navigator_landing_binding_test.py` `22871daca71a3df54a7b41d57bfef28a4ab2bc2221a586e42127646b96d14f1d`
(not one of the five), `test/phase5_g005_production_driver.cpp`
`36f21ba5477d5e2881c33b55f6c82c76742125b44b266bb89d8ff977da4011d4`,
`src/modules/fw_att_control/Phase5G005LifecycleTest.cpp`
`ad43d61c4c2bcd3f440ef9510aca8a9cbfd881db9366927e6ea6a50e93143088`.

Three more hashes the review will want to pin, since none of them is in the five and all three are
load-bearing for the evidence above: the R2 wrapper
`PX4-Autopilot/test/phase5_g005_production_test.py`
`4edcb3de215604365dd0c027127bae8071bfce8bbf585552d90c8ad4b3362930`; the driver runner
`outputs/phase5_g005_construction/run_production_driver.py`
`891a79242278384e824fa9e5a21a1c17f32bf9f134df0fa2d9e7ea9a0b2bf54c`; the acceptance gate
`scripts/verify_phase5.py`
`c3b3597942463dd7e7cceb8bc16d1182c4bde272ef8eb2356330107cab4e82d1`.
The gate's discovery behaviour was checked against this tree (`discover_phase5_tests()` → 21 modules,
listed in step 8), not against the gate's own claims.

**Re-measured on the finished candidate, because a lock taken mid-edit is not a lock.** The five pins
above were recomputed after every writer stopped, by `step12/run_verification.sh`'s first command
(`step12/logs/pins.log`, real cwd/argv/exit). All five match the lock **byte-for-byte** — including
the two permitted exceptions at exactly `+24/−0` and `+14/−1` — so nothing added after step 11
drifted a pinned file. That mattered here rather than being a formality: two files *were* added to
the candidate after the lock was taken (the step-9 tape driver and the step-5 gate to the patch
pair), and the check is what shows neither of them is one of the five.

**Re-measured a third time, after this round's edit.** Under plan `b2cc5ef3` the candidate gained one
more change — the guard admission — and a pinned file *could* have been disturbed if the edit had
touched anything outside the guard's allowlist. It did not: all five hashes were recomputed once more
after the edit stopped and are again byte-identical to the lock above (`8ffab62b…`, `6ac0f092…`,
`862c9193…`, `7f39128d…`, `1baf5fa2…`). The guard is **not** one of the five, which is exactly why
this check is worth repeating rather than assuming.

## Step 12 — the patch pair (28 files, sixth regeneration) and the command set (run; the blocker it found has since been repaired under plan `b2cc5ef3`)

**The pair is regenerated and it round-trips.** `outputs/phase5_g005_construction/step12/forward.patch`
and `reverse.patch`, produced by `regenerate_patches.sh` from the tree, over the pre-G005 snapshot at
`outputs/phase5_g005_implementation/baseline/`:

| | bytes | hunks | sha256 |
|---|---|---|---|
| `forward.patch` | 804954 | 59 | `f6910d70b6f9208c5a0fe4ddc03bed71112adc1160e9af7378db2c6ad24f09af` |
| `reverse.patch` | 804954 | 59 | `ef284ce41b8d83c1be6b7f7223d6bc85b8d4a7e9096aaccf1e3dfe664e485301` |

These are the **sixth** pair of this step. The first (`387633` B, 45 hunks, `b8aae782…` /
`b1e84fa4…`) was sound as far as it went but covered 17 files; re-deriving the set, as described
below, added two. The second (`426153` B, 47 hunks, `1a48f299…` / `1ebf08f2…`) covered 19 — and was
still short by eight, which the command set's own first run exposed: it executes three Phase 5 suites
the pair did not carry. The third (`794000` B, 55 hunks, `93291497…` / `fb6caeef…`) covered 27, and
was one short of the set this round actually contains: it omitted
`test/phase5_session_record_snapshot_test.py`, the source-closure guard this round edits under plan
`b2cc5ef3`. The fourth (`829108` B, 56 hunks, `f5e09e03…` / `fe0edc25…`) reached the full 28 but
carried the guard **whole** — `@@ -0,0 +1,613 @@`, whose reverse empties a 597-line file this revision
only edits — which is the `G005-GUARD-PATCH-WRONG-PREIMAGE` finding; its `forward.patch` was later
overwritten by a mis-targeted `cp`, and has since been **restored and hash-verified** — 829108 B,
56 hunks, `f5e09e03…` — from the surviving `reverse.patch`, with the recovery and its independent
verification recorded in §"The overwritten audit patch" below and in
`step12/superseded/20261009_pre_guard_preimage_fix/` (including that directory's `recovery/`). The fifth
(`797285` B, 59 hunks, `522637c1…` / `0e973601…`) fixed the guard pre-image but was cut while
`test/phase5_g005_consumer_boundary_driver.cpp` still stood at 509 lines; the sixth re-cut that row at
616 after the F1 pairing experiment. **Both patch halves of the fifth pair are now preserved** — its
`reverse.patch` was restored from the surviving forward under the same label-exchange law and checked
against the full digest the fifth run recorded for itself before the loss. Its regeneration log is
**not** preserved: it is unrecoverable, that is recorded as a user-accepted single-file audit exception
rather than waived by the executor, and it is not a technical recovery. See §"The fifth pair, and what
could not come back" below.

The superseded pairs' numbers are kept here only so a superseded artifact can be
identified if it turns up in a review bundle; **the pair that goes with this candidate is the
28-file, 804954-byte sixth pair above**. `roundtrip_rc=0`, 28/28 `rev_ok`, 28/28 `fwd_ok`, and the
forward headers were diffed against the script's own `FILES` array — IDENTICAL, no strays, none
missing.

**Two of the 28 rows are pre-existing files the 18-file snapshot predates, so the snapshot has no
pre-image for either — and they are no longer treated the same way as each other.** Both were once
carried whole, and a whole-file carry of a pre-existing file reverses by **deleting** it:

* `test/phase5_session_record_snapshot_test.py` (a G003 artifact — the G003 and G004 gate captures
  `phase5_03_…`/`phase5_04_…` ran it before G005 existed). Its pre-change image *was* capturable and
  was captured before editing, so the pair now diffs the row `+21 −5` (597 → 613) against that capture
  and its reverse restores it by `cmp`. The standalone `guard_admission/forward.patch` +
  `reverse.patch` (3285 B each, `da5b9836…` / `ac9e99d7…`) is kept as a redundant copy, its guard block
  byte-identical to the main pair's in both directions; it is not a step in the rollback. This is the
  `G005-GUARD-PATCH-WRONG-PREIMAGE` fix.
* `test/phase5_navigator_landing_binding_test.py` (the `†` row, §1.5) — still carried whole, its
  reverse still **deletes** a file this revision did not create. No image exists to diff against, and
  the hunt that establishes that is below. It is the one row the script's `UNSNAPSHOTTED_PREEXISTING`
  array still prints as `PREEXISTING (no pre-image: reverse DELETES)`, and the one the log's
  `ROLLBACK LIMITATION` block still names, so that limitation travels with the patch instead of only
  with this prose.

The two byte counts are equal and that is arithmetic, not a copy: `diff` labels here are the same
length in both directions and `+` and `-` are both one byte, so swapping the directions cannot change
the size. `cmp` reports the first difference at byte 5 of line 1 (`a/` against `b/`) and the two
sha256s differ. Recorded because the *shipped* pair has the same property and it looks like a defect
until it is checked — I checked it rather than assert it.

**The file set was re-derived twice, not inherited, and each derivation found an omission.** I diffed
all 18 snapshot files against the live tree and took the 12 that differ, rather than trusting the
previous pair's list. That found the first gap: **the shipped pair omits
`test/phase5_navigator_landing_binding_test.py`, the very file step 6 edits** (`driver_source`/`codec`
are added to its `run_scenario`). Applying the shipped pair therefore does not reproduce the tree it
was cut from. It also confirms three snapshot files that differ nowhere —
`msg/FixedWingRunwayControl.msg`, `runway_takeoff/CMakeLists.txt`, `fw_wheel_controller.cpp` — are
correctly absent, which is why the pair carries 12 modified files and not 18.

I then re-derived the *other* half of the set — the files with no snapshot copy — the same way, by
enumerating what this revision actually creates instead of trusting the array I had already written.
That found the second gap: **`test/phase5_g005_production_test.py`, this round's step-5 gate, was in
neither the snapshot nor the pair**, while `step12/run_verification.sh:81` executes it. A pair that
does not carry a file the command set runs cannot reproduce the candidate it is supposed to describe.
It is added, and it is the row the first pair's table below was missing.

| + | − | pre-image | file |
|---|---|---|---|
| +35 | 0 | snapshot | `msg/LandingGearWheel.msg` |
| +84 | 0 | snapshot | `msg/Phase5RolloutStatus.msg` |
| +5 | 0 | snapshot | `src/modules/fw_att_control/CMakeLists.txt` |
| +327 | 1 | snapshot | `src/modules/fw_att_control/FixedwingAttitudeControl.cpp` |
| +100 | 0 | snapshot | `src/modules/fw_att_control/FixedwingAttitudeControl.hpp` |
| +34 | 0 | snapshot | `src/modules/fw_att_control/fw_wheel_controller.h` |
| +894 | 0 | none | `src/modules/fw_att_control/Phase5G005LifecycleTest.cpp` |
| +152 | 0 | snapshot | `src/modules/fw_mode_manager/FixedWingModeManager.cpp` |
| +18 | 0 | snapshot | `src/modules/fw_mode_manager/FixedWingModeManager.hpp` |
| +901 | 12 | snapshot | `src/modules/fw_mode_manager/runway_takeoff/Phase5Rollout.cpp` |
| +500 | 0 | snapshot | `src/modules/fw_mode_manager/runway_takeoff/Phase5Rollout.h` |
| +616 | 0 | none | `test/phase5_g005_consumer_boundary_driver.cpp` |
| +366 | 0 | none | `test/phase5_g005_phase3_legacy_status_probe.cpp` |
| +604 | 0 | none | `test/phase5_g005_production_driver.cpp` |
| +295 | 0 | none | `test/phase5_g005_production_test.py` |
| +14 | 1 | snapshot | `test/phase5_landing_full_chain_test.py` |
| +24 | 0 | snapshot | `test/phase5_navigator_landing_binding_harness.cpp` |
| +2174 | 0 | none `†` | `test/phase5_navigator_landing_binding_test.py` |
| +662 | 0 | none | `test/phase5_phase3_differential_harness.cpp` |
| +1551 | 0 | none | `test/phase5_phase3_differential_test.py` |
| +474 | 0 | none | `test/phase5_phase3_wheel_differential_harness.cpp` |
| +1434 | 0 | none | `test/phase5_reserved_vision_harness.cpp` |
| +1281 | 0 | none | `test/phase5_reserved_vision_production_test.py` |
| +688 | 0 | none | `test/phase5_consumer_rebuild_proof_harness.cpp` |
| +605 | 0 | none | `test/phase5_consumer_rebuild_proof_test.py` |
| +699 | 0 | none | `test/phase5_registry_harness.cpp` |
| +21 | 5 | step-5 capture | `test/phase5_session_record_snapshot_test.py` — pre-existing (G003) |
| +821 | 0 | none | `ros_ws/src/phase5_landing_heading/tests/test_phase5_quality_edge_transport_matrix.py` |

The last eight rows were added by the third regeneration. They are the three Phase 5 suites
`step12/run_verification.sh` executes (`:64`, `:65`, `:66`), the three harnesses those compile
(`phase5_reserved_vision_harness.cpp`, `phase5_consumer_rebuild_proof_harness.cpp`,
`phase5_phase3_differential_harness.cpp`) plus `phase5_phase3_wheel_differential_harness.cpp`, and
`phase5_registry_harness.cpp`. That derivation did not use the snapshot, it used the **command set**:
every path the recorded commands name or compile has to be in the pair, which is the same standard
that had already caught two omissions and had never been applied to the whole command set at once.
It is still one row short of the whole set — `docs/phase5_g005_implementation_delivery.md` under the
PX4 tree is a stray early draft and is deliberately **not** carried; step 12's own deliverable
`step12/migration_and_rollback.md` §1.4 says why.

The `pre-image` column says where the pair got the row's pre-change bytes, because "not in the
snapshot" and "carried whole" are not the same statement. **Twelve** rows diff against a snapshot copy.
**Fifteen** rows have `none` and are carried whole (`@@ -0,0 +1,N @@`); the log prints that per file so
a whole-file creation is not misread as new work of this revision. **For fourteen of those fifteen
`none` means what it looks like. For one it does not.** And one further row is neither: the guard,
whose pre-image is the step-5 capture.

* `test/phase5_session_record_snapshot_test.py` — added to the set by the fourth regeneration, when
  plan `b2cc5ef3` had this round edit it; the snapshot predates the file's G003-era creation, so a
  snapshot lookup finds nothing. Its pre-change bytes *were* capturable and were captured, so the row
  now diffs `+21 −5` (597 → 613) against that capture and the reverse restores it by `cmp`. It was
  carried whole until the fifth regeneration; that is the `G005-GUARD-PATCH-WRONG-PREIMAGE` finding,
  and `step12/migration_and_rollback.md` §1.2/§7 carry the fix. See the F1/guard section below.
* `test/phase5_navigator_landing_binding_test.py` — marked `†`. The independent verification found
  this one: it pre-existed the snapshot, so `none` is a statement about the snapshot rather than about
  the file, and the pair's reverse direction empties it instead of restoring it. It is corrected in
  `step12/migration_and_rollback.md` §1.1/§1.3/§1.5/§7 and named in the return as one of the two items
  this round did not decide. It remains the one path with **no usable pre-image at all**; the read-only
  hunt for one is below. `+34/−0` for `fw_wheel_controller.h` against the snapshot is the third
independent confirmation that the pre-change header declares the three `WheelController` members
**bare** — see the step-6 correction above, and `baseline/…/fw_wheel_controller.h:74-76`, read again
for this table.

Two of the fourteen creations are **step-9 tape drivers**, and their presence here needs a word because it
cuts both ways: they are test-only (no `CMakeLists.txt` anywhere references either one, so they add
zero build surface and cannot move the gate's 21-module discovery, which walks `*.py` only), and they
are genuinely part of this revision's work. But they are *instrumentation for the evidence*, not part
of the delivered behaviour, so a reviewer deciding what to merge should be able to drop them without
touching a production line.

**How far that "drop it" claim actually reaches — checked, and narrower than I first wrote it.**
There are **five** `g005` test files, not four: the four under `test/` plus
`src/modules/fw_att_control/Phase5G005LifecycleTest.cpp`. The last one lives *inside* the production
module directory, because `px4_add_functional_gtest` builds its target from a source in that
directory, and its registration is a real edit to the production module's `CMakeLists.txt:52`. So the
accurate statement is not "no `g005` test file touches `src/`" — one does, deliberately. It is: the
lifecycle test adds **no production behaviour**, and that is verifiable rather than asserted.
`px4_add_functional_gtest` opens with `if(BUILD_TESTING)` (`cmake/px4_add_gtest.cmake:81`) and builds
via `add_executable(${TESTNAME} EXCLUDE_FROM_ALL …)`, so in a normal firmware configuration the macro
is a no-op and the target is not even built. The four `test/` files reach no `CMakeLists.txt` at all.

The production-behaviour hunks are therefore the 12 snapshot-modified files, and within them the
lines that change what the aircraft does are the `Phase5Rollout` / `FixedwingAttitudeControl` /
`FixedWingModeManager` / `fw_wheel_controller` / message ones. A reviewer who wants to merge the
mechanism and reject the instrumentation can do so file by file; the pair is cut so that is possible.

**The round trip was corrected before it was run.** My first version applied the *whole* reverse
patch inside the per-file loop, so after the first file every later iteration re-applied both patches
to a tree that was already patched; had a hunk failed it would have left `.rej` files and the loop
ignored `patch`'s exit status. The script now stages a copy of the 28 files, applies the reverse pair
**once** to the whole staged tree, compares all 28 against the pre-image the pair declares for each row
(the snapshot, the step-5 capture for the guard, or empty for the fifteen carried-whole files), applies
the forward pair once, and compares all 28 against the live
tree. Result: `roundtrip_rc=0`, 28/28 `rev_ok`, 28/28 `fwd_ok`, no `.rej` and no `.orig` anywhere
under the staging directory, and both `apply_rev.log` and `apply_fwd.log` are **0 bytes** — `patch -s`
still writes diagnostics there, so an empty log is the statement that it had none.

**The command set has now been run, and it is what found the remaining eight files.**
`step12/run_verification.sh` ran once on the finished candidate, `18:10:38Z`–`18:29:20Z` (1122 s), and
recorded real cwd, argv, `PATH`, `PYTHONPATH`, elapsed seconds and exit status per command into
`step12/logs/`. Twenty-two of twenty-five commands exit 0; the full table with per-command logs is
`step12/migration_and_rollback.md` §9.

* **Commands 12, 22 and 23 are the three that do not, and they are one story.** Command 23
  (`phase3_state_test`, exit 1) is the **pre-existing, reviewed and waived** Phase 3 SDF-assertion lag:
  `verify_phase5.py` reports `continuing_waiver_fingerprint.matches: true` against
  `.omx/plans/phase5-g001-baseline-waiver-20260929.md` and lists the same three test IDs as
  `waived_failures_still_visible`. Command 22 (the acceptance gate, exit 1, 505 s) refuses for exactly
  one unwaived reason — command 12.
* **Command 12 is the blocker.** `phase5_session_record_snapshot_test.py` fails with one offender,
  `PX4-Autopilot/test/phase5_g005_production_driver.cpp`, because that test is a source-text closure
  check on the string `phase5_session_record` and this revision's own step-6 driver reads the
  manager's published session identity. The gate's own report records the consequence:
  `phase5_coverage.runs[14].verdict.classification = "rejected"`,
  `aggregate_acceptance.accepted: false`. It was invisible until now because the guard is not one of
  the five pinned files, was not in any earlier pair, and no prior round executed it.
* The cause, the two candidate repairs, why neither was taken unilaterally, and the probe result that
  costed the second one are in `step12/migration_and_rollback.md` §9.3. **This was the reason the
  delivery was returned as `needs_operator_decision` and not `completed`.** It has since been
  answered — the operator selected `admit-driver-to-guard`, and the admission is implemented and
  verified in the section below; the gate re-run that closes the loop is
  `step12_after_guard/logs/acceptance_gate.log`.

**Step 11 re-ran the checks that depend on the patch, and they agree.** After the sixth pair and the
guard re-verification: the guard's positive/negative/after-removal runs return `0/1/0` with
`verdict_rc=0`, the negative control still naming its probe; and the full acceptance gate
(`python3 scripts/verify_phase5.py --evidence-dir
outputs/phase5_g005_construction/step12_after_rework/gate`, `19:47:48Z`, `elapsed_s=370`, `exit=0`)
reports `aggregate_acceptance.accepted: true`, `reasons: []`, all 21 Phase 5 modules `passed`, the
continuing-waiver fingerprint matching on all four components with its three waived IDs still visible,
and the frozen triad still `8e894ade…`. Both gate runs share byte-identical dirty-state fingerprints,
so the rework moved no file's status. Real cwd/argv/exits are in
`step12_after_rework/logs/acceptance_gate.log`; the earlier runs are preserved, not overwritten.

Two other things the run settled rather than left asserted: the frozen SDF triad hashes to
`8e894adefd10e5bf38ba64cf03c4e66e3aafbb4590ced42227c345aa219f158f` and none of its three files has
been written since 2026-09-29, so this revision did not move it; and no command in the set started a
simulator — `px4_sitl_test` is a host test configuration, not SITL.

The pair in `outputs/phase5_g005_implementation/patches/` is the previous revision's and **must not be
handed to review**: it is missing three files this candidate contains —
`test/phase5_navigator_landing_binding_test.py` (which step 6 edits),
`test/phase5_g005_production_test.py` (which the command set executes at `:81`) and
`test/phase5_g005_consumer_boundary_driver.cpp` (added in step 9). The regenerated **28-file** pair in
`step12/` is the one that goes with this candidate — 27 after the third regeneration, 28 after the
fourth added the guard, then the guard's pre-image corrected in the fifth and the boundary driver
re-cut in the sixth. The sixth pair, 804954 B / 59 hunks / `f6910d70…` / `ef284ce4…`, round-trips
28/28, is the one described by `step12/migration_and_rollback.md` §1, and supersedes the earlier ones
kept under `step12/superseded/`.

**When each artifact was written, because two of them are minutes apart.** The command set ran
`18:10:38Z`–`18:29:20Z`. The third regeneration and its round trip wrote `forward.patch`,
`reverse.patch` and `patch_regeneration.log` at `18:30:04Z` — **after** the command set finished. That
ordering is recorded rather than smoothed over, because the honest reading of it is: the file list was
derived from the command set's own content (it had been written and read by then), the regeneration was
executed the moment the run released the tree, and the pair that goes with this candidate was not
itself an input to any command in the set — no command applies a patch, and the pair's proof is its own
round trip. Nothing under `PX4-Autopilot/test/` or `outputs/phase5_g005_construction/` other than
step 12's own outputs was written between the run's start and the regeneration, so the pair describes
the same tree the command set ran against.

### The reconciliation item — what the independent verification changed

Step 12's candidate was handed to an independent verification pass: eleven agents, one per claim
dimension, each adversarial, and each finding then put to a separate refutation stage whose default is
"refuted unless it reproduces". It ran read-only; where it applied a patch it staged a copy under
`/tmp`. Its full disposition is `step12/migration_and_rollback.md` §10. Four things landed here:

* **Repaired: the eight-file omission.** The pair carried 19 file headers and none of the eight files
  the command set executes or compiles. Regenerated to 27 files, round-tripped 27/27 both ways, rc 0.
  (Superseded since: the fourth regeneration under plan `b2cc5ef3` took the pair to 28 by adding the
  guard this round edits, the fifth corrected that row's pre-image, and the sixth re-cut the boundary
  driver — §1 of `step12/migration_and_rollback.md`. The current pair round-trips 28/28, rc 0. The 27
  above is what *that* pass did.)
* **Not repaired, corrected instead: the `†` row.** `test/phase5_navigator_landing_binding_test.py`
  pre-existed the pair's declared pre-image. Confirmed by four independent lines of evidence, the
  strongest being the pre-change battery of `2026-10-08 22:52 PDT` — six minutes *after* the snapshot —
  which ran it (`Ran 55 tests … OK`). Its pre-change bytes are retained nowhere in this delivery, so no
  pair can be repaired into a true diff for that path; what was done is to stop the record claiming the
  file is new and to stop §7 telling a migrator to delete it.
* **Two findings refuted, and worth knowing they were raised.** "This revision edited the frozen Phase 3
  sources" and "the reverse patch fails to delete the whole-file creations" — both reproduce
  mechanically, neither is a defect of this candidate. The first is pre-existing hardware-migration
  state that the plan preserves and this record already qualifies at `:675-680`; the second is ordinary
  `patch` behaviour that §1.2 documents and §7 compensates for.
* **Two miscounts in this record corrected, and one prose reason.** The mavlink-mentioning records are
  16, not 12 (`:651`); `step9_downstream_observation.md` is 40 724 B, not 36 146 (`:463`); and step 5's
  paragraph on why F1 stays open blamed freshness, which the step-9 tape contradicts — it is corrected
  in place above, with the tape's own values (the `p5ctl 8` cycle satisfies `frame_bound` and still
  takes the refused arm, so the arm does not require `frame_bound` false and the observable isolates
  nothing). All three were re-measured here before editing; the verdicts they support are unchanged.

The pass also recorded four notes about evidence rather than behaviour — no retained baseline copy for
one of the five pinned files, a superseded 2026-10-03 baseline that hashes two of them differently, the
fact that neither the plan handoff nor the test spec defines the pinned set, and the refutation-stage
caveat on the differential re-run (which the command set's own command 9 then executed: `Ran 35 tests
… OK`). They are written out in `step12/migration_and_rollback.md` §10 and none of them changes a
verdict.

### Where this round stopped, and how it was reopened

Steps 1–12 of the plan are executed and recorded above. **Step 13 — handing the finished candidate to
an independent plan review — was not started by this round**, because the thing a review would have
had to adjudicate was a check the executor declined to edit on its own initiative:
`phase5_session_record_snapshot_test.py`'s closure guard, whose single failure was this revision's own
production driver (Step 12, "Command 12 is the blocker"). The round was returned as
`needs_operator_decision` with that question, and with the `†` row of
`step12/migration_and_rollback.md` §1.5 recorded as the second item.

**That return has since been answered and the work resumed under a new approved plan.** The operator
content decision (`source=bridge:technical-plan-revision:20261010:G005:driver-guard-order-R1`, bound to
`request_id=d3507a0e-c0f0-497b-913f-896e197306e8`) selected **`admit-driver-to-guard`** — admit the
driver to the guard's allowed-consumer set, with the guard's other checks preserved. The independent
plan review then rejected the first ordered revision with finding **R1 (major)**: its steps confirmed
the plan only *after* the implementation steps, a dependency cycle. Plan `b2cc5ef3`
(`plan_digest 3e4b72a2b4b9c92e0596a43f57830acb9dfffff9e13a9a96a24a24df83b21007`) is the
order-corrected revision: plan review and confirmation before implementation, and a separate
independent **implementation** review after it. Its `material_confirmation` was consumed at
`2026-10-09T19:13:38.932Z`, which is the execution gate for everything below.

## The guard admission — plan `b2cc5ef3`, implemented

**Pre-image first, taken before any edit.** `guard_admission/pre_image/` holds the guard as it stood
(`cp -p`, so the mtime is preserved): 597 lines, 33 294 bytes, sha256
`5e318e65a7cb554fb6dc83a173bf816a30dc44779d89d769008c5f2a3ca501d2`, captured
`2026-10-09T19:15:48Z` from the live working tree. Its mtime is **2026-09-29 18:36:33** — it had not
been written since the G003 era, which is independent evidence that this round's first gate failure
came from the *new driver file* and not from any drift in the guard.

**The admission is one exact path, and nothing else moved.** Four hunks, all inside the guard's own
allowlist, docstring and assertion message:

| hunk | what changed |
|---|---|
| 1 | new `PRODUCTION_DRIVER = TEST_DIR / "phase5_g005_production_driver.cpp"` + `G005_RECORD_CONSUMERS` set, with a comment in the style of the existing G003 block |
| 2 | the closure test's docstring records the G005 addition |
| 3 | `allowed = { … } \| G003_RECORD_CONSUMERS` → `… \| G003_RECORD_CONSUMERS \| G005_RECORD_CONSUMERS` |
| 4 | the assertion message now names the driver |

Explicitly **unchanged**, and checked rather than asserted: `search_roots` (still all five roots
including `PX4_DIR / "test"`), the scanned-suffix set, the `"phase5_session_record_snapshot" in
path.name` exemption, every other allowlist entry, and every other assertion in the file. There is no
directory-wide, extension-wide or prefix-wide exemption; the operator's clause forbidding one is
satisfied by construction, because the only widening is a single `Path` object.

**Why the driver is a legitimate reader — read from the driver, not inferred.** It touches the record
twice (`:236-237`): `phase5_session_record_s record{}; sim_read(ORB_ID(phase5_session_record), record)`.
It consumes `armed_session_id` and `px4_boot_nonce` so that each verdict below it is built from *the
manager's own published session* rather than from a value the driver chose. That is test attribution —
naming which flight a verdict belongs to — not a control input, and the driver is a test-only
translation unit with zero `CMakeLists.txt` references anywhere in the tree.

**Positive and negative verification, both real.** `guard_admission/verify_guard_admission.sh`,
cwd `/home/raychill/FixedWing_Vision_Landing/PX4-Autopilot`, logs in `guard_admission/logs/`:

| run | argv | result |
|---|---|---|
| positive | `python3 test/phase5_session_record_snapshot_test.py` | `Ran 16 tests … OK`, exit 0 |
| negative control | same, closure test only | `FAILED (failures=1)`, exit 1 |
| after removal | `python3 test/phase5_session_record_snapshot_test.py` | `Ran 16 tests … OK`, exit 0 |

The negative control is the load-bearing one, and it is exact rather than indicative. It creates
**exactly one** file — `test/phase5_g005_unadmitted_reader_probe.cpp`, a reader of the record that was
never admitted — deliberately under `test/`, the same root the admitted driver lives in, so it also
proves the admission did not become a directory-wide exemption. The guard's verdict is
`AssertionError: Lists differ: [] != ['PX4-Autopilot/test/phase5_g005_unadmitted_reader_probe.cpp']` —
"Second list contains **1** additional elements" — so the failure is the probe and nothing else. The
probe was removed, the removal verified (`exists=no`), and the guard re-run clean. `verdict_rc=0`.
This is the operator's clause 3 answer: the closure still closes, and the test is not merely a
whitelist that lets this round's own file through.

**Post-image.** 613 lines, 34 349 bytes, sha256
`86371d19bc7452e2d57c79b48e2261842e25d080cbac81729c9f99f057bac693`, captured `2026-10-09T19:16:42Z`.
Reversal is exact in both directions (see the Step 12 preamble): `reverse.patch` restores `5e318e65…`
byte-for-byte and `forward.patch` re-applies to `86371d19…` byte-for-byte, proven in a temp dir with
the real tree untouched.

## The missing pre-image — hunted read-only, and registered rather than waived

The plan required a real search for trustworthy pre-change bytes for
`test/phase5_navigator_landing_binding_test.py` (128 015 B, `22871dac…`) before accepting that its
reverse patch deletes it. The full hunt is `guard_admission/pre_image_hunt.md`; **ten sources** were
checked and every one is ruled out: Git objects (the file is untracked and `git log --all` over it is
empty, so no revision of it was ever committed), `git stash` and `git fsck --lost-found` (both empty),
the 18-file snapshot (predates it), the `__pycache__` `.pyc` (compiled 10:47:52, **75 s after** the
source's own 10:46:37 mtime, so it is bytecode of the post-edit file — and bytecode could not yield
byte-exact source anyway), the staged `/tmp/rt_fwd`, `/tmp/rt_fuzz_fwd` and `/tmp/mut2` trees (target
absent from all three), the `/tmp` pre-change captures (test *output*, not source bytes — including
`pre_change/…out`, which is 155 bytes of `Ran 55 tests … OK`), editor sidecars (none exist), archives
and bundles (none), and the host-shared `/mnt/hgfs/vm_share` (its only Phase 3/4 archive is dated
**2026-08-20**, and listing it without extracting gives `grep -ci phase5` = **0** and
`grep -ci navigator_landing_binding` = **0** — it predates Phase 5 entirely).

That the file *pre-existed* is separately established, so the absence of a pre-image is not the
absence of the file: the G003 and G004 gate capture triples
(`outputs/phase5_g003_evidence/gate/phase5_03_…`, `outputs/phase5_g004_evidence/gate/phase5_04_…`)
ran this exact suite before this revision touched it.

Consequence, registered as the operator's clause 4 requires: the reverse patch for that path
**deletes a pre-existing file**; this is **not** a full rollback and must not be reported as one; it
is **not** waived as acceptance-complete and stays open for the independent implementation review;
the migration manifest must **forbid** treating that path as a new file. Bidirectional patch success
is evidence only against the actually selected baseline, and shows nothing about this file's own
history.

## F1 — the paired frame-pairing experiment executed; the counterexample is now attributed

The plan is explicit that F1 must not be auto-closed: its "reached but not uniquely attributed" state
had to be re-checked against real production-path evidence, and if unresolved it stays open for the
independent implementation review. The review then found the re-check had only *re-tallied* the
earlier tapes: the production tape has no `bound=` field, the frame/registry tape never covered
`bound=0` with `status=1`, and the legacy probe records no registry verdict. That was correct — the
state cannot be counted out of those tapes, because none of them separates the two causes. So the
experiment was **built and run** rather than counted a second time.

### Why the three old artifacts could not do it

| artifact | cycles | schema | `bound=0` with `status=1` |
|---|---|---|---|
| `step9_prod_current.log` (production differential) | 60 | `mgr_p5r_on/off … setpoint_type= armed=`, `WCYCLE wheel … wheel_published=` — **no `bound=` field** | not expressible |
| `consumer_boundary_run.log` (frame/registry tape, **pre-experiment**) | 65 | `CYCLE … runway= status= bound= status_age_us=` | **0** |
| `step9_probe_current.log` (legacy status probe) | 19 | `CYCLE p3/p5ctl/stale N yaw= enabled= neutral= status= bound= published=` | **2** (`p5ctl 9`, `p5ctl 10`) |

The frame tape's pre-experiment distribution was `nolink bound=0 status=0` ×60, `reg0 bound=0
status=0` ×1, and `fresh`/`stale`/`repeat_two`/`claim_two` all `bound=1 status=1` ×1 each: the state
F1 turns on was never exercised there. The two cycles that did reach it are in the probe, and they
isolate nothing — `p5ctl 9/10` report the wheel driven anyway (`neutral=0 published=1`), the probe
records no ledger surface at all (`LEDGER`, `refusal`, `obligation`, `token` each count 0), and the
state appears identically in `step9_probe_prechange.log`. That is why F1's counterexample was
"reached but not uniquely attributed": **the arm at `:405-407` is the same arm a refused
`consumeVision` takes**, so seeing it on an unbound cycle says nothing unless the ledger's answer on
that same cycle is also on the tape.

### The experiment

`PX4-Autopilot/test/phase5_g005_consumer_boundary_driver.cpp` (sha256
`3c5219ec8530ca0399d2aa6f30c018a9d4b1af96cd41119075fc55b3a72fe2d9`) gained `section=pairing`, driven
by `step9_logs/run_consumer_boundary.py`. Two cycles hold session, token, purpose, heading, freshness,
registration, process and instance equal and differ **only** in the pairing — `status_offset_us` is 0
on the first and 1 on the second, so `frame_bound` is true on one and false on the other — and the
ledger is asked about that same token between them, with its answer printed in the facility's own
token name. Tape: `step9_logs/consumer_boundary_run.log`, now **67** `Run()` entries (was 65) and
44 873 B (was 41 109); the pre-experiment tape is preserved byte-for-byte under
`step9_logs/pre_pairing/` with its sha256. Sections 0–5 are unchanged: stripping the one field this
change added (`normalized_bits=` on the `FRAME` line, so the final wheel output is numeric per cycle)
leaves 478 lines identical in both directions.

| | cycle 65 `bound` | cycle 66 `unbound` |
|---|---|---|
| `CYCLE` | `runway=1 status=1 **bound=1** status_age_us=0` | `runway=1 status=1 **bound=0** status_age_us=0` |
| `frame_heading_rad` | `3ecccccd` = 0.40 | `3ecccccd` = 0.40 |
| `steering_wheel_yaw_setpoint` | `3ecccccd` = **0.40**, the frame heading | `3fd9999a` = **1.70**, the vehicle yaw |
| `CONSUMER` | `frame_refused=0 report=1/0/3` (VISION, no result) | `frame_refused=1 report=2/2/3` (cleanup, completed) |
| `FRAME` final wheel output | `published=1 normalized=1 normalized_bits=bed72c6b` = −0.4203 | `published=1 normalized=1 normalized_bits=bd4d9e84` = −0.0502 |

The reservation is real and its token is read back: `RESERVE three result=0 allocated=1 token=3`, with
`LEDGER after_reserve_three … obligation=possibly_owned token=3`. Between the two cycles the registry
is asked directly, on that token: **`PAIR_VERDICT before_unbound token=3 result=ok`**, and the ledger
either side of it reads `registration=grantable … obligation=active token=3 allocations=3
cleanups=2 receipts=2/2 fault=0 last_refusal=ok`. After the refusing cycle the ledger is
**unchanged** — `LEDGER after_unbound … obligation=active token=3 … last_refusal=ok`.

### What it settles, and what it does not

* **Settled: on a cycle the ledger accepts, an unbound frame is refused by the pairing alone.** The
  ledger's own verdict on the very token is `ok` immediately before the refusal, its state is
  identical on both sides of it, and `last_refusal` records no refusal at all — so the second cause
  the earlier pass could not exclude is excluded by measurement, not by argument. The same token, same
  session, same headings, with `bound=1`, is granted on the preceding cycle under that same state.
  F1's counterexample is therefore not merely *reached*, it is *uniquely attributed*.
* **Not settled, and stated rather than glossed: this is not a two-tree differential.** The
  production differential driver cannot host the experiment at all — the pre-change tree has no
  registry (`Phase5Rollout.h` there declares no `Phase5WheelConsumerRegistry`, `grep -ci phase5` over
  its `FixedwingAttitudeControl.hpp` is 0, and the staged baseline `Phase5Rollout.cpp` is what gets
  linked), so no trajectory in it can reach the grant arm, let alone a paired one. The pairing tape is
  therefore working-tree-only, and its frames are published by the driver rather than by the manager's
  rollout loop. What is under test is the consumer's response to a given pair of frames and the
  ledger's verdict on them; both are the production objects, reached through the production calls
  (`settleProcessIdentity`, `reserveVision`, `consumeVision`, the real `Run()`), but the *publisher* is
  a test instrument. That substitution is what the finding's "if it cannot be implemented, report the
  limitation" clause covers, and it is reported here rather than absorbed.
* **The status itself is not changed here.** Following the plan, F1's disposition is handed to the
  independent implementation review with this evidence; the record does not relabel it.

## The Phase 3 failures in the command set — pre-existing and waived, with the fingerprint intact

Command 23 (`phase3_state_test`) exits 1, and because "any new failure blocks" this had to be settled
rather than assumed. It is the reviewed G001 baseline lag, and the evidence is direct: the run reports
**`Ran 27 tests … failures=3`** — the exact count `.omx/plans/phase5-g001-baseline-waiver-20260929.md`
declares — and the three FAILs are precisely its three named signatures
(`…rear_contact_depth`, `…verified_phase3_sign`, `…sdf_is_synchronized`). The continuing-waiver
fingerprint matches byte-for-byte, all four components:

| component | reviewed in the waiver | measured 2026-10-09 |
|---|---|---|
| `test/phase3_ground_alignment_state_test.py` | `9dc5f72e…` | `9dc5f72e…` ✓ |
| `phase3_steerable_plane.sdf` | `833e52ef…` | `833e52ef…` ✓ |
| `phase3_steerable_plane.sdf.last_generated` | `833e52ef…` | `833e52ef…` ✓ |
| Gazebo submodule revision | `8b972f43…` | `8b972f43…` ✓ |

The gate agrees independently: `continuing_waiver_fingerprint.matches: true`,
`underlying_suite_status.px3_state_raw_exit_code_nonzero: true`, and all three IDs listed under
`waived_failures_still_visible`. The frozen triad is unmodified against git, so this round's builds
did **not** regenerate the SDF — which is the specific drift CLAUDE.md warns about, and the one that
would have voided the waiver. **No new failure; the block does not trigger.**

**The gate's refusal was one reason, and it was the guard.** Command 22 exited 1 with
`aggregate_acceptance.accepted: false` and a `reasons` array of length **1**, naming only
`phase5_14_phase5_session_record_snapshot_test`. That single reason is what the admission above
remedies.

**Re-run after the admission, and it now accepts.** `step12_after_guard/logs/acceptance_gate.log`,
same cwd and argv, `start=2026-10-09T19:18:54Z`, **`elapsed_s=488 exit=0`**:

| field | before | after |
|---|---|---|
| `aggregate_acceptance.accepted` | `false` | **`true`** |
| `aggregate_acceptance.reasons` | 1 (`phase5_14_…`) | **0** |
| `continuing_waiver_fingerprint.matches` | `true` | `true` |
| `waived_failures_still_visible` | 3 IDs, raw exit 1 | 3 IDs, raw exit 1 |

Three things in that table matter together. The acceptance flipped on the guard alone — no other
reason appeared or disappeared. The waiver fingerprint still matches, so the Phase 3 failure stayed
classified as `waived_baseline` rather than being absorbed. And the waived failures **remain visible**
with a nonzero raw exit, which is what the waiver requires: the gate distinguishes underlying suite
status from aggregate acceptance rather than hiding the three. *Tests passing does not mean SITL or
real-aircraft acceptance.*

## The full re-verification set, after implementation

Per the plan's clause 6, re-run after the implementation, each with real cwd/argv/exit:

| check | result |
|---|---|
| guard, full | `Ran 16 tests … OK`, exit 0 |
| guard, negative control | exit 1, offender list exactly the one unadmitted probe |
| guard, after probe removal | `Ran 16 tests … OK`, exit 0 |
| `verify_phase5.py` (full acceptance gate) | `accepted: true`, reasons **0**, `exit=0`, 488 s |
| five pinned hashes | all five byte-identical to the lock |
| G001 waiver signature + fingerprint | `matches: true`; 27 tests / 3 failures / 0 errors / 0 skips; all three named IDs |
| patch pair | 28 files, round-trip `rc=0`, 28/28 both ways, no strays |

**Not closed by any of this, and handed on rather than absorbed:** F1's *status* is not changed here
(§ F1 above — the paired experiment is executed and the counterexample is now attributed, but the
plan forbids the executor auto-closing it), and the `†` row's missing pre-image stays a registered
limitation (§ above), as does the working-tree-only venue of the pairing tape. The plan puts all
three in front of the independent **implementation** review, which is a separate step from the
independent *plan* review that preceded this work; none is a decision the executor can take.

## The overwritten audit patch, restored — `G005-AUDIT-PATCH-OVERWRITTEN`

This section records the bounded rework that answered `G005-AUDIT-PATCH-OVERWRITTEN` [major]: the
fourth pair's `forward.patch` in
`step12/superseded/20261009_pre_guard_preimage_fix/` had been destroyed in place by a mis-targeted
`cp`, and the surrounding docs registered the loss. Registering it was not enough — a registered loss
is not a preservation, and the executor cannot waive the plan's requirement to keep the superseded
pair and its audit, so the bytes had to come back or Bridge had to rule the requirement infeasible.
They came back.

**The finding was right about the incident and wrong about the outcome.** The incident stands exactly
as `step12/superseded/20261009_pre_guard_preimage_fix/README.md` described it: the `cp` overwrote that
path with the fifth pair's `forward.patch` (797285 B, `522637c1…`, correctly filed under
`../20261009_fifth_pair_partial/`), the fifth pair's reverse and log were lost to the same
regeneration, and no copy of the `f5e09e03…` bytes existed as a file. That last point was re-searched
in this round across every mount rather than the root filesystem alone — including the VMware host
share under `/mnt/hgfs`, which the earlier `find / -xdev` hunt would not have entered — with the same
result. What was wrong was the conclusion drawn from it: those bytes were never gone, only
re-encoded.

**Why they were recoverable.** `step12/regenerate_patches.sh` emits the two halves from one per-file
diff with the two `--label` arguments exchanged (`:182–183`):

    diff -u --label "a/$rel" --label "b/$rel" "$pre" "$live" >> "$FWD"
    diff -u --label "b/$rel" --label "a/$rel" "$live" "$pre"  >> "$REV"

Exchanging the labels and the operands leaves the diffed content untouched, so the halves differ in
exactly three mechanical ways — the two header labels swap, each hunk's two ranges swap, and each
change region's two groups swap while their signs flip (a unified diff prints a change region as all
`-` lines, then all `+`). Every body byte of one half is a body byte of the other, which is why a
re-encoding can recover the file and a *guess* could not.

**The transform was proven before it was used.** `recovery/mirror_patch.py` implements the
re-encoding, and it was applied first to the **current** (sixth) pair, whose halves both exist:
regenerating `forward.patch` from `reverse.patch` reproduces it byte for byte — `cmp` clean over the
whole 804954-byte stream, 28 files, 59 hunks, `f6910d70…` on both sides. Only then was it pointed at
the fourth pair's surviving half. It refuses rather than guesses on anything malformed: a change
region that is not "all `-` then all `+`", a hunk that ends off-count, a header where a body line was
expected, or any output whose length differs from its input all abort the run.

**Verification, re-runnable and independent of the transform.** `recovery/verify_recovery.py` (log:
`recovery/verify_recovery.log`), run from its installed location against the installed file:

| | check | result |
|---|---|---|
| A | bytes / hunks / sha256 against the pre-loss identity | `829108` / `56` / `f5e09e0318f91a24af3904f9823acbacc1f6912167ce3bf8ddfbb5642fb660c7` — all three MATCH; surviving reverse `fe0edc25…` |
| B | the surviving reverse re-encoded and compared to the installed forward | byte-identical |
| C | each of the 28 rows re-derived with the real `diff` against the real baselines | **27/28** identical; the 28th is the expected driver row |
| D | a real `patch` round trip on a staged pre-image tree | forward exit 0 → 27/28 rows equal live; reverse exit 0 → **28/28** restored |

The 28th row is `test/phase5_g005_consumer_boundary_driver.cpp`, whose live file was extended 509 →
616 after the fourth pair was cut, so no re-derivation from the current tree can reproduce its
fourth-pair block. It is checked against the surviving reverse instead: its recovered `+509` lines
flip-match the reverse's `-509` lines exactly, agreeing with the pre-fix log's `+509 -0` for that row.
Check C is the one that never asks how the file was made — only whether the same `diff` invocation
that generated the pair still reproduces it from the baselines — and that is the check that makes the
restoration evidence rather than self-consistency.

**The hash is what closes it.** `f5e09e03…` was committed in three independent places before the loss
— the pre-fix regeneration log (`logs/patch_regeneration.log:36`), the directory README, and the
reviewer's finding — so a file meeting it is the committed file, not a stand-in. One further
corroboration involves no transform at all: the README cites the guard's whole-file hunk at
`forward.patch:14809`, and the restored file carries `@@ -0,0 +1,613 @@` on exactly that line — the
defect this directory exists to document, readable in the first direction again and not only the
second. The tooling and its log are preserved under `recovery/`, with a README, so all of this can be
re-run rather than believed.

**What this round does not claim.** The restoration is of an *archived audit artifact*; no production
source, test, patch under review, or acceptance criterion changes with it. F1's status is still not
closed, the `†` navigator pre-image is still missing, and SITL and real-aircraft acceptance were
**not** run and are **not** certified by anything here.

**The fifth pair, and what could not come back.** An earlier revision of this section argued that only
one of the fifth pair's two losses was repairable and that its `reverse.patch` had to stay unfiled,
because only its byte count, hunk count and an 8-hex prefix were thought to survive. That was wrong
about the evidence, in the same way the earlier round was wrong about the fourth pair's bytes: the
full digest was never gone, it was in a machine record rather than a file. It has been restored and
verified, and the log — which genuinely cannot come back — went to the Bridge rather than being
registered as a limitation, and has since been accepted there as a single-file audit exception. Both
halves of that are recorded in §"The fifth pair, and what could not come back" below.

### The acceptance gate, re-run over the restored archive

`scripts/verify_phase5.py` was re-run over the tree in the state this rework leaves it. The plan
requires the gate after implementation, and the earlier attempt of this round had been interrupted
before producing a verdict. The real invocation, recorded in
`step12_after_audit_patch_recovery/logs/acceptance_gate.log`:

    cwd    = /home/raychill/FixedWing_Vision_Landing
    argv   = python3 scripts/verify_phase5.py --evidence-dir \
             outputs/phase5_g005_construction/step12_after_audit_patch_recovery/gate
    start  = 2026-10-09T20:10:46Z   end = 2026-10-09T20:17:45Z   elapsed = 419 s   exit = 0

`step12_after_audit_patch_recovery/gate/report.json` reports
`aggregate_acceptance {"accepted": true, "reasons": []}`, `continuing_waiver_fingerprint.matches`
true, and every suite status identical to the `step12_after_rework` run that preceded it; the
`run_incomplete` marker is absent, which is the gate's own definition of a complete bundle. The
per-suite stdout/stderr and the driver JSON for all 21 entrypoints are in that `gate/` directory.

The interrupted earlier attempt is preserved rather than discarded, at
`step12_after_audit_patch_recovery/logs/interrupted_run/`, with a note saying so. It carries no
`report.json`, so it supports no conclusion; it is kept because silently overwriting evidence is
the defect this round exists to repair.

The result moves nothing in scope. The restoration touched an archived audit artifact and four
documents — no production source, test, patch under review or acceptance criterion. A passing gate
is still not SITL or real-aircraft acceptance.

### The fifth pair, and what could not come back

`G005-AUDIT-HISTORY-STILL-MISSING` [major] held that the fifth pair's `reverse.patch` and its
regeneration log were both still missing, that the fourth-pair restoration and the current 28-file
round-trip do not discharge the plan's requirement to preserve the superseded pairs and their audit,
and that the executor may not register that loss as a limitation and treat the task as done. The patch
half is restored and verified; the log half went to the Bridge and has been accepted there as a
recorded single-file audit exception. Neither is claimed as more than it is, and the exception is not
a recovery.

**The patch half: restored, against a commitment made before the loss.** The earlier README in that
directory argued the reverse had to stay unfiled because only its byte count (`797285`), its hunk
count (`59`) and an 8-hex prefix (`0e973601…`) survived. That argument was wrong about the evidence,
and in the same way the previous round was wrong about the fourth pair's bytes: the full digest was
never gone, it was simply not in a file. The prior agent session that drove the fifth regeneration —
`/home/raychill/.claude/projects/-home-raychill-FixedWing-Vision-Landing/abad3df1-7db8-4784-a488-4f947cc114e3.jsonl`
— captured the fifth run's own `sha256sum` output at **line 13383, `ts=2026-10-09T19:35:55.738Z`**
(run `start=2026-10-09T19:35:46Z`) and again at **line 13472, `ts=2026-10-09T19:37:56.688Z`** (run
`start=2026-10-09T19:36:16Z`), each carrying
`0e9736018bf18598eda142fcd8c6f03863bdab777e6aa124c617c46321e0d0f4` for `.../step12/reverse.patch` and
`522637c11f86157ac9720dd7ba37d711eb1f2dc5aab699c70b167b1ec29590dd` for `.../step12/forward.patch`.
Both records predate the truncating sixth run, whose `start=2026-10-09T19:43:07Z` is read from the log
now on disk. A separate pre-loss record at `ts=2026-10-09T19:36:18.689Z` (line 13399) hashed the two
then-live files directly with `sha256sum` and agrees, so the commitment is not a single log's claim
about itself.

The bytes were re-derived from the surviving `forward.patch` with the generator's own law
(`step12/regenerate_patches.sh:182-183`: one per-file diff, the two `--label` operands exchanged), using
the tool preserved from the fourth-pair recovery, `step12/superseded/20261009_pre_guard_preimage_fix/recovery/mirror_patch.py`.
`step12/superseded/20261009_fifth_pair_partial/recovery/verify_recovery.sh` (output in
`recovery/verify_recovery.log`) **reads that commitment back** from the record instead of restating it,
takes the transform through two controls whose answers are independently known —
`mirror(sixth reverse) == sixth forward` (`f6910d70…`, both halves on disk) and
`mirror(fourth reverse) == fourth forward` (`f5e09e03…`) — and files the result only if the derived
digest equals the committed one *and* `mirror(mirror(f)) == f`. Both hold: `797285` B, `15687` lines,
`59` hunks, `28` file headers, sha256
`0e9736018bf18598eda142fcd8c6f03863bdab777e6aa124c617c46321e0d0f4`, identical to the pre-loss
commitment. `step12/superseded/20261009_fifth_pair_partial/reverse.patch` now holds those bytes, so
the fifth pair is preserved in both directions like the fourth.

Two limits on that, stated rather than left to be inferred. The fifth pair is a *historical* artifact —
the tree has moved on, so a fresh 28-file round-trip of this pair cannot be re-run; its round-trip
(`rev_ok=28`, `fwd_ok=28`, `roundtrip_rc=0`) is the one captured pre-loss, and its identity now rests
on the digest. And the verification is only as durable as the transcript it reads: if that record is
ever pruned, the bytes remain correct but the check degrades to the constants quoted above.

**The log half: not restorable, and accepted as a single-file audit exception.** The fifth pair's
`logs/patch_regeneration.log` is gone and does not meet the standard the patch halves meet:

* A log is not a diff. No surviving artifact mirrors it, so the label-exchange law has no purchase on
  it and there is no re-encoding path in the surviving evidence.
* No pre-loss digest of it was found, and none is recorded — the decisive difference from the patch
  halves. A search of this repository, of `/tmp` and `/var/tmp`, and of the agent machine records turns
  up only three files of this kind: the sixth log on disk, the fourth log (preserved, at
  `step12/superseded/20261009_pre_guard_preimage_fix/logs/`) and a partial stdout capture of the fifth
  run. Every 64-hex digest recorded for the fifth pair is a digest of a *patch*; none is a digest of
  the log. The search method is not the limitation: the same search surfaces the digest that *was*
  recorded for the fourth log,
  `58fd0d57984c1d5894afe28e89559a37cbdf53a8fd9dfd970a3ee4fdd37cf113`, so a log digest would have been
  found had one ever been written. That said, the search is evidence and not proof of universal
  absence — a finite search cannot establish that no other copy exists anywhere, and nothing here
  claims it does. What it supports is the narrower point: no commitment to the log's bytes is recorded
  in any evidence reachable from this machine, so a re-rendering could be checked only against a byte
  count and a hunk count, which is a sanity check rather than a commitment — and filing it as
  `patch_regeneration.log` would be precisely the plausible reconstruction wearing an original's name
  that this archive refuses.
* The original is also run-ambiguous. Two fifth runs printed the identical `797285` pair, distinguishable
  only by their random `roundtrip_dir=` value, so "the fifth log" is not a single well-defined byte
  string even in principle from the surviving captures.

What the audit actually needs from that log *is* preserved, filed as what it is. The fifth run's stdout
survives as `step12/superseded/20261009_fifth_pair_partial/recovery/surviving_captures/regen_console_stdout_fifth_run.txt`
(sha256 `261f48e6319a2a79b38cbf0a64cd3a58e3d2cfbe2bef638a2a1599874286ff78`, 2092 B, mtime
`2026-10-09 12:36` local), copied out of `/tmp` before that directory is cleared. It carries the guard
row verbatim — `pre_image_bytes=33294`, `pre_image_lines=597`, `5e318e65…`,
`reverse_restores_pre_image=yes`, both `*_block_equals_standalone_guard_patch=yes`,
`guard_pair_forward_bytes=3285`, `guard_pair_reverse_bytes=3285`, the two `guard_admission/` digests,
`final_rc=0` — together with the `ROLLBACK LIMITATION` block. It is deliberately **not** renamed
`patch_regeneration.log`, because it is not that file.

**The decision on that one file, recorded.** Because this rework's rule is that an executor may not
waive the requirement itself, the unmet half went to the Bridge. The operator decided it as
`accept-documented-loss` — Bridge operator content decision (material replanning), request_id
`255fbbea-2582-4e85-8e4e-c5ce649430fc`, request_digest
`fd09db933caaff3686763f8af970e63b9148d6d64f011bafd8463e54805ebafd`, decision_digest
`9ce759bf063b28ddbac7fa0d8eb21ba6f57820313a455a45f7060c167db29419`, bound to plan
`plan-5ddd7441-99dc-4946-b2f4-f7a14e4ce1af-cec783a8` (plan_digest
`826501952f4752f5333d0e5a5c6c2fffc560babb8ddfd9e6a026715b7b1c65b6`, approval_id
`151dd0e9-a6c7-4132-a539-b6214ec89f1e`, consumed `2026-10-10T04:38:18.314Z`).

The exception is scoped to `.../20261009_fifth_pair_partial/logs/patch_regeneration.log` and nothing
else. It accepts a *recorded* single-file audit absence. It is **not** a technical recovery of the log,
it does **not** close G005, and it does not relax the retention obligation on any other historical
patch or audit, nor the separately-open items — the binding test's missing real pre-change bytes and
the migration/reverse-patch unrecoverable scope, F1's attribution status, control safety, the guard
closure, the five pinned test boundaries, the original seven acceptance criteria, and the exact G001
waiver fingerprint. The corresponding item in `G005-AUDIT-HISTORY-STILL-MISSING` may be closed as a
user-accepted single-file audit absence only after the independent implementation review checks this
decision against the preserved evidence; it must never be written as a successful technical recovery.

Independently of the prose, this round re-derived every load-bearing fact with fresh commands and
recorded them in `step12_after_decision_record/logs/verify_decision_record.log`: the two patch halves'
full digests and counts; the capture's bytes and digest; the commitment re-extracted from the machine
record, line-anchored so a digest cannot be paired with a path from a different line; the same path
shown holding the fifth digest pre-loss and the sixth digest at `19:43:14Z`, which localises the
destruction to the window the truncating run's `start=2026-10-09T19:43:07Z` predicts; and the recovery
script re-run to exit 0.

### The acceptance gate, re-run over this state

`scripts/verify_phase5.py` was re-run over the tree in the state this round leaves it, into a fresh
evidence directory rather than an existing one. The real invocation, recorded in
`step12_after_fifth_pair_restoration/logs/acceptance_gate.log`:

    cwd    = /home/raychill/FixedWing_Vision_Landing
    argv   = python3 scripts/verify_phase5.py --evidence-dir \
             outputs/phase5_g005_construction/step12_after_fifth_pair_restoration/gate
    start  = 2026-10-09T20:44:51Z   end = 2026-10-09T20:51:15Z   elapsed = 384 s   exit = 0

`step12_after_fifth_pair_restoration/gate/report.json` reports
`aggregate_acceptance {"accepted": true, "reasons": []}`, `continuing_waiver_fingerprint.matches`
true, and `evidence_bundle.complete` true; the `run_incomplete` marker is absent, which is the gate's
own definition of a complete bundle. All nine entrypoints carry the same status as the
`step12_after_audit_patch_recovery` run that preceded this one, and `underlying_suite_status` is
equal — including `px4_phase3_ground_alignment_state` exiting 1, the known reviewed-and-waived G001
failure whose fingerprint still matches.

The result moves nothing in scope. This round touched an archived audit artifact, one recovery script,
one filed capture and four documents — no production source, no test, no pin, no patch under review and
no acceptance criterion. A passing gate is still not SITL or real-aircraft acceptance.

**Why that report is reused rather than re-run for the decision round, and what was checked to say so.**
The decision round's own changes are confined to `outputs/`: three documents edited, one verification
script and its log added under `step12_after_decision_record/`, and nothing else. Reuse is sound only if
the tested inputs are unchanged, so that was checked directly rather than assumed:

* No gate input reaches these documents. `scripts/verify_phase5.py` and `PX4-Autopilot/test/*.py`
  contain no reference to `superseded`, `20261009_fifth`, or the fifth-pair directory, so editing
  READMEs and records under `outputs/` cannot change any suite's result.
* No source drifted. `find PX4-Autopilot ros_ws scripts tests configs docs -newermt
  '2026-10-09T20:44:51Z' -type f` — the gate's own start, given **UTC-explicitly** — returns nothing
  outside `outputs/`, so the bundle the gate measured at `2026-10-09T20:44:51Z` is the tree as it
  stands now. The `Z` is not cosmetic. An earlier revision of this bullet quoted the tz-naive string
  `2026-10-09 20:44:51`; `find` parses that as *local* time, so on this UTC-7 host it resolved to
  `2026-10-10T03:44:51Z`, seven hours late, and the check silently skipped the window in between —
  it covered ~55 minutes of mtime, not the ~8 hours it was described as covering. The check now uses
  the explicit `Z` and carries a positive control: the gate's own report must be *found* by the
  threshold, or the threshold is wrong and an empty result below proves nothing.
* The binding is to recorded fact, not to memory: `report.json` names its `generated_at_utc`, the
  `acceptance_gate.log` records the real `cwd`, `argv`, `PATH`, `PYTHONPATH`, start and end, and the
  report carries the kickoff revisions (`project_head 3fa2d9e8…`, `px4_head d2da5c6a…`) and the
  observed dirty state.

Both checks are reproduced in `step12_after_decision_record/logs/verify_decision_record.log` §9. Had
either come back non-empty — any test or source file touched after the gate started — the affected
verification would have been re-run instead; nothing was, so no suite is re-run and no earlier result
is stretched to cover a version it did not measure.

**Where the three corrections above came from.** Once written, this decision record was put through an
independent adversarial audit of its own: four lenses (patch identity, compliance with the decision
text, gate evidence, scope containment), with every finding then handed to a separate refuter prompted
to kill it (`wf_e9cbc478-a9e` — a session-scoped run id, cited as a locator rather than as durable
evidence). Three findings survived and are fixed: the tz-naive `-newermt` above; a false "read-only,
touches nothing outside this directory" assurance in `verify_decision_record.sh`, which in fact writes
its stdout to `/tmp` and re-runs the fifth pair's recovery script, re-filing the very `reverse.patch`
under audit; and a dangling cross-reference in `migration_and_rollback.md` §10.3 pointing at a list of
separately-open items that appeared in no such place. Each is a correction to the record's own prose,
or to a check that was weaker than it claimed — none alters a measured fact. The patch digests, the
commitment binding, the capture's hash and the gate results are the same values they were before the
audit, and the re-run in `verify_decision_record.log` §7 now asserts the re-filing is byte-idempotent
rather than assuming it. A fourth, smaller item surfaced while cleaning up after that re-run: step 7
imports a module from the archived recovery directory, so it deposited a `__pycache__` there. That
cache has been removed and the script now exports `PYTHONDONTWRITEBYTECODE=1`, so a verification run
leaves no artifact in the archive whose integrity it was run to check. Two further findings were refuted and deliberately **not** acted on: the
pre-decision `run_acceptance_gate.sh` header and the fourth-pair README still say the log was
"escalated", which is exactly what they said before the decision existed, and retro-fitting a later
decision into an already-executed run artifact is the class of rewrite this archive exists to refuse.

It remains true that `accepted: true` here is the scripted acceptance gate only. It is not the
independent implementation review, it is not SITL, and it is not real-aircraft acceptance; none of those
is claimed.

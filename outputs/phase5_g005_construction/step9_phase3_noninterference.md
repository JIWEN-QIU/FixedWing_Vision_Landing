# Step 9 (second half): does the Phase 5 wheel-block differential alter any Phase 3 execution path?

**Question.** The production differential (a 36-line, two-hunk artifact) touches only the two
Phase-5-bound wheel cycles 8 and 9. Does that change alter any *Phase 3* execution path?

**Verdict: DOES NOT ALTER Phase 3.**
Neither the source trace nor the two-tree execution comparison produces a Phase-3-shaped cycle on
which the added arm at `FixedwingAttitudeControl.cpp:708` changes the wheel's heading decision.

**Residual risk: NO.** `_phase5_frame_refused` cannot be stale-true, and it cannot be set at all by
anything a Phase 3 session (`P5R_EN = 0`) can put on the topics. The arm is not dead in general —
the exact scenario that would light it is stated in §4.

Compliance: no SITL, no Gazebo, no live PX4/MAVLink. Nothing under `PX4-Autopilot/src/` or
`ros_ws/` was edited. One test-only file was added under `PX4-Autopilot/test/` because no existing
facility drives the required cycle (§2.3).

---

## 1. Source trace

All paths are under
`/home/raychill/FixedWing_Vision_Landing/PX4-Autopilot/src/modules/fw_att_control/`
unless stated otherwise. Line numbers are the live tree as built.

### 1.1 Every write to `_phase5_frame_refused`

Exhaustive (`grep -n _phase5_frame_refused`), two writes and one read:

| Location | Statement | Reachability |
|---|---|---|
| `FixedwingAttitudeControl.hpp:179` | `bool _phase5_frame_refused{false};` | default member initialiser — the only initialisation |
| `FixedwingAttitudeControl.cpp:319` | `_phase5_frame_refused = false;` | **unconditional**, first executable statement of `run_phase5_wheel_consumer()`, before every guard |
| `FixedwingAttitudeControl.cpp:405` | `_phase5_frame_refused = true;` | inside the `FRAME_PURPOSE_PHASE5_VISION` block, after the accept path falls through |
| `FixedwingAttitudeControl.cpp:708` | `if (_phase5_frame_refused) {` | the read, in `Run()` |

No constructor, destructor, `init()`, `settle_phase5_registration()`, `clear_phase5_owned_wheel()`,
`release_phase5_wheel()` or `task_spawn()` writes the flag. The destructor (`:63-78`) retires the
consumer and nulls `_phase5_registry` (`:71`, `:75`) but does not touch the flag.

### 1.2 Is `:405` reachable without a non-LEGACY `frame_purpose` **and** a non-zero `ownership_token`?

**No.** The full guard chain from the top of the wheel branch to `:405`, in order, each of which
must be passed:

| Step | Line | Condition to continue to `:405` |
|---|---|---|
| clear | `:319` | (unconditional) flag := false |
| registry | `:321-323` | `_phase5_registry != nullptr` |
| lease | `:332-337` | not (`_phase5_had_ownership && deadline != 0 && now >= deadline`) |
| status copy | `:341-343` | `_phase5_rollout_status_sub.copy(&status)` succeeded |
| **purpose/token** | **`:345-351`** | **`frame_purpose != FRAME_PURPOSE_LEGACY` AND `ownership_token != 0`** |
| freshness | `:357-359` | `hrt_elapsed_time(&status.timestamp) < kRunwayControlFreshnessUs` (1 s) |
| **purpose==VISION** | **`:374`** | `frame_purpose == FRAME_PURPOSE_PHASE5_VISION` |
| accept | `:378-397` | NOT (`frame_bound && consumeVision(token, now) == REGISTRY_OK`) |
| **set** | **`:405`** | `_phase5_frame_refused = true;` then `release_phase5_wheel(); return;` |

The guard at `:345` is the load-bearing one: **it is impossible to reach `:405` with
`frame_purpose == FRAME_PURPOSE_LEGACY` or with `ownership_token == 0`.** The CLEANUP purpose
(`:410-412`) returns without writing the flag. The `:345` guard is the Phase 3 gate.

**Which producer can put a non-LEGACY, non-zero-token status on the topic?** Only
`FixedWingModeManager::publish_phase5_rollout_status`:

- `FixedWingModeManager.cpp:3575` `phase5_rollout_status_s status{};` — value-initialised, so
  `frame_purpose == 0 (LEGACY)` and `ownership_token == 0`.
- `FixedWingModeManager.cpp:3644` `const bool ledger_attached = _param_p5r_en.get() != 0;`
- `FixedWingModeManager.cpp:3646` `if (ledger_attached) {`
- `FixedWingModeManager.cpp:3649` `if (arbiter_owns_wheel) {`
- `FixedWingModeManager.cpp:3650-3651` `status.frame_purpose = …; status.ownership_token = …;`
- `FixedWingModeManager.cpp:3666` `_phase5_rollout_status_pub.publish(status);`

The purpose and the token are written **only inside `if (ledger_attached)`, i.e. only when
`P5R_EN != 0`**. `P5R_EN` is `PARAM_DEFINE_INT32(P5R_EN, 0)` (`fw_mode_manager_params.c:963`) and is
set by nothing in `ROMFS/`, `ros_ws/` or `scripts/` (verified by grep; the only references are in
`fw_mode_manager`). Therefore **every status a Phase 3 session can publish is LEGACY/0**, the `:345`
guard returns, and `:405` is unreachable. This is a source-level impossibility, not a measurement.

### 1.3 Other routes by which a `fixed_wing_runway_control` cycle could reach `:708`

- `:450` is the **only** definition of `FixedwingAttitudeControl::Run()` in the tree.
- `run_phase5_wheel_consumer()` has exactly **one** call site: `:671`, inside `Run()`.
- The flag is a **non-static data member** of the instance; it is not shared between instances.
- The only construction site is `task_spawn()` (`:765`), which `new`s one object per module
  instance. An "instance rebuild" therefore starts from `_phase5_frame_refused{false}` and then
  hits `:319` before any read.

### 1.4 The enclosing condition around `:655`, and which cycles reach it

`FixedwingAttitudeControl.cpp:477`:

```cpp
if (_att_sub.updated() || (hrt_elapsed_time(&_last_run) > 20_ms)) {
```

This is the enclosing condition for the whole attitude cycle (it closes at `:753`). The steering
wheel block begins at `:653-654` (`fixed_wing_runway_control_s runway_control{}; _fixed_wing_runway_control_sub.copy(&runway_control);`)
and is **not** inside the rates-enabled block at `:575 if (_vcontrol_mode.flag_control_rates_enabled)`
(that block closes at `:650`, before the wheel block). So:

- **Every** invocation of `Run()` that gets past the `should_exit()` check and `settle_phase5_registration()`
  (i.e. every scheduled ~20 ms cycle, and every cycle a fresh `vehicle_attitude` arrives) enters the
  `:477` block, and therefore calls `run_phase5_wheel_consumer()` at `:671` — which clears the flag
  at `:319` — and then evaluates the branch at `:673`/`:679`.
- `:708` is evaluated only on the sub-branch where `wheel_controller_enabled` (`:656-657`:
  `FW_W_EN && flag_control_auto_enabled && runway_control_recent && wheel_steering_enabled`) is true
  and `wheel_steering_neutral` is false.
- **Crucially: `:671` and `:708` are in the same `Run()` invocation, with no `return` between them.**
  So the value read at `:708` is always the value the same invocation wrote at `:319`/`:405`. There is
  no code path that reaches `:708` without first passing `:671`.

### 1.5 Single writer

`FixedwingAttitudeControl.cpp:46` constructs the `ScheduledWorkItem` on
`px4::wq_configurations::nav_and_controllers`; the mode manager is on the same queue
(`FixedWingModeManager.cpp:70`). The facility documents this as the confinement that replaces a lock
(`Phase5Rollout.h:462-470`, `Phase5Rollout.cpp:54-66`). The flag itself is a plain `bool` member, and
it is only ever touched from that one queue.

---

## 2. Execution evidence

### 2.0 Which commands were run, and their real cwd / argv / exit code

Runner: `/home/raychill/FixedWing_Vision_Landing/outputs/phase5_g005_construction/run_step9_probe.py`
(sha256 `12ebae09f755475dff9102db2cb11c55e2e475e4f672b7ea721876c0da0ea466`). It reuses the existing
builder `phase5_navigator_landing_binding_test.build_and_run_harness` and the existing stager
`phase5_phase3_differential_test.stage_pre_change_tree`. It monkey-patches `binding.subprocess.run`
to record every subprocess (real cwd, exact argv, real exit code).

Invocation (backgrounded; stdout/stderr captured):

```
cwd  = /home/raychill/FixedWing_Vision_Landing
argv = python3 outputs/phase5_g005_construction/run_step9_probe.py
exit = 0
stdout -> outputs/phase5_g005_construction/step9_logs/step9_runner_stdout.txt
stderr -> outputs/phase5_g005_construction/step9_logs/step9_runner_stderr.txt   (0 bytes)
```

Full machine-readable record of every subprocess it spawned:
`outputs/phase5_g005_construction/step9_logs/step9_commands.json` (312776 B, 36 records) and the
human-readable `step9_commands.txt` (279108 B). **All 36 records exited 0.** None of them is SITL,
Gazebo or a live PX4/MAVLink session; they are `px_generate_uorb_topic_files.py`,
`libevents/scripts/{combine,generate}.py`, `px_process_params.py`, `px_generate_params.py`, `gcc`,
`g++`, and the four compiled host harness binaries.

The four build+run steps it performed (cwd and argv quoted from `step9_commands.json`):

| # | What | cwd (compile) | driver compiled | wall | exit |
|---|---|---|---|---|---|
| 1 | production driver, **current** tree | `…/PX4-Autopilot` | `…/PX4-Autopilot/test/phase5_g005_production_driver.cpp` | 24.8 s | 0 |
| 2 | production driver, **pre-change** tree | `…/PX4-Autopilot` | same driver, with `src/modules/fw_att_control` + `src/modules/fw_mode_manager` + `…/runway_takeoff` overridden from `/tmp/phase5_g005_step9_stage_1_m8y8wi/` | 26.5 s | 0 |
| 3 | probe, **current** tree | `…/PX4-Autopilot` | `…/PX4-Autopilot/test/phase5_g005_phase3_legacy_status_probe.cpp` | 26.6 s | 0 |
| 4 | probe, **pre-change** tree | `…/PX4-Autopilot` | same probe, staged overrides as #2 | 25.6 s | 0 |

The harness runs themselves (the "execution" half), quoted verbatim from the recording:

```
1) cwd=/home/raychill/FixedWing_Vision_Landing argv=/tmp/phase5_navigator_landing_binding_qthct89j/phase5_navigator_landing_binding exit=0
2) cwd=/home/raychill/FixedWing_Vision_Landing argv=/tmp/phase5_navigator_landing_binding_frf1j38i/phase5_navigator_landing_binding exit=0
3) cwd=/home/raychill/FixedWing_Vision_Landing argv=/tmp/phase5_navigator_landing_binding_zz0cntv4/phase5_navigator_landing_binding exit=0
4) cwd=/home/raychill/FixedWing_Vision_Landing argv=/tmp/phase5_navigator_landing_binding_sfxjsb5t/phase5_navigator_landing_binding exit=0
```

Staged pre-change tree content (live vs staged sha256, from `step9_summary.json`): 8 files staged,
7 differing from live —

| file | live | staged |
|---|---|---|
| `fw_att_control/FixedwingAttitudeControl.cpp` | `43858950…` | `b7e25e84…` |
| `fw_att_control/FixedwingAttitudeControl.hpp` | `a1fea251…` | `27b0cbe3…` |
| `fw_att_control/fw_wheel_controller.h` | `e6ef9af3…` | `9c382c96…` |
| `fw_mode_manager/FixedWingModeManager.cpp` | `3f8aad38…` | `a3a23032…` |
| `fw_mode_manager/FixedWingModeManager.hpp` | `7f1e18b8…` | `4d3ec4a2…` |
| `fw_mode_manager/runway_takeoff/Phase5Rollout.cpp` | `0aa54cb1…` | `c48a894d…` |
| `fw_mode_manager/runway_takeoff/Phase5Rollout.h` | `eba2d188…` | `e4a5444b…` |
| `fw_att_control/fw_wheel_controller.cpp` | `c70e9d8d…` | `c70e9d8d…` (unchanged) |

### 2.1 Production driver re-run — the reported differential reproduces

`phase5_g005_production_driver.cpp`, sha256 `36f21ba5477d5e2881c33b55f6c82c76742125b44b266bb89d8ff977da4011d4`.

- current exit = 0, pre-change exit = 0
- stdout diff = **36 lines**, in exactly two hunks, at wheel cycles 8 and 9
  (`step9_logs/step9_prod_diff.txt`)
- the Phase-3-shaped manager battery `mgr_p5r_off` (`p5r_en=0`, 226 lines in each tree) is
  **identical** across the two trees: `phase3_shaped_manager_battery_identical = True`
- wheel-trace keys compared: 28 identical, **differing = `(VALUE, 8)` and `(VALUE, 9)` only**

This run is an independent re-execution, not a re-reading of the earlier artifact. It was launched by
`run_step9_probe.py` (which calls `build_and_run_harness` directly); it did **not** invoke
`run_production_driver.py`. The results nevertheless reproduce that earlier step's frozen artifacts
**byte for byte**:

```
33178048a3bc970db0015ec5c084f0dccedfe61ed4c2fb86ca4626b126df359d  production_driver_diff.txt
33178048a3bc970db0015ec5c084f0dccedfe61ed4c2fb86ca4626b126df359d  step9_logs/step9_prod_diff.txt
ae0e4ea214feaa151ad008701c4305bd5b2781a695e47a5bb7832214660d33fe  production_driver_current.log
ae0e4ea214feaa151ad008701c4305bd5b2781a695e47a5bb7832214660d33fe  step9_logs/step9_prod_current.log
c140aff763ba7335ee383615604a1da7868175969c606f0bb4b4cae911894adb  production_driver_prechange.log
c140aff763ba7335ee383615604a1da7868175969c606f0bb4b4cae911894adb  step9_logs/step9_prod_prechange.log
```

(`cmp` reports the two diffs identical; the two current logs and the two pre-change logs hash equal
pairwise. The pre-existing artifacts at `outputs/phase5_g005_construction/` were left untouched.)

The raw differential, verbatim (both hunks):

```
--- current
+++ prechange
@@ -557,11 +557,11 @@
 VALUE wheel 8 groundspeed 40400000
 VALUE wheel 8 frame_heading_rad 3e800000
 VALUE wheel 8 frame_nudging_rate 00000000
-VALUE wheel 8 steering_wheel_yaw_setpoint 3f333332
-VALUE wheel 8 wheel_ctrl_last_output bd4d9e84
-VALUE wheel 8 wheel_ctrl_integrator b951b718
-VALUE wheel 8 wheel_ctrl_body_rate_setpoint 00000000
-VALUE wheel 8 normalized_wheel_setpoint bd4d9e84
+VALUE wheel 8 steering_wheel_yaw_setpoint 3e800000
+VALUE wheel 8 wheel_ctrl_last_output bed5e579
+VALUE wheel 8 wheel_ctrl_integrator baa37902
+VALUE wheel 8 wheel_ctrl_body_rate_setpoint bf060a92
+VALUE wheel 8 normalized_wheel_setpoint bed5e579
 REPORT wheel 8 published=1 purpose=0 result=0 instance=0 owner=0
 EVENTS wheel 8
 WCYCLE wheel 9 enabled=1 neutral=0 wheel_published=1
@@ -569,11 +569,11 @@
 VALUE wheel 9 groundspeed 40400000
 VALUE wheel 9 frame_heading_rad 3e800000
 VALUE wheel 9 frame_nudging_rate 00000000
-VALUE wheel 9 steering_wheel_yaw_setpoint 3f4ccccd
-VALUE wheel 9 wheel_ctrl_last_output bd4e703b
-VALUE wheel 9 wheel_ctrl_integrator b9d1b718
-VALUE wheel 9 wheel_ctrl_body_rate_setpoint 00000000
-VALUE wheel 9 normalized_wheel_setpoint bd4e703b
+VALUE wheel 9 steering_wheel_yaw_setpoint 3e800000
+VALUE wheel 9 wheel_ctrl_last_output bed688f2
+VALUE wheel 9 wheel_ctrl_integrator bb237902
+VALUE wheel 9 wheel_ctrl_body_rate_setpoint bf060a92
+VALUE wheel 9 normalized_wheel_setpoint bed688f2
 REPORT wheel 9 published=1 purpose=0 result=0 instance=0 owner=0
 EVENTS wheel 9
 ENTRY FixedwingAttitudeControl::Run calls=10 wheel_branch_frames=7
```

Wheels 0-7 are **byte-identical** between the trees, and so are all `WCYCLE` and `REPORT` lines of
wheels 8 and 9 — only the `VALUE` traces of cycles 8 and 9 differ, which is exactly where the
arbitration is bound (`VALUE 8 steering_wheel_yaw_setpoint 3f333332` = vehicle yaw, i.e. the arm
taken; the pre-change tree reads `3e800000` = frame heading).

### 2.2 Why that is not sufficient on its own — and why the probe was required

The production driver's wheels 0-7 are Phase-3-*shaped* in every respect except one: they
**withdraw** the `phase5_rollout_status` topic (they never publish one), so they return at the
*missing-status* guard `:341-343` and never reach the purpose guard `:345` at all. A real Phase 3
session does not look like that: the manager publishes the topic on every auto-position cycle
(`FixedWingModeManager.cpp:3666`), and with `P5R_EN` off it publishes **LEGACY/0 on every one of
them** (`:3646-3651`). So the actual Phase 3 shape that reaches the wheel block is "a fresh
LEGACY/token-0 status is present", i.e. the guard at `:345` — which no existing artifact drives.

Searched for an existing facility that does:

| Candidate | Why it does not settle it |
|---|---|
| `phase5_g005_production_driver.cpp` (+ its runner `phase5_g005_production_test.py`) | wheels 0-7 withdraw the topic (see above); wheels 8-9 are VISION-bound. `phase5_g005_production_test.py` only checks the scenario list and that each scenario passes; it adds no coverage |
| `phase5_navigator_landing_binding_test.py` (55 `def test_`s) | never supplies `full_chain_ports`; the `FixedwingAttitudeControl` scenario is not driven from it |
| `src/modules/fw_att_control/Phase5G005LifecycleTest.cpp` | 6 TESTs; drives the real module through the real queued `Run()`, but its only status publishers are `publish_vision_frame` (`:298-312`, `FRAME_PURPOSE_PHASE5_VISION`) and `publish_cleanup_frame` (`:314-327`, `FRAME_PURPOSE_PHASE5_CLEANUP`) — it never publishes a LEGACY status through the wheel block. `:601 old_topic_read_before_new_instance_registration` is the stale-topic scenario, read not driven through `:708` |
| `phase5_phase3_differential_test.py` + `phase5_phase3_wheel_differential_harness.cpp` | the wheel differential is a `.cpp` harness (no separate `_test.py` exists); its own header (`:10-19`) says it mirrors the three branches and drives `WheelController`, because `FixedwingAttitudeControl.cpp` needs uORB/`ModuleParams`. It contains no `phase5_rollout_status` at all, so it never reaches the purpose guard |
| `phase5_landing_full_chain_test.py` (drives `phase5_navigator_landing_binding_harness.cpp` with `-DPHASE5_FULL_CHAIN_CODEC`) | `fullChainWheelCycle` (`harness:5487`) does run `g_wheel->Run()`, but the harness **never publishes** `phase5_rollout_status` — it only reads it (`:5340`, `:5470`). The consumer therefore returns at the missing-status guard `:341-343` and never reaches `:345` |

No existing artifact drives a `FRAME_PURPOSE_LEGACY`-and-token-0 cycle through `:708`. Hence:

### 2.3 The one test-only addition

`/home/raychill/FixedWing_Vision_Landing/PX4-Autopilot/test/phase5_g005_phase3_legacy_status_probe.cpp`
(366 lines) — **sha256 `b67b63e2fc11de8ec1fbe9ba3df03be1df96316a1c26077b7cea44defb785239`**.
Nothing imports it; nothing under `src/` or `ros_ws/` references it. It includes the
navigator-landing-binding harness TU with its `main` renamed, so both trees are driven by the same
scaffold. It never names `_phase5_frame_refused` (that member does not exist in the pre-change
header — hence the probe must be compilable against both trees).

It drives a real `FRAME_PURPOSE_LEGACY`/token-0 status through the real wheel block and makes the
arm observable without reading the flag: the arm is the only route by which the cached heading
becomes the **vehicle's** yaw while a finite `wheel_steering_heading_rad` is handed over. Every cycle
is driven at a vehicle yaw that differs from the frame heading, and the probe prints yaw, frame
heading and `_steering_wheel_yaw_setpoint` side by side in **hex bit patterns** so two builds compare
exactly. It has three sections: `p3` (Phase-3-shaped cycles, must be identical), `p5ctl` (positive
controls for the two routes that do reach the arm, plus a stale negative control — must differ), and
`stale` (arm-taken cycles immediately followed by LEGACY and no-status cycles, to catch a stale flag).

### 2.4 Probe results

`step9_probe_diff.txt` contains **exactly one hunk, `@@ -66,89 +66,89 @@`**. Line 1 of the probe log is
the `PROBE` header and lines 2-65 are the `p3` section (8 cycles × 8 lines). So **the entire `p3`
section is byte-identical between the current and the pre-change tree** — not just the setpoints, but
the controller integrator, last output, body-rate setpoint and published wheel output too (the `p3`
section precedes every arm-taken cycle, so no state diverges upstream of it).

Per-cycle heading decision in the `p3` section (current tree; identical to pre-change):

```
    p3      0 yaw=3dcccccd heading=7fc00000 setpoint=7fc00000 arm_taken=None   (neutral: reset branch)
    p3      1 yaw=3e4ccccd heading=3e800000 setpoint=3e800000 arm_taken=False  (LEGACY/token-0)
    p3      2 yaw=3e99999a heading=3e800000 setpoint=3e800000 arm_taken=False  (LEGACY/token-0)
    p3      3 yaw=3ecccccd heading=7fc00000 setpoint=3e800000 arm_taken=None   (LEGACY, NaN heading → cached 0.25)
    p3      4 yaw=3f000000 heading=3e800000 setpoint=3e800000 arm_taken=False  (VISION purpose, token 0)
    p3      5 yaw=3f19999a heading=3e800000 setpoint=3e800000 arm_taken=False  (CLEANUP purpose, token 0)
    p3      6 yaw=3f333333 heading=3e800000 setpoint=3e800000 arm_taken=False  (no status on topic)
    p3      7 yaw=3f4ccccd heading=3e800000 setpoint=3e800000 arm_taken=False  (LEGACY/token-0)
```

On every discriminating cycle the setpoint is `3e800000` — the frame heading, i.e. the Phase 3
alignment target — and never the vehicle yaw printed next to it. The arm is **not taken**. Cycle 3
has a non-finite heading, so the chain's *other* arms decide; the cached heading (0.25 = `3e800000`)
survives, which is the pre-change behaviour.

**Positive controls** (same probe, same build) show the arm *is* live and reachable, which is what
makes the `p3` equality a measurement rather than a comparison of a no-op build:

```
  section p5ctl  identical_across_trees=False
    p5ctl   8 yaw=3f666666 heading=3e800000 setpoint=3f666666 arm_taken=True   (bound, ledger-refused VISION frame)
    p5ctl   9 yaw=3f800000 heading=3e800000 setpoint=3f800000 arm_taken=True   (unbound VISION frame)
    p5ctl  10 yaw=3f8ccccd heading=3e800000 setpoint=3e800000 arm_taken=False  (stale: :357 returns first)
```

**Cross-cycle staleness probe** — an arm-taken cycle immediately followed by a LEGACY/token-0 cycle
and a no-status cycle; the followers read the frame heading (`3e800000`), not the vehicle yaw, so the
flag does not survive the cycle boundary:

```
  section stale  identical_across_trees=False
    stale  11 arm_taken=True    12 arm_taken=False    13 arm_taken=False
    stale  14 arm_taken=True    15 arm_taken=False    16 arm_taken=False
    stale  17 arm_taken=True    18 arm_taken=None (neutral branch → NaN)
```

(Cycle 17 is the 1-ULP case: yaw `3fe66666`, setpoint `3fe66667` — the arm writes
`euler_angles.psi()`, the yaw recovered through a quaternion. The discriminator compares the setpoint
against the *frame heading*, which is copied verbatim on the two original arms, so this is exact.)

Where the `p5ctl`/`stale` sections differ beyond the setpoint column (e.g. `last_output`,
`integrator` on cycles 10, 12, 13, 15, 16, 18), the cause is the accrued controller state from the
arm-taken cycles 8/9/11/14/17 in the same run — not the arm. Those cycles' **setpoints are identical
across the trees** (they appear as context lines in the diff). The `p3` section shows no such effect
at all, because it is upstream of every arm-taken cycle.

---

## 3. Verdict

**DOES NOT ALTER Phase 3.**

1. **Source**: `:405` is unreachable unless `frame_purpose != FRAME_PURPOSE_LEGACY` **and**
   `ownership_token != 0` (`:345`), the purpose is exactly `FRAME_PURPOSE_PHASE5_VISION` (`:374`),
   the status is fresher than 1 s (`:357`), and `frame_bound && consumeVision(...) == REGISTRY_OK`
   does **not** hold (`:378`). The only producer of such a status writes the purpose and token solely
   under `P5R_EN != 0`, whose default is 0 and which nothing in the repo sets. A Phase 3 session
   publishes LEGACY/0 on every cycle and returns at `:345`.
2. **Execution**: two full host-compiled builds of the same driver against the current and the
   pre-change trees produce **byte-identical** Phase-3-shaped output (the 226-line `mgr_p5r_off`
   battery, and all 28 wheel-trace keys except `VALUE 8`/`VALUE 9`), and a purpose-built probe shows
   the whole `p3` section (Phase-3-shaped `phase5_rollout_status` frames through the real `:708`)
   byte-identical across the trees, with the arm not taken on any of them, while positive controls in
   the same binary show the arm firing when it genuinely should.

---

## 4. Residual risk: could `_phase5_frame_refused` be stale-true in *any* Phase 3 scenario?

**No — not in any scenario a Phase 3 session can produce.** Reasons, each of which alone suffices:

1. **Per-invocation lifetime, not per-cycle.** `:319` is the first executable statement of
   `run_phase5_wheel_consumer()` and runs unconditionally; `:671` calls it; `:708` is in the *same*
   `Run()` invocation with no `return` between them (§1.4). The value read at `:708` is therefore
   always the value the same invocation produced. There is no cross-cycle carry — confirmed
   empirically by the `stale` section (arm-taken cycles 11/14/17 followed by non-arm cycles).
2. **Per-object.** The flag is a non-static data member (`hpp:179`). "An instance rebuild" produces a
   fresh object initialised `false`, and `:319` clears it before any read.
3. **Cannot be set by Phase 3 traffic.** Setting it requires purpose == `FRAME_PURPOSE_PHASE5_VISION`
   with a non-zero token (`:345`, `:374`), and the only publisher writes those solely under
   `P5R_EN != 0` (`FixedWingModeManager.cpp:3646-3651`). With `P5R_EN = 0` (the default, and the
   Phase 3 baseline) no such frame can appear, from any instance, on that topic.
4. **Single writer.** Both modules run on `wq:nav_and_controllers` (`FixedwingAttitudeControl.cpp:46`,
   `FixedWingModeManager.cpp:70`), which is the facility's stated confinement
   (`Phase5Rollout.h:462-470`).

**The precise boundary, stated honestly.** The arm is *not* dead in general. It fires on any cycle
whose status names `FRAME_PURPOSE_PHASE5_VISION` with a non-zero token, fresher than 1 s, that the
ledger refuses or that is not bound to this cycle's frame. In this codebase that requires
`P5R_EN = 1`, so it is not reachable in a Phase 3 session. Two adjacent configurations where it
*would* be reachable, both of which require `P5R_EN = 1` first:

- **A stale VISION frame left on the topic by a previous consumer instance.** Nothing withdraws the
  status topic when a consumer retires — this is the exact state probed by
  `Phase5G005LifecycleTest.cpp:601 old_topic_read_before_new_instance_registration`. If a Phase 5
  flight (`P5R_EN=1`) ran in the same process and the vehicle then switched to a Phase 3 alignment
  within the 1 s freshness bound, a leftover VISION status could light the arm for one cycle.
- **Another publisher on the same topic** putting a fresh VISION/0x… status there.

In both, `release_phase5_wheel()` is a no-op when this object holds no ownership
(`FixedwingAttitudeControl.cpp:174-176`: `if (!_phase5_had_ownership) return;`), so the sole effect
would be one cycle of the wheel holding the current yaw instead of the Phase 3 alignment heading —
and only with `P5R_EN = 1`, which is not a Phase 3 session.

---

## 5. Artifacts written

| Path | What |
|---|---|
| `outputs/phase5_g005_construction/step9_phase3_noninterference.md` | this document |
| `outputs/phase5_g005_construction/run_step9_probe.py` | the evidence-reproduction runner (sha256 `12ebae09f755475dff9102db2cb11c55e2e475e4f672b7ea721876c0da0ea466`) |
| `PX4-Autopilot/test/phase5_g005_phase3_legacy_status_probe.cpp` | the one test-only harness (sha256 `b67b63e2fc11de8ec1fbe9ba3df03be1df96316a1c26077b7cea44defb785239`) |
| `outputs/phase5_g005_construction/step9_logs/step9_summary.json` | machine-readable results |
| `outputs/phase5_g005_construction/step9_logs/step9_commands.json` / `.txt` | every subprocess: real cwd, exact argv, real exit code (36 records, all 0) |
| `outputs/phase5_g005_construction/step9_logs/step9_runner_stdout.txt` / `_stderr.txt` | runner stdout (ends `EXIT=0`) / stderr (empty) |
| `outputs/phase5_g005_construction/step9_logs/step9_prod_{current,prechange}.log` | the two production-driver runs (32989 B each) |
| `outputs/phase5_g005_construction/step9_logs/step9_prod_diff.txt` | the 36-line differential |
| `outputs/phase5_g005_construction/step9_logs/step9_probe_{current,prechange}.log` | the two probe runs (6315 B each) |
| `outputs/phase5_g005_construction/step9_logs/step9_probe_diff.txt` | single hunk `@@ -66,89 +66,89 @@` |
| `outputs/phase5_g005_construction/step9_logs/step9_*_build.log` | compiler logs (exit 0, warnings only) |
| `outputs/phase5_g005_construction/step9_logs/step9_note_reanalysis_pass.txt` | note explaining the 1-ULP discriminator correction |

`outputs/phase5_g005_construction/execution_record.md` was **not** written.

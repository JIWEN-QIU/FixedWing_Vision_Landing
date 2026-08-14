# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Goal

Use monocular vision to assist a fixed-wing aircraft in achieving runway heading alignment (heading only, not centerline) through low-speed ground steering **before** takeoff. Once aligned, hand off control to native PX4-Autopilot for autonomous takeoff and subsequent waypoint flight.

**Current status**: Low-speed ground heading alignment via vision is complete (Phase 3). Phase 4 (handoff/recovery) is in progress — native PX4 takeoff of the SDF model `phase3_steerable_plane`. Layered root causes already fixed: (1) `PWM_MAIN_FUNC10` unassigned, (2) front-steer sign reversal, (3) wheel-joint damping numerical explosion.

**Active tuning**: Ground-roll heading stability. `G3_ALIGN_THR` and `P3A_TOL` (see "Phase 3 tuning surface") are being swept live by the user — do not assume the current airframe values are final. See `docs/phase4_sdf_recovery_handoff_2026-07-30.md` for the full SDF iteration history, triad hashes, and simulation commands.

## Architecture

7 ROS Noetic packages form a pipeline:

```
Camera → runway_vision (YOLO) → runway_state_estimator → fixedwing_visual_guidance
→ px4_interface (custom MAVLink) → PX4 GroundAlignment state machine → THROTTLE_RAMP takeoff
```

Control philosophy is **fail-closed**: missing, stale, or high-risk inputs produce no output.

## Build

```bash
# ROS workspace
cd ros_ws && catkin_make          # full build
cd ros_ws && catkin_make --pkg <pkg>  # single package

# PX4 SITL
cd PX4-Autopilot && make px4_sitl_mavlink-dev
```

## Test

```bash
# ROS Python tests (nosetests via catkin)
cd ros_ws && catkin_make run_tests

# PX4 ground alignment tests (asserts the airframe 22000 param block)
cd PX4-Autopilot && python3 test/phase3_ground_alignment_state_test.py -v

# Standalone contract suites (no ROS runtime needed)
cd PX4-Autopilot && python3 -m unittest discover scripts/tests
cd PX4-Autopilot && python3 -m unittest discover tests
```

Note: `PX4-Autopilot/test/phase3_ground_alignment_state_test.py` asserts *current* airframe/SDF values (G3_ALIGN_THR, P3A_TOL, input_scaling, max_contacts). When you change those, update the assertions in the same change — some assertions have historically lagged the SDF and fail until synced.

## Key directories

| Dir | Purpose |
|-----|---------|
| `ros_ws/src/bringup/` | Launch files and orchestration scripts |
| `ros_ws/src/runway_vision/` | YOLO vision inference, model bundle at `models/fixed_wing_vm_bundle/` |
| `ros_ws/src/runway_state_estimator/` | `RunwayState` contract: freshness, stability, validity, edge risk |
| `ros_ws/src/fixedwing_visual_guidance/` | `GuidanceCommand` contract and heading controller |
| `ros_ws/src/px4_interface/` | ROS-to-MAVLink bridge, semantic adapter, custom MAVLink messages |
| `ros_ws/src/fixedwing_sim/` | Gazebo world, steerable plane SDF model, ground motion assist |
| `PX4-Autopilot/` | Forked PX4 submodule with custom `GroundAlignment` state machine, Phase 4 bearing latch |
| `configs/` | Phase 1 baseline manifest (hashes, parameters, topic contracts) |
| `docs/` | Phase design docs, handoff records, acceptance criteria |
| `scripts/` | Automation (native takeoff), evidence recorders, baseline helpers |
| `scripts/native_sdf_recovery/` | Phase 4 native-takeoff conductor package (contracts, monitor, observer, live MAVLink) |
| `scripts/fixtures/` | Reviewed immutables: `native_takeoff_automation_1` mission/manifest, evidence & monitor budgets, sealed contact fixture |

## SDF model lifecycle (read this before touching the model)

The active model is a **single source set** — all invocation paths (native automation, Phase 3 baseline, direct `make px4_sitl gazebo-classic_phase3_steerable_plane`) resolve to the same directory:
`PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/phase3_steerable_plane/`

Three files form the **triad** and must stay in sync:
- `phase3_steerable_plane.sdf.jinja` — **the only legal edit entry**
- `phase3_steerable_plane.sdf` — generated, do NOT edit by hand
- `phase3_steerable_plane.sdf.last_generated` — generated fingerprint

Both build trees (`px4_sitl_default`, `px4_sitl_mavlink-dev`) run `jinja_gen.py` as a ninja CUSTOM_COMMAND that **regenerates `.sdf` + `.last_generated` in place from `.jinja` on every `make`** (with overwrite protection if `.sdf` ≠ `.last_generated`). Consequence: a hand-edited `.sdf` is silently overwritten by the next build, and any `make` can shift the on-disk triad.

The native takeoff automation hard-gates the on-disk triad: `run-kind=project` requires `--triad-sha256` to equal the current combined hash, else `ContractViolation("frozen SDF triad identity mismatch")`. Compute the current combined hash from the repo root:

```bash
cd PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/phase3_steerable_plane
python3 -c "import hashlib; h=[hashlib.sha256(open(f,'rb').read()).hexdigest() for f in ('phase3_steerable_plane.sdf.jinja','phase3_steerable_plane.sdf','phase3_steerable_plane.sdf.last_generated')]; print(hashlib.sha256(('\n'.join(h)+'\n').encode()).hexdigest())"
```

A separate **frozen** triad (`_FROZEN_TRIAD` in `scripts/native_sdf_recovery_run.py`) identifies the exact model used by earlier frozen runs; it is distinct from whatever is on disk and is used to prove those runs did not drift.

## Phase 4 native takeoff automation

The operational live runner is `scripts/native_sdf_recovery_run.py`. Its **default is an offline dry-run**; `--execute-live` is the sole live path and requires `--triad-sha256` (current-disk combined hash above), `--launch-cwd`, `--px4-command`, plus fixture/evidence/monitor/observer arguments. It uses `PX4_SYS_AUTOSTART=1030` (`gazebo-classic_plane`, Phase 3 alignment disabled) and the versioned fixture `native_takeoff_automation_1` from `scripts/fixtures/`. The automation runbook is `docs/SIMULATION_RUNBOOK_AUTO.md`; the manual (Phase 3) runbook is `SIMULATION_RUNBOOK.md`.

Passive evidence recorders live at the repo root: `native_sdf_recovery_gazebo_contacts.py` (contact force/depth), `native_sdf_recovery_ros_recorder.py` (link states → `gazebo_trace.jsonl`), `native_sdf_recovery_gazebo_applied.py` (front_steer applied force, channel 9), `native_sdf_recovery_gazebo_wrench.py`. Results are the evidence bundle: ULog + Gazebo trace + applied/contact JSONL + clock mapping. Missing identity, clock mapping, stop reason, or either source is a hard stop.

Known finding: during native takeoff the PX4 wheel command (`landing_gear_wheel` setpoint reaches ±0.7+) never reaches the front_steer joint (`actuator_outputs.output[9]` stays neutral, applied channel-9 target stays 0). The tumble is aerodynamic/physics instability at liftoff, not steering authority — `input_scaling`/`FW_WR_P` do not explain it.

## Phase 3 tuning surface

Phase 3 alignment is opt-in **only** on airframe `22000_gazebo-classic_phase3_steerable_plane` (`PX4-Autopilot/ROMFS/px4fmu_common/init.d-posix/airframes/`). Both `param set-default` (line ~13-19) and `param set` (line ~23-31) must be kept in sync — the mode manager caches the `set` values before evaluating the native TAKEOFF setpoint.

| Param | Meaning | Module default (`fw_mode_manager_params.c`) |
|-------|---------|--------|
| `G3_ALIGN_THR` | Alignment-phase throttle fraction | `0.15f` |
| `P3A_TOL` | Alignment completion tolerance (degrees) | `5.0f` |
| `P3A_STB` | Heading stability window (s) | `0.5f` |
| `P3A_GSPD` | Max alignment ground speed (m/s) | `4.0f` |
| `G3_ALIGN_EN` | Enable Phase 3 gate | `0` (disabled globally) |
| `PWM_MAIN_FUNC10` | 440 = `Landing_Gear_Wheel` → Gazebo input_index 9 | — |

The `GroundAlignment` state machine consumes these (`FixedWingModeManager.cpp` converts P3A_TOL via `math::radians`). The vision-side 2.0° acquire/enter bands (`runway_clean_controller.py`) are steering hysteresis, **not** the completion tolerance — don't confuse them.

## SITL

`SIMULATION_RUNBOOK.md` (Chinese) is the authoritative manual runbook for reproducing SITL experiments.
QGC is a manual fixture only — upload Mission with TAKEOFF waypoint, arm, switch to Mission mode. No Offboard or RC override.

**Automated SITL** is available via `scripts/auto_sitl_test.py`. See `docs/SIMULATION_RUNBOOK_AUTO.md` for the automated runbook.
This script handles roscore, roslaunch, MAVLink mission upload, arm, mode switch, oracle, and evidence collection.

One SITL session at a time: PX4 SITL binds fixed ports (14540/14557, Gazebo/roscore 11311). A residual background session must be stopped before launching another.

## PX4 submodule

Fork at `git@github.com:JIWEN-QIU/PX4-Autopilot.git`. Project-specific additions:
- Custom airframe `22000_gazebo-classic_phase3_steerable_plane`
- `GroundAlignment` uORB state machine (`src/modules/ground_alignment/`)
- Custom MAVLink messages: `GROUND_ALIGNMENT_REQUEST`, `GROUND_ALIGNMENT_STATUS`
- Phase 4 bearing latch in `fw_mode_manager` (`src/modules/fw_mode_manager/`)
- `Phase3ExecutionTracePlugin` — read-only Gazebo diagnostic plugin

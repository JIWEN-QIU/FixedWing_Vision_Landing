# Phase 5 G003 — effective landing geometry

Child task 3 of the approved Phase 5 plan: *derive a coherent effective loiter, tangent exit,
approach, and nominal LAND target from the accepted session and the uploaded landing pattern.*

This document records what was derived, which native PX4 semantics the derivation is bound to, which
inputs it refuses to invent, and how all of that was tested. It is the design record for
`PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/LandingGeometry.{h,cpp}`.

## What the geometry is for

Phase 3 ends with the aircraft aligned on the runway and a handoff accepted: a position `P`, a
heading `psi`, and an armed-session identity. Phase 5's mission then has to fly an approach that
*reproduces that heading* and touch down on that runway, using native PX4 mission items —
`LOITER_TO_ALT` → tangent exit → `LAND`.

The obstacle is that the native sequence's geometry is not free. The loiter's tangent exit is
computed by PX4 from the orbit centre and the LAND point, so the approach course is a *consequence*
of where the operator's uploaded circle sits relative to where the aircraft happened to be. Getting
a course that matches the handoff yaw therefore means choosing the LAND target, and deriving the
orbit that puts the tangent exit where the approach must begin.

`LandingGeometry` is that derivation, and nothing else. It is a pure function from
(accepted session, uploaded pattern, declared runway, declared clearance, limits) to an effective
`C`, `T`, `F` plus the preserved uploaded values. It commands nothing.

## Files

| Path | Role |
|------|------|
| `PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/LandingGeometry.h` | The type, the `Reason` surface, the documented `Limits` |
| `PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/LandingGeometry.cpp` | The ordered check chain and the closed-form derivation |
| `PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/CMakeLists.txt` | Added to the `runway_takeoff` library |
| `PX4-Autopilot/test/phase5_landing_geometry_snapshot_harness.cpp` | Host harness, 78 observations |
| `PX4-Autopilot/test/phase5_landing_geometry_snapshot_test.py` | The Phase 5 module the verification gate discovers, 12 tests |
| `PX4-Autopilot/test/phase5_landing_geometry_native_conformance_harness.cpp` | Native conformance harness: runs the derived C/T/F through the firmware's own expressions |
| `PX4-Autopilot/test/phase5_landing_geometry_native_conformance_test.py` | The Phase 5 module that drives it, 20 tests, 9 native checks |
| `PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/Phase5MissionOverlay.h` | The mission-item injection boundary |
| `PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/Phase5MissionOverlay.cpp` | What is written, and what is refused |
| `PX4-Autopilot/test/phase5_mission_overlay_snapshot_harness.cpp` | Host harness for the overlay, 14 observations |
| `PX4-Autopilot/test/phase5_mission_overlay_snapshot_test.py` | The Phase 5 module that drives it, 10 tests |
| `PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/Phase5LandingPlan.h` | The runtime input adapter: the record mirror, the declaration surface, the plan, the refusal tokens |
| `PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/Phase5LandingPlan.cpp` | Builds the plan from the record, the uploaded items and the declarations; the ground-release predicate |
| `PX4-Autopilot/msg/Phase5LandingTarget.msg` | The operator-visible status: original and effective targets, movement flags, validity, refusal reason |
| `PX4-Autopilot/src/modules/navigator/mission.cpp` | The production call site: derives the plan, overlays the working items before setpoint conversion, publishes the status |
| `PX4-Autopilot/src/modules/navigator/mission.h` | The navigator's Phase 5 members |
| `PX4-Autopilot/src/modules/fw_mode_manager/FixedWingModeManager.cpp` | The ground-release inhibit and its operator alarm, consuming the status topic |
| `PX4-Autopilot/test/phase5_navigator_landing_binding_harness.cpp` | Navigator-boundary integration harness: drives the real `Mission` state machine and, since round 2, the real `FixedWingModeManager` release branch; 1204 observations |
| `PX4-Autopilot/test/phase5_navigator_landing_binding_test.py` | The Phase 5 module that drives it, 40 tests |

Applying the derived `C`, `T` and `F` through Navigator's effective mission-item and
position-setpoint path is **part of this goal**, not a later one. An earlier revision of this
document claimed otherwise; that claim was wrong and has been removed. It originated in a
summarisation artefact of the execution session and appears in neither delivered envelope — the
approved overlay states the injection step directly ("Apply the accepted C, T, and F through
Navigator's effective mission-item and position-setpoint path so mission progression and fixed-wing
landing guidance use the same geometry"). The Phase 5 G003 review then recorded the missing
production caller as the blocking finding.

**Status of that step: delivered.** See the G003-1 section of
"Rework 2026-09-29 — the review findings" below.

## The construction

All of it in one local **North-East** frame, metres, matching PX4's `x = north`, `y = east`:

```
d = (d_N, d_E) = (cos psi, sin psi)      unit approach direction
t = (P - A) . d                          along-track distance of the pre-Arm point behind the handoff
F = P - t * d                            nominal LAND target: perpendicular projection of A
T = F - L * d                            approach entrance, which must be the loiter tangent exit
n = (-d_E, d_N)                          d rotated +90 deg in bearing, right of the approach
C = T + s * R * n                        loiter centre, s = +1 clockwise, -1 counter-clockwise
```

with `A` the pre-Arm capture and `P` the handoff capture, both from the accepted
`LandingSession` record (G002), each carrying its own estimator frame.

Three properties follow and are asserted rather than assumed:

* `F` is the foot of the perpendicular from `A` onto the line through `P` along `d`, so the aircraft
  crosses `F` having already overflown the projection of its own pre-Arm position. That is what makes
  `F` a *nominal* LAND target rather than a guess — and it is explicitly **not** a claim of physical
  first-contact accuracy, which this goal does not make and cannot test without flight.
* `|C - F|^2 = L^2 + R^2`, matching the navigator's `landing_approach_distance = sqrtf(d^2 - R^2)`
  in `MissionFeasibility/FeasibilityChecker.cpp`.
* `T` lies on the orbit: `|C - T| = R`, and `(T - C) . (F - T) = 0` — the approach is tangent to the
  circle at the tangent exit.

### Which direction is which

The sign convention `s = +1` for clockwise is not a choice made here; it is the only pairing that
reproduces the tangent point PX4 itself computes. `MissionBlock::is_mission_item_reached_or_completed()`
places the exit at `bearing(C -> F) + acos(R / |C-F|)` for a counter-clockwise orbit and *minus* that
angle for a clockwise one, at distance `R` from `C`. The uploaded radius carries the direction: MAVLink
`LOITER_TO_ALT` param2 is positive for clockwise and negative for counter-clockwise, and
`mission_block.cpp` reads it as `loiter_direction_counter_clockwise = item.loiter_radius < 0`.

`nativeTangentPoint()` in the header is that native formula, re-run on every successful derivation so
the closed form is checked against the thing PX4 actually flies rather than asserted to match it.

## Two uploaded flags the derivation requires

Both were found by reading `mission_block.cpp`, and both are **rejections** rather than silent
repairs, because either one absent means the derived tangent is not the exit the aircraft flies:

* **`loiter_exit_xtrack`** (MAVLink param4 > 0) is the branch guard around the whole tangent rewrite.
  Without it `curr_sp` keeps the orbit *centre* as the setpoint preceding `LAND`, `T` is never used,
  and the approach is flown from the wrong place entirely.
* **`force_heading`** (MAVLink param1 > 0). `enforce_exit_course` in the same function is guarded by
  `_mission_item.force_heading || nav_cmd == NAV_CMD_WAYPOINT`. A `LOITER_TO_ALT` is not a
  `WAYPOINT`, so without `force_heading` the vehicle leaves the orbit the moment the altitude is
  reached — at whatever phase of the circle it happens to be at — and only then turns toward `T`.
  The exit is phase-arbitrary and the derived tangent no longer describes the flown path.

Both are modelled in `UploadedPattern` and rejected by
`REASON_LOITER_EXIT_XTRACK_DISABLED` / `REASON_FORCE_HEADING_DISABLED`.

## The approach length is derived, never chosen

`L` comes from the **preserved** uploaded altitudes and PX4's own glide-slope bound:

```
H = loiter_altitude - land_altitude          preserved, not adjusted
L = H / tan(radians(FW_LND_ANG - margin))    margin = Limits::glide_slope_margin_deg >= 0
```

PX4's fixed-wing landing path is the line from `pos_sp_triplet.previous` (= `T`) to the LAND point
(= `F`), so the slope actually flown is `H / L`. `FixedWingModeManager::initializeAutoLanding()`
*silently shortens* the approach when `H / L > tan(FW_LND_ANG)`, which would drag the approach
entrance away from `T` and break the tangent alignment. Deriving `L` from a bound backed off by
`margin` guarantees `L * tan(FW_LND_ANG) >= H`, so PX4 never shortens.

The navigator's upload-time gate allows the looser `tan(FW_LND_ANG + 0.1 deg)`; the tighter
mode-manager bound is used because it is the one that clamps at runtime. The suite asserts
`glide_slope_margin_deg >= 0.1`, i.e. the derivation is never looser than the upload gate.

`FW_LND_ANG` is a **parameter, not a default**: `Limits::fw_lnd_ang_deg` is `NAN` out of the box and
the caller must supply the live value, which is then validated against the parameter's own documented
range (1.0 to 45.0 deg, `fw_mode_manager_params.c`). A stale or wrong value there would silently
disagree with the airframe.

## Inputs the derivation refuses to invent

Two inputs are required and have **no** default, because nothing in this repository can supply them
honestly:

* **The runway rectangle** (`Runway`: anchor, true heading, length, width, both margins, required
  rollout). There is no machine-readable rectangular runway definition anywhere in the repository.
  The Gazebo world's runway is visual-only geometry — no collision, no georeference — so deriving a
  rectangle from it would be fabrication. Absent or partial geometry is
  `REASON_RUNWAY_GEOMETRY_ABSENT`, never a default.
* **Terrain and obstacle clearance** (`Clearance`: highest point under the corridor, excluded
  touchdown zone, required clearance). The repository holds no terrain data. A single declared high
  point is used rather than a profile; an obstacle is simply a high point under the corridor and is
  covered by the same number. Absent is `REASON_CLEARANCE_ABSENT`.

Everything else is checked against the rectangle: `A`, `P` and `F` must all be inside it with both
margins applied, the handoff heading must be parallel to the length axis within
`runway_heading_tolerance_rad` (5 deg, either sense — the reciprocal approach is accepted), and the
runway remaining beyond `F` must cover the declared rollout need.

## Rejection surface

The derivation is fail-closed. `derive()` runs an ordered check chain; the **first** failed check
sets `Result::reason` and returns. On rejection `valid` is false, every geometric output is `NaN`,
every index is `-1`, and every preserved flag is false — so a caller that ignores `valid` cannot
inject a target. That is asserted directly: the harness counts every rejection it exercises and
requires that exactly none of them published geometry.

34 reasons, each with a stable snake_case token (`reasonToken`) and a distinct operator-readable
sentence (`reasonText`):

| Group | Reasons |
|-------|---------|
| Session, input and frame validity | `session_invalid`, `pre_arm_capture_invalid`, `handoff_capture_invalid`, `origin_mismatch`, `non_finite_input`, `heading_invalid`, `input_stale` |
| Projection of `A` onto the reverse heading | `projection_not_backward`, `projection_too_short` |
| Uploaded landing pattern | `pattern_absent`, `mission_index_invalid`, `predecessor_unsupported`, `loiter_exit_xtrack_disabled`, `force_heading_disabled`, `loiter_radius_invalid`, `approach_altitude_invalid`, `glide_slope_invalid`, `approach_distance_unavailable`, `tangent_degenerate`, `exit_course_unreachable` |
| Runway rectangle and rollout | `runway_geometry_absent`, `runway_geometry_invalid`, `runway_margin_invalid`, `runway_heading_incompatible`, `pre_arm_outside_runway`, `handoff_outside_runway`, `land_target_outside_runway`, `insufficient_rollout_distance` |
| Terrain and obstacle clearance | `clearance_absent`, `clearance_invalid`, `clearance_violated` |
| Self-checks | `course_mismatch`, `tangent_inconsistent` |

## Tolerances and margins

Every number below is a documented engineering choice in `Limits`, exercised by the test suite. None
is an uploaded value, and none is ever used to relax a bound PX4 itself enforces.

| Field | Value | Why this value |
|-------|-------|----------------|
| `minimum_separation_m` | 1.0 m | `t` must be a real projection, not a coincidence at `P`. Precedent: the Phase 4 fixture manifest's `minimum_horizontal_separation_m` |
| `course_tolerance_rad` | 1.0e-5 | Residual of the WGS84 round trip after removing meridian convergence, measured over a 24-heading mid-latitude sweep: **1.72e-8 rad** at `L = 1270.6 m` and **6.56e-7 rad** at `L = 9910.8 m`, i.e. ~1.8th power of `L`. 1e-5 is that with an order of headroom at the accepted maximum and three orders at a typical approach, and is ~1/3500 of the vision controller's 2 deg acquire/enter band. Reproduce with `outputs/phase5_g003_evidence/course_residual_scaling_probe.cpp` |
| `frame_consistency_tolerance_m` | 1.0e-2 | A capture's local pair and WGS84 pair must describe one point under its own origin. A mismatched frame shows up as metres; this is a frame check, not a precision check |
| `glide_slope_margin_deg` | 0.5 | Keeps `H/L` strictly inside `tan(FW_LND_ANG)` so float rounding cannot tip PX4's strict `>` and trigger its silent shortening. The navigator's own upload gate uses an equivalent `+0.1` |
| `exit_course_radius_factor` | 1.05 | Pinned to the literal in `navigator/mission_block.cpp`, which skips the exit-course check at or below it |
| `runway_heading_tolerance_rad` | 5 deg | The operator's stated assumption is that the handoff heading is approximately parallel to the runway; this is how approximately |
| `maximum_approach_length_m` | 10000 m | `T` further back than this has nowhere to go; this is how "insufficient approach distance" is decided |
| `input_ttl_us` | 1 s | The handoff capture must be fresh when the derivation runs, matching the freshness discipline of the Phase 3 pipeline |

### Meridian convergence is corrected, at the tangent point

The local frame is azimuthal equidistant about the estimator origin, so its grid north equals true
north only on the origin meridian. Away from it the grid is rotated by roughly
`delta-longitude * sin(latitude)`. A course that is exactly `psi` in the grid is therefore off `psi`
in true heading by that much, and it is a property of the *projection*, not a geometry error, so it
is removed before the course is compared with the handoff yaw.

It is evaluated **at the tangent point**, because that is where the bearing is measured. That
correction was arrived at by measurement, not assumption: a first implementation corrected at the
landing target and was rejected on 22 of 24 headings. The harness check
`criterion1_convergence_is_reported_and_explains_raw_course` now pins the reason at every run — it
recomputes the raw bearing residual both ways and requires the tangent-point form to explain it to
within 1e-6 rad while the landing-target form is more than 100x worse. The two differ by the
convergence across the approach, which is exactly the quantity being corrected.

## Verification

`scripts/verify_phase5.py`, run from the repository root, unmodified:

```
cwd:      /home/raychill/FixedWing_Vision_Landing
argv:     python3 scripts/verify_phase5.py --evidence-dir outputs/phase5_g003_evidence/gate
started:  2026-09-29T16:15:11Z
finished: 2026-09-29T16:15:36Z
EXIT=0
```

Retained evidence: `outputs/phase5_g003_evidence/invocation.txt` (cwd, argv, interpreter and
compiler versions, `HEAD`, gate script sha256 `c3b3597942463dd7e7cceb8bc16d1182c4bde272ef8eb2356330107cab4e82d1`),
`outputs/phase5_g003_evidence/verify_phase5.exit`, `outputs/phase5_g003_evidence/verify_phase5.stdout`,
`outputs/phase5_g003_evidence/harness.stdout.txt` (the host harness built and run directly, so the
observation count is readable without re-deriving it from the suite),
`outputs/phase5_g003_evidence/course_residual_scaling_probe.{cpp,stdout.txt}` (the measurement behind
`course_tolerance_rad`), `outputs/phase5_g003_evidence/mutation_probe.stdout.txt` (the four mutation
controls, raw), and the full gate bundle under `outputs/phase5_g003_evidence/gate/` (`report.json`
sha256 `01ee650672484f0295d334e504b1443945225f8093e251a4609af13fbffc51b9`, generated
`2026-09-29T16:15:11Z`).

This run is a re-run: the first gate run (`report.json` sha256 `3cfba2bf…`) was taken before the
`course_tolerance_rad` comment in `LandingGeometry.h` was corrected to the figures the retained
probe actually measures. Since a gate report must correspond to the tree as delivered, the gate was
re-run after that edit rather than reported against the earlier revision. The second run reproduces
the first exactly — same entrypoints, same counts, same classifications — so the correction changed
documentation only.

`aggregate_acceptance.accepted` is **true** with **no** reasons, and the continuing-waiver
fingerprint `matches: true` (Gazebo submodule revision, Phase 3 SDF triad and state-test hashes all
unchanged):

| Entrypoint | Exit | Ran | Fail/Err | Classification |
|------------|------|-----|----------|----------------|
| `px4_phase3_ground_alignment_state` | 1 | 27 | 3 / 0 | `waived_baseline` — the three approved Phase 3 cases, each still visible by id |
| `px4_phase3_ground_alignment_protocol` | 0 | 4 | 0 / 0 | passed |
| `ros_runway_state_estimator` | 0 | 18 | 0 / 0 | passed |
| `ros_fixedwing_visual_guidance` | 0 | 20 | 0 / 0 | passed |
| `ros_px4_interface` | 0 | 27 | 0 / 0 | passed |
| `ros_runway_vision` | 0 | 7 | 0 / 0 | passed |
| `ros_bringup` | 0 | 14 | 0 / 0 | passed |
| `repo_tests` | 0 | 155 | 0 / 0 | passed |
| `repo_scripts_tests` | 0 | 187 | 0 / 0 | passed |
| `phase5_00_phase5_landing_geometry_snapshot_test` | 0 | 12 | 0 / 0 | passed, driver-corroborated |
| `phase5_01_phase5_session_record_snapshot_test` | 0 | 16 | 0 / 0 | passed, driver-corroborated |

This table is the gate as it stood at this revision. The rework below added three Phase 5 modules and
moved the two above into a five-module set; the gate was re-run for it, and that run's table — the one
the delivered tree is verified against — is in the G003-1 section.

The new module is discovered by the `phase5_named_test_module` rule at
`PX4-Autopilot/test/phase5_landing_geometry_snapshot_test.py`, with `cwd` recorded as the repository
root and `argv` the gate's own driver invocation. Its driver result
(`loaded=12, tests_run=12, failures=0, errors=0, skipped=0, success=true`) agrees with the printed
unittest summary — the gate requires both, so neither a truncated suite nor a module that terminates
during collection can read as a pass. The module contains no simulator launch and its path matches
no SITL hazard marker.

The host harness behind it reports `SUMMARY checks=78 failures=0`: 78 observations, and 47 exercised
rejections of which every one is required to have published no geometry
(`examined=47 leaked=0`, asserted by the harness itself).

The G002 module is unaffected and still passes with its 16 tests.

## Adversarial controls

A test that cannot fail is not evidence, so the production source was mutated four times and the
suite re-run each time. Each mutation was reverted and the tree verified byte-identical before the
next case. Raw output: `outputs/phase5_g003_evidence/mutation_probe.stdout.txt`.

| Mutation | Injected defect | Caught by |
|----------|-----------------|-----------|
| A | `side = counter_clockwise ? 1.0 : -1.0` — orbit mirrored to the wrong side | 6 tests (5 fail, 1 error): harness observations and declared-coverage, the independent Python chain, the published-values guard, the direction mirror, the great-circle course recomputation |
| B | `exit_course_radius_factor{1.10}` in the header only — constant drifts from `mission_block.cpp` | `test_shared_native_constants_still_match_the_px4_sources_they_mirror` |
| C | `F = P + t*d` — land target projected *ahead* of the handoff instead of behind | 6 tests (5 fail, 1 error), the same set as A |
| D | `#include <cstdio>` added to the header — the type stops being host-executable | `test_geometry_header_is_executable_on_the_host_without_px4` |
| E | The `applyPhase5LandingOverlay(...)` call deleted from `Mission::setActiveMissionItems()` — the derivation runs but nothing it derives is ever injected, i.e. review finding G003-1 restored verbatim | 17 of 37 tests in `phase5_navigator_landing_binding_test`, listed below |

Mutation B is the one no behavioural test can catch: the harness uses the same mirrored constant on
both sides, so a drift in it changes the flown path relative to PX4 while leaving every observation
green. That is why it is pinned to `mission_block.cpp` textually rather than numerically.

Mutation E is the control for the blocker itself. It is not an exotic defect: it is the exact tree the
prior review rejected, re-created, so the question "would this suite have caught G003-1?" is answered
by running it rather than by asserting it. Raw output:
`outputs/phase5_g003_evidence/mutation_probe_rework.stdout.txt` (`Ran 37 tests`, `FAILED
(failures=17)`, exit 1); the mutated `mission.cpp` hashed
`130a9859b03a0330ff8b551d95fc8ca9586ed02fd453c996a267e4011f2c7fc5` against the delivered
`8a46b1934567d60279c5efb67431e328572f7897393bbccec5247fca21b9cd3c`. The `37` is test *methods* and
the `17` is failure *entries*: seven of the ten methods below run per orbit direction through
`subTest`, and unittest counts each direction as its own entry. The methods that fire:

| Failing test | What it refuses to accept without the caller |
|--------------|----------------------------------------------|
| `test_harness_exited_cleanly`, `test_every_binding_check_passed` | the harness's own verdict gate |
| `test_the_flown_loiter_centre_is_the_effective_one_not_the_uploaded_one` | the loiter setpoint |
| `test_the_native_reach_test_and_tangent_rewrite_advance_the_mission` | mission progression |
| `test_at_land_activation_previous_is_the_effective_tangent_point` | `previous` == T at LAND activation |
| `test_at_land_activation_current_is_the_effective_land_target` | `current` == F at LAND activation |
| `test_the_loiter_item_carries_the_preserved_radius_and_direction` | the preserved upload |
| `test_the_land_leg_after_the_landing_still_carries_the_unrelated_item` | the untouched neighbours |
| `test_the_two_orbit_directions_produce_mirrored_loiter_centres_and_the_same_exit_point` | the direction branch |
| `test_the_harness_asserts_the_production_caller_it_depends_on` | the source pin on the call site |

Two tests (`test_the_stored_mission_and_its_indices_are_unchanged`,
`test_a_mission_that_already_carries_the_validated_pattern_is_left_alone`) deliberately still pass
under mutation E, because "nothing was written" is a superset of what they assert: they are the
preservation half of the claim, and they are paired with the tests above that assert the injection
half. A suite whose preservation tests alone went green would be the vacuous suite this control exists
to rule out.

The suite is also built to be structurally independent of the harness in two places, because the
harness validates the production formulas against scenarios it constructs with the same placement
code:

* `test_projection_chain_is_reproduced_from_A_P_and_yaw_in_a_second_implementation` rebuilds
  `t`, `F`, `L`, `T`, `C` and `|C-F|` **in Python** from the inputs the harness emits, and compares
  against the outputs it emits. A transcription error that is self-consistent inside the C++ cannot
  survive this.
* `test_approach_course_is_independently_recomputed_from_the_emitted_endpoints` recomputes the
  approach course through the WGS84 great-circle initial-bearing formula from the emitted tangent and
  land coordinates — a different formulation than the local dot-product construction the production
  code checks itself with.

## Open findings (recorded, not fixed here)

These were found while deriving the geometry. They are outside this child task's scope and are
recorded so the later goals do not rediscover them:

1. **The uploaded landing pattern cannot be reproduced at the airframe's default glide angle.**
   `scripts/fixtures/landing_testing_plan.plan` carries a QGC `fwLandingPattern`: a clockwise 75 m
   orbit, a landing-approach coordinate at **40 m** AGL, and a land coordinate **387.9 m** away.
   The straight-line approach that pattern implies is `sqrt(387.9^2 - 75^2) = 380.6 m`, so its
   glide slope is `40 / 380.6 = 6.00 deg` — already above `FW_LND_ANG`'s default of 5 deg. The
   derivation, which refuses to shorten silently, computes `L = 40 / tan(4.5 deg) = 508.2 m`, i.e.
   it places the approach entrance **127.7 m further back** than QGC planned.

   This is the derivation behaving as specified, not a defect in it: it derives `L` from the
   preserved altitude and PX4's own bound instead of quietly steepening the approach the way
   `initializeAutoLanding()` would. It does mean the scenario cannot be flown as uploaded — the
   approach altitude, the glide angle, or the pattern has to change — and that decision belongs to
   the later Navigator-injection goal, not here. Recorded so it is not rediscovered as a bug.

   Note the reason surfaced for such a case depends on where the derived entrance lands relative to
   the declared runway rectangle: it is `pre_arm_outside_runway` or `insufficient_rollout_distance`,
   not `approach_distance_unavailable`, which is reserved for `L` exceeding
   `maximum_approach_length_m`.
2. **Three mutually inconsistent recorded spawn yaws** for the Phase 3 scenario:

   | Source | `spawn_yaw_rad` |
   |--------|-----------------|
   | `run.sh:33` | `-0.35` |
   | `SIMULATION_RUNBOOK.md:46` (and `:16`, `:49`) | `+0.35` |
   | `ros_ws/src/bringup/launch/phase3_ground_alignment_sitl.launch:15` (default) | `-0.7853981633974483` |

   The two signs are not equivalent for a heading-alignment scenario, and `run.sh` also sets
   `calibrated_yaw_sign:=1` where the launch default is `0`. Whether these are deliberate variants
   or drift is unresolved here. The derivation is unaffected — the handoff heading comes from the
   accepted Phase 3 session, never from a spawn parameter — but any scenario record that quotes a
   spawn yaw is quoting one of three values.
3. **The nominal LAND target is a nominal target.** `F` is the perpendicular projection of the
   pre-Arm position, which is the best available geometric choice, but this goal makes **no** claim
   of physical first-contact accuracy and has no way to test one without flight. Stated explicitly
   because acceptance criterion 1 invites the opposite reading.

## Explicitly out of scope

Per the approved plan's constraints, this child task adds **no** centerline tracking, **no** airborne
decrab controller, **no** second landing controller, and **no** rollout, disarm or throttle
behaviour. The type derives geometry and validates it; it cannot actuate anything, and that is
enforced by `test_geometry_declares_no_way_to_act_on_the_vehicle`, which scans the code (with
comments stripped) for uORB, publishing, actuation, throttle, rudder and centerline tokens.

No SITL or real-aircraft operation was performed or authorized for this goal. The harness is
host-compiled and the Python module never starts a simulator.

## Rework 2026-09-29 — the review findings

Two findings came back from the Phase 5 G003 review. Both bodies arrived empty in the rework
envelope; the verbatim text was recovered from the codex rollout
`/home/raychill/.codex/sessions/2026/09/29/rollout-2026-09-29T09-17-17-01a0edf4-bc61-7891-b94c-d92bd44e3274.jsonl`
(`task_complete.last_agent_message`).

> **G003-1 [blocker]** — `LandingGeometry::derive()` has no production caller. Navigator still
> converts uploaded mission items directly into position setpoints
> (`PX4-Autopilot/src/modules/navigator/mission.cpp:200-209`), so the accepted C/T/F cannot affect
> mission progression or LAND guidance. Connect validated geometry to Navigator's effective
> mission-item path, preserve the stored Mission, and publish the effective targets and rejection
> reason.
>
> **G003-2 [major]** — The Phase 5 geometry tests use a host harness, and no Navigator integration
> test proves native tangent exit, previous=T at LAND activation, current=F, or ground-release
> rejection. Add those tests for both orbit directions and valid and rejected inputs.

### G003-2 — closed

The gap was real and specific: every existing geometry test compared the derivation against *itself*.
`LandingGeometry::nativeTangentPoint()` is a double-precision mirror of PX4's float geodesic tangent
rewrite, so the snapshot suite proved the algebra was self-consistent, not that it matched the
firmware.

`test/phase5_landing_geometry_native_conformance_harness.cpp` closes it by compiling the firmware's
**real** `src/lib/geo/geo.cpp` and re-running the derived C/T/F through PX4's own expressions:

| Path | Firmware source |
|------|-----------------|
| tangent rewrite | `MissionBlock::is_mission_item_reached_or_completed()`, `mission_block.cpp:475-503` |
| exit-course gate | `dist_current_next > 1.05f * loiter_radius`, `mission_block.cpp:448` |
| LAND activation | `previous`/`current` setpoint capture, `mission.cpp:180-181,200-209,273-277` |
| glide-slope cap + silent rescale | `initializeAutoLanding()`, `FixedWingModeManager.cpp:2569-2588` |

`test/phase5_landing_geometry_native_conformance_test.py` drives it and pins the mirrored firmware
fragments, so a firmware change that invalidates the mirror fails the suite rather than passing it.
It writes a one-macro `px4_boardconfig.h` stub into a throwaway directory — the only synthetic part
of the build — because `geo.h` reaches that *generated* header through
`px4_platform_common/defines.h`, and the whole point is to run without a firmware build.

Measured over 9 headings x 2 orbit directions x 2 loiter altitudes, against the fixture's `FW_LND_ANG`
of 5.0 deg:

| Quantity | Measured | Bound |
|----------|----------|-------|
| native tangent vs derived T, typical (L = 1270.6 m) | 1.35e-4 m | 0.02 m |
| native tangent vs derived T, far (L = 9910.8 m) | 5.85e-4 m | 0.02 m |
| `previous` vs T at LAND activation | 1.35e-4 m | 0.02 m |
| `current` vs F at LAND activation | 2.86e-5 m | 0.02 m |
| native exit course vs derived approach course | 9.40e-8 rad | 1.0e-5 rad |
| exit-course gate margin | 1194.1 m | > 0 |
| direction-branch separation | 149.7 m | > 1 m |
| derived glide slope / native cap | 0.8996 | < 1 |

The tolerance is sized at the far end because the residual is superlinear in L. The exit-course
comparison removes meridian convergence first: the firmware returns a true great-circle bearing while
the derivation works in an azimuthal equidistant grid, and without that removal the residual is
2.42e-4 rad — which is precisely the figure the production header predicted, and which is why the
first run of this harness failed and the comparison was corrected.

The slope-over-cap ratio of 0.8996 is the load-bearing number for the last row of the criteria: it
proves `initializeAutoLanding()`'s silent approach rescale provably does not fire, because production
*subtracts* `glide_slope_margin_deg` from `FW_LND_ANG` before deriving L, leaving the approach
slightly longer and the slope shallower than the native cap.

### G003-1 — closed

The finding's premise was verified before any code was written: `LandingGeometry` had **no consumers
outside its own translation unit**, so the review was correct on the facts. Three pieces were missing
and all three are now on the production path.

#### The injection boundary

`runway_takeoff/Phase5MissionOverlay.{h,cpp}`, built into the `runway_takeoff` library and executed by
`test/phase5_mission_overlay_snapshot_test.py` (14 observations across 10 tests). It decides — from a
validated `Result` and the navigator's working copies of the two items — exactly what is written and
what is refused.

It rewrites exactly four values, both of them positions: the loiter item's lat/lon to the effective
centre C, and the LAND item's lat/lon to the effective target F. It additionally sets
`loiter_exit_xtrack` and `force_heading`, both already validated true by the derivation and both
required by the native tangent rewrite. It touches nothing else: `loiter_radius` is preserved bit for
bit because its **sign is the orbit direction**, both altitudes are preserved because H/L is the
flown glide slope, and `nav_cmd`, the indices and every unrelated item are untouched.

T is deliberately not written. PX4 computes the tangent exit itself from the orbit centre and the next
waypoint; injecting a tangent point too would be a second, competing source of the same value. The
derivation's job is to make C and F such that the tangent PX4 computes *is* the planned one — which
the G003-2 table above measures directly.

A defect found and fixed during this work, recorded because the test suite now covers it by
construction: `Result::preserved_loiter_radius_m` is the **signed** upload while `Result::loiter_radius_m`
is its **magnitude**. An overlay comparing the signed upload against the magnitude would pass every
clockwise case and reject every counter-clockwise one. The preservation sweep covers both directions
and asserts equal coverage.

#### The runtime input adapter and the production call site

`runway_takeoff/Phase5LandingPlan.{h,cpp}` is the adapter the plan named: one `build(Inputs)` that
turns the published session record, the uploaded `LOITER_TO_ALT` → `LAND` pair and the declared
runway, clearance and limits into a `Plan` — the derivation's inputs, the `Result`, the overlay's
decision, or the first refusal and its token.

It is driven from `Mission::updatePhase5LandingPlan()`
(`src/modules/navigator/mission.cpp:675`), called from two places on the mission path:
`Mission::on_inactive()` (line 234), so a refused plan is published **before** release while the
vehicle is still disarmed, and `Mission::setActiveMissionItems()` (line 310), so an accepted one is
re-derived at the boundary and any change of armed session or uploaded mission drops the lock.

The inputs, and where each comes from:

| Input | Source | Refusal when absent |
|-------|--------|---------------------|
| Session captures, origin, timestamps | `phase5_session_record` via `readPhase5SessionRecord()` (`mission.cpp:178`) — field-for-field, no restatement | `session_invalid`, `pre_arm_capture_invalid`, `handoff_capture_invalid`, `origin_mismatch`, `input_stale` |
| Uploaded pattern | `loadMissionItemForPhase5()` (`mission.cpp:842`), reading through the mission's own `_dataman_cache`, read-only | `pattern_absent`, `mission_index_invalid`, `predecessor_unsupported` |
| Home altitude | `_navigator->home_alt_valid()` and `get_home_position()->alt` | `approach_altitude_invalid` |
| Glide-slope bound | `FW_LND_ANG`; left NaN when it cannot be read rather than substituting a default | `glide_slope_invalid` |
| Runway, clearance, limits | the `P5G_*` declaration parameters, read by `readPhase5Declarations()` (`mission.cpp:768`) | `runway_geometry_absent`, `clearance_absent`, `limits_absent` |

The altitude datum is resolved explicitly, as the plan required. A mission item's `altitude` is AMSL
or home-relative per its own `altitude_is_relative`, and the derivation needs both altitudes on one
datum. The adapter converts a relative item with the **live** home altitude and its validity flag,
never the planned home, and refuses rather than converting with a home altitude the estimator has not
established. The published status carries both altitudes already converted, so the datum the
derivation used is inspectable.

The adapter is a mirror of the topic rather than the topic itself: `Phase5LandingPlan::Record` is
deliberately free of generated uORB headers so the derivation stays host-testable, which makes
`readPhase5SessionRecord()` the single place the two field sets are bound. The Navigator suite drives
the **real topic** through it — a field the adapter forgets arrives as `valid == false` with
`session_invalid`, which is a ground-side refusal, not an in-flight one.

The call site is inside `Mission::setActiveMissionItems()`, after the working copies are loaded and
**before** `mission_item_to_position_setpoint()` converts them (`mission.cpp:371`):

```cpp
applyPhase5LandingOverlay(_mission.current_seq, _mission_item, next_mission_items_index,
			  next_mission_items, num_found_items);
...
mission_item_to_position_setpoint(_mission_item, &pos_sp_triplet->current);
```

That seam is the whole reason the overlay exists. The native tangent rewrite reads
`pos_sp_triplet->current` for C, R and direction, `pos_sp_triplet->next` for F, and `_mission_item`
for the two flags, so overlaying the working copies makes both mission progression and LAND guidance
use the effective geometry with no further change. `_mission.waypoints[]`, the stored Mission, is
never written: the adapter reads through the dataman cache, and the overlay writes only into the
per-cycle copies, so the upload, its indices and its unrelated items survive the flight unchanged.

#### The operator-visible status and the ground-release inhibit

`msg/Phase5LandingTarget.msg`, published by `Mission::publishPhase5LandingTarget()`
(`mission.cpp:911`) on every derivation, accepted or refused. It carries the session identity
(`armed_session_id`, `px4_boot_nonce`, `handoff_timestamp`), the original uploaded loiter and LAND
targets beside the effective C, T and F, `loiter_moved` / `land_moved`, the preserved radius,
direction, altitudes and flags, the derived `approach_length_m`, `glideslope_ratio`,
`approach_bearing_deg`, `course_error_deg` and `rollout_available_m`, and — on refusal — `valid ==
false`, `reason` and `reason_token`. Every effective output is NaN on a refusal; nothing is defaulted.
The topic commands nothing, and is logged.

The inhibit is wired to the real release path, not merely published. `FixedWingModeManager::
phase5_ground_release_blocked()` (`FixedWingModeManager.cpp:2997`) early-returns false when
`P5G_EN` is off, subscribes the status topic, and evaluates
`Phase5LandingPlan::groundReleaseBlocked(true, plan_available, plan_valid)`, whose contract is
`!plan_available || !valid`. It is called from the position controller's ground-release branch
(`FixedWingModeManager.cpp:1165`), so a refused — or not yet established — geometry holds the
release. Two distinct operator alarms say which: `fixedwing_position_control_p5g_landing_geometry_refused`
(Error, with the reason token in the text) when the navigator published a refusal, and
`..._p5g_landing_geometry_pending` when it published nothing at all. `plan_available` is what keeps
"nothing published yet" from reading as a fault.

> **Correction (round 2, finding G003-2).** As first written, this section described a gate that
> cached only a boolean and a reason, so a verdict that was valid when it was received stayed
> authorising until it was replaced — including across a rearm or a mission replacement, when the
> verdict on the cache belonged to the previous flight. `plan_available` is now the result of
> `Phase5LandingPlan::provenanceMatches()`, which binds the verdict to the current
> `armed_session_id`, `px4_boot_nonce` and `mission_id` and to a freshness bound on its receipt
> time. See *Rework 2026-09-29 (round 2)* below. The alarms are unchanged.

Refusal does not fall through to the uploaded landing target. The overlay returns immediately unless
`_phase5_plan.valid && _phase5_plan.overlay.applied`, so a refused plan leaves both items byte-for-byte
as uploaded — that part of this section is still exactly true, and is still asserted.

> **Correction (round 2, finding G003-3).** "The items are left as uploaded" was read here as the
> *safe* end of the refusal, and the round-1 suite asserted the consequence with approval: a refused
> mission reached `next_seq=3` with the **uploaded** (700, 0) as its current setpoint. That is the
> defect, not the protection. Leaving the uploaded items in place is only harmless while the
> vehicle is on the ground and the ground-release gate is holding it; for a vehicle that is already
> airborne — or whose mission was replaced after the release — the navigator converts those same
> uploaded items into setpoints and flies them to the uploaded LAND target. A refusal now withdraws
> the carried setpoint and ends the mission instead of advancing into the uploaded pattern. The
> round-1 observation `refusal_flight_setpoint_is_uploaded_loiter` was retired and replaced by
> `refusal_flight_triplet_withdrawn` / `..._never_advances_to_land` /
> `..._setpoint_is_not_the_uploaded_pattern`. See *Rework 2026-09-29 (round 2)* below.

#### The Navigator-level integration suite

`test/phase5_navigator_landing_binding_harness.cpp` (2328 lines at this round; 3117 after round 2)
drives the **real** `Mission` state machine end to end and emits **1161 uniquely-named observations
with 0 failures** at this round — **1204** after round 2;
`test/phase5_navigator_landing_binding_test.py` (37 tests at this round, **40** after round 2) drives
it and asserts them.

The harness is the production `Mission` class, not a reimplementation. `Mission` is entirely private,
so the harness instantiates a second `HarnessMission : public Mission` bound to the same real
`Navigator` and steps it through the public `NavigatorMode::run(bool)` entry point — the same
activation, `on_inactive`, `on_active` and `on_activation` transitions the firmware runs. It uploads
while inactive, matching a disarmed upload; it publishes `vehicle_global_position` and
`vehicle_local_position` rather than writing navigator members, which is required because
`handleTakeoff()` inserts a synthetic CLIMB work item and rewrites `_mission_item` from the live
global position on the first post-activation cycle. The native tangent rewrite and the reach test are
linked from `mission_block.cpp`, not reimplemented, and the suite pins that.

The scenario is the one the plan named: A = (0, 0), P = (300, 0), ψ = 0, uploaded loiter (700, 0),
uploaded LAND (−100, 0), R = 100 m, H = 100 m, `FW_LND_ANG` = 10°, margin 0.5°, so
`L = 100 / tan(9.5°) = 597.5764 m`, F = A, T = (−597.5764, 0), and C = (−597.5764, ±100) for CW/CCW.
Both directions exit at the same tangent point because the configuration is mirror-symmetric about
the approach axis. Measured, from `outputs/phase5_g003_evidence/binding_harness.stdout.txt`:

| Observation | Measured | Expected |
|-------------|----------|----------|
| `accept_cw_approach_length` | 597.576416 m | 597.576436 m |
| `accept_cw_loiter_setpoint_is_effective_center` | (−597.576416, 100.000000) | the effective C |
| `accept_ccw_loiter_setpoint_is_effective_center` | (−597.576416, −100.000000) | the effective C |
| `accept_cw_loiter_next_not_uploaded_land` | next (0.000000, 0.000000), gap 100.000000 m | F, not the uploaded (−100, 0) |
| `accept_cw_loiter_reached_natively` | reached=1, seq=3 | PX4's own reach test advanced the mission |
| `accept_cw_previous_is_native_tangent` | (−597.576416, −0.000000) vs published T | within 0.01 m |
| `accept_cw_previous_is_not_the_land_target` | 597.576416 m = approach length | T is a full approach behind F |
| `accept_cw_land_current_is_effective_land` | (47.400000000000, 8.600000000000) | the effective F |
| `heading_*_perpendicular_offset_zero` | ≤ 5.8e-14 m | 0, within 0.01 m |
| `heading_*_along_track_matches_handoff` | 300 m | (P−A)·d, within 1e-9 |
| `heading_*_tangent_to_land_course_is_handoff_heading` | ≤ 1.21e-05 deg | the handoff heading, within 5e-5 deg |
| `heading_*_wgs84_roundtrip` (21 observations) | worst 1.88e-04 m (`heading_350_center`) | the planar point, within 0.01 m |
| `refusal_flight_setpoint_is_uploaded_loiter` (round 1, retired) | (700.000000, 0.000000), type=2, seq=2 | **wrong expectation — this was the G003-3 defect**; see round 2 |
| `refusal_flight_setpoint_is_not_effective` | effective_loiter = nan | no effective target exists |
| `refusal_flight_ground_release_blocked` | enabled=1, valid=0 | held |
| `refuse_*_reason` (25 cases) | token = the declared token, all 25 | the operator-visible reason |

Heading coverage is cardinal and oblique with wrap: 90°, 137.5°, 350°, and −170°. Orbit direction
coverage is both directions for the accepted, refusal, re-upload and heading scenarios, and the
direction-branch separation is asserted as the full 2R = 200 m between the two centres rather than as
a sign difference. Ground-release coverage is the full truth table —
`enabled_available_valid_not_blocked`, `enabled_available_invalid_blocked`,
`enabled_unavailable_valid_blocked`, `enabled_unavailable_invalid_blocked`, and
`disabled_never_blocked` — plus a source pin that the inhibit is still wired to the operator alarms.
At this round the truth table was evaluated by calling the plan's pure predicate directly, and the
wiring was checked by scanning the manager's source text; the manager's own release branch was not
executed. That is finding G003-4, and round 2 replaces the source pin with the compiled manager.

The refusals are exercised against the **driven** mission, not only the derivation: 25 declared cases
each assert the navigator published the status, `valid == false`, `locked == false`, and the exact
reason token, and the token is read off the observation's own detail line rather than restated from
the test's table.

Two defects were found by these tests and fixed, both of the kind only a driven mission can show:

1. **A refusal path that could have been read as an acquisition.** The truth table's
   `enabled_unavailable_valid_blocked` case exists because `plan_available` and `valid` are separate
   facts; collapsing them would have made "the navigator has not published yet" and "the navigator
   published a refusal" indistinguishable to the operator.
2. **A stale evidence line in the round-trip observations.** The WGS84 round-trip check passed its
   measured values as arguments to the check call, and the projection that produces them was an
   output of a *different* argument — so under gcc's argument evaluation order the detail line
   printed the previous point's numbers, or NaN, beside a PASS. The verdict was never wrong (the `&&`
   inside the expression sequenced the projection ahead of the comparisons), but
   `land_wgs84_roundtrip PASS roundtrip=(nan,nan)` is exactly what a vacuous check looks like, and a
   reviewer reading the retained evidence would have been right to say so. Each point now projects
   into its own named locals before the check is called. The round-trip residuals the corrected lines
   report — 1.3e-05 m at the land target, 3.9e-05 m at the tangent point and 3.8e-05 m at the centre
   in the 90° scenario, worst case 1.88e-04 m over all 21 — were always being measured; they are now
   visible.

#### The gate run for this rework

```
cwd:      /home/raychill/FixedWing_Vision_Landing
argv:     python3 scripts/verify_phase5.py --evidence-dir outputs/phase5_g003_evidence/gate_rework
started:  2026-09-30T01:45:35Z
EXIT=0
```

`aggregate_acceptance.accepted` is **true** with **no** reasons, the continuing-waiver fingerprint
`matches: true`, and `evidence_bundle.complete: true`. `report.json` sha256
`1d8fbf7f7a5a7f9486299c4c9660c6afcf39b9d5fdeafee152e23d9f2c326df8`. Retained as
`outputs/phase5_g003_evidence/invocation_rework.txt`,
`outputs/phase5_g003_evidence/verify_phase5_rework.{stdout,stderr,exit}` and the bundle under
`outputs/phase5_g003_evidence/gate_rework/`. The nine classic entrypoints are unchanged from the
table above — no ROS or Phase 3 result moved.

> **Superseded (round 2).** The round-2 gate run used the same evidence directory, so
> `gate_rework/report.json` now holds the round-2 report (sha256 `cb7620a9…`) and this round's
> `report.json` — the `1d8fbf7f…` above — no longer exists on disk. Its inputs are unchanged and its
> conclusion was re-derived, not copied: the round-2 run reports the same `accepted: true` with no
> reasons and the same waiver and bundle verdicts, at the round-2 counts below. The overwrite was
> mine and is recorded here rather than papered over; the round-1 numbers are reported above as they
> were observed, not re-read from the artifact.

| Phase 5 entrypoint | Exit | Ran | Fail/Err | Classification |
|--------------------|------|-----|----------|----------------|
| `phase5_00_phase5_landing_geometry_native_conformance_test` | 0 | 20 | 0 / 0 | passed, driver-corroborated |
| `phase5_01_phase5_landing_geometry_snapshot_test` | 0 | 12 | 0 / 0 | passed, driver-corroborated |
| `phase5_02_phase5_mission_overlay_snapshot_test` | 0 | 10 | 0 / 0 | passed, driver-corroborated |
| `phase5_03_phase5_navigator_landing_binding_test` | 0 | 37 | 0 / 0 | passed, driver-corroborated |
| `phase5_04_phase5_session_record_snapshot_test` | 0 | 16 | 0 / 0 | passed, driver-corroborated |

95 Phase 5 tests, 0 failures, 0 errors, 0 skipped. Each row's `driver_result` payload agrees with the
printed unittest summary; the gate requires both. (Round 2 raises the binding entrypoint to 40 and
the Phase 5 total to 98; see below.)

Two pre-existing assertions elsewhere in the suite had to be synced to this rework, and both were
stale claims rather than regressions:

* `phase5_landing_geometry_snapshot_test.py` pinned `PERMITTED_SOURCE_INCLUDES` for
  `LandingGeometry.cpp`. That file includes `<cstring>` for the `std::memcpy` in `bits()` — the
  exact-bit comparison `originEquals()` uses because the firmware builds with `-Wfloat-equal` and
  rejects the direct form. The include set was widened by exactly that one header, with the reason
  recorded at the pin.
* `phase5_session_record_snapshot_test.py` asserted that **no** PX4 consumer reads the record for
  control. That was true before this rework and is precisely what G003-1 required changing. The test
  now asserts a *closed* consumer set — the adapter, the plan, `mission.h`, `mission.cpp` and this
  harness — and additionally that the adapter contains no `position_setpoint`, `mission_item`,
  `_mission`, `lat =` or `lon =` token, that every one of its assignments writes only to its own
  `out.` mirror, and that `Phase5LandingPlan.cpp` never references the topic type. The invariant
  "the record cannot reach a setpoint except through the derivation" is preserved; only the claim
  that nothing reads it at all was retired.

#### Validation limits

Nothing in this rework was flown. No SITL, `run.sh`, flight-controller or real-aircraft operation was
performed or is authorised for this goal, so every claim above is host-measured or source-pinned:

* The Navigator suite runs the production `Mission`, `MissionBlock` and `Navigator` sources, but on
  the **host**, with generated headers produced from the repo by the same PX4 generators the firmware
  build uses, and with uORB replaced by the harness's own topic store. It proves the state machine's
  decisions, not the vehicle's behaviour.
  > **Correction (round 2, finding G003-4).** This bullet also claimed `FixedWingModeManager` was
  > linked at this round. It was not: the manager's release branch was only source-scanned at this
  > round. It is genuinely linked and executed as of round 2, which is where that claim now belongs.
* Ground release is verified by driving `phase5_ground_release_blocked()` and by pinning its
  call site and its alarms in the source. The release itself — the moment a real vehicle is let go —
  is not exercised.
* The nominal LAND target is a geometric projection, as recorded under open finding 3. No
  first-contact accuracy is claimed or measurable here.
* `P5G_*` declarations have no source in this repository: the Gazebo world's runway is visual-only
  geometry with no collision and no georeference. They are parameters, and their absence refuses
  rather than defaulting.

## Rework 2026-09-29 (round 2) — the four bounded findings

Four findings came back from the second Phase 5 G003 review. As in round 1 the envelope carried their
identifiers and severities with empty bodies; the verbatim text was recovered from the codex rollout
`/home/raychill/.codex/sessions/2026/09/29/rollout-2026-09-29T18-49-38-01a0f000-bbb0-77f2-93b2-5651b2a648e6.jsonl`
(`payload.item.content[0].text`). Quoted as received:

> **G003-1 [blocker]** — With `P5G_EN=0`, Mission still builds a valid plan and applies its overlay to
> `LOITER_TO_ALT` and `LAND` working items (`mission.cpp:699-760, 879-906`). This violates the
> documented behavior that disabling Phase 5 flies the uploaded mission unchanged. Test the resulting
> setpoints with the feature disabled.
>
> **G003-2 [blocker]** — The ground-release gate caches only target validity and reason, without
> checking the target's session identity or freshness (`FixedWingModeManager.cpp:3007-3019`). After
> rearm, a previously valid target can authorize release before Navigator publishes a plan for the new
> session. Bind the gate decision to the current session and mission.
>
> **G003-3 [blocker]** — When an enabled plan is refused, the overlay returns without rewriting items,
> but Mission still converts the uploaded items into setpoints (`mission.cpp:879-884, 374-377`). An
> airborne mission or one resumed after a session change can therefore continue toward the uploaded
> landing target, contrary to the refusal criterion. The refusal-flight harness currently treats this
> fallback as expected behavior.
>
> **G003-4 [major]** — The Navigator host tests pass, but they do not execute FixedWingModeManager's
> actual ground-release hold and alarm path. They test the plan's pure blocking predicate and scan
> manager source text; the binding harness does not compile `FixedWingModeManager.cpp`. Add an
> integration check of the release branch, neutral outputs, prevented takeoff initialization, and
> alarm.

The review's summary line, also verbatim: "Fresh focused Phase 5 tests passed (12 geometry, 20 native
conformance, 10 overlay, 16 session, 37 Navigator binding). Production integration now exists, but the
safety and acceptance gaps above prevent G003 approval."

All four are addressed below with executed coverage. Nothing was flown: no SITL, `run.sh`,
flight-controller or real-aircraft operation was run, and none is authorised for this goal.

### G003-1 — closed: `P5G_EN=0` flies the upload unchanged

`Mission::applyPhase5LandingOverlay()` (`mission.cpp:916`) now returns `kFlyUploadUnchanged` on
`!_phase5_plan.enabled` *before* it consults `valid` or `overlay.applied`
(`mission.cpp:937`):

```cpp
if (!_phase5_plan.enabled || !_phase5_plan.valid || !_phase5_plan.overlay.applied) {
	return Phase5PatternOutcome::kFlyUploadUnchanged;
}
```

`Phase5LandingPlan::uploadedLandingPatternBlocked()` already returned `false` when disabled — that is
its documented contract — so nothing stopped the rewrite, and the next line consulted `valid` and
`overlay.applied`, neither of which knows about the parameter. The finding's point is exactly that
`_phase5_plan.valid` is deliberately *not* gated on `P5G_EN` (see the comment at
`Phase5LandingPlan.cpp:128-140`): a disabled vehicle still carries a derived, applied plan, so the
overlay rewrote the working items to the effective `C`/`F` and the uploaded mission diverged from what
was uploaded. The new guard is what keeps "disabled" from being read as "valid and applied". The
`plan.valid == true` decision itself is unchanged and still deliberate: `valid` answers "was a target
derived?", the callers answer "may it be used?", and `P5G_EN=0` must stay inspectable rather than
looking like a refusal.

The finding asked for the resulting setpoints, so the harness flies them. `driveDisabledUpload()`
(harness global scope, after `projectTarget`) arms the scenario, uploads the mission, and then drives
the real navigator to convergence with the feature **off**, placing the vehicle on each commanded
setpoint as it goes — the same technique the accepted-geometry scenario uses, with the vehicle on the
*navigator's* target rather than a pre-derived one. Measured, from
`outputs/phase5_g003_evidence/binding_harness_rework2.stdout.txt`:

| Observation | Measured | Expected |
|-------------|----------|----------|
| `disabled_flight_target_enabled_false` | `enabled=0` | the parameter reached the plan |
| `disabled_flight_target_valid` | `valid=1 token=none` | still derived and inspectable while off |
| `disabled_flight_loiter_setpoint_is_the_uploaded_center` | `setpoint=(700.000000, 0.000000)` = `uploaded`, `captured=1 cycles=1` | the uploaded loiter, not a derived centre |
| `disabled_flight_loiter_setpoint_not_the_effective_center` | effective `(−597.576416, 100.000000)`, gap `1301.424049 m` | the derived C was never written |
| `disabled_flight_land_setpoint_is_the_uploaded_land` | `next=(−100.000000, 0.000000)` `type=4` | the uploaded LAND item, converted by PX4's own path |
| `disabled_flight_proceeds_to_the_uploaded_land` | `land_seq=3`, reached at `(−100.000000, 0.000000)` | the mission advances natively all the way to the uploaded landing |

**Mutation control.** Removing `!_phase5_plan.enabled ||` from `mission.cpp:937` and rebuilding produces
exactly the four disabled-flight failures out of the same 1204 observations
(`SUMMARY checks=1204 failures=4`, retained as
`outputs/phase5_g003_evidence/mutation_g003_1_probe.stdout.txt`, mutated source sha256
`e075a5dc502ccd378f069ca732aeabe0088b4443efe1e88637dc733ffd52feeb`). The four checks are therefore
load-bearing: they fail on the code the finding describes and pass on the delivered one. The mutation
was reverted and `mission.cpp` verified byte-identical (`9c1e17fe87e9f82c69baf54250408b4d5cf3077ff8f32eaa32325059c8a43f0f`,
the value the gate run was made on).

### G003-2 — closed: the gate is bound to the flight, not to a cached boolean

`FixedWingModeManager::phase5_ground_release_blocked()` (`FixedWingModeManager.cpp:2997`) now caches,
beside validity and reason, the verdict's identity (`armed_session_id`, `px4_boot_nonce`, `mission_id`)
and its **receipt** time — `_phase5_plan_provenance.timestamp = now`, not `target.timestamp`
(`FixedWingModeManager.cpp:3016-3022`) — and re-checks all four against the current flight every time
it is called:

```cpp
const bool plan_available = Phase5LandingPlan::provenanceMatches(_phase5_plan_provenance, current,
			       now, kPhase5PlanMaxAgeUs);
```

`current` is read from the sources that actually change across a session boundary: the armed session
from `_landing_session.record().armed_session_id` (a rearm mints a new one) and the mission from
`_mission_sub.update(); _mission_sub.get().mission_id` (an `update()` first, because the mission topic
is published on change and `get()` would otherwise re-serve the cached sample). `kPhase5PlanMaxAgeUs`
is `1_s` (`FixedWingModeManager.hpp:170`). `provenanceMatches()`
(`Phase5LandingPlan.cpp:179`) fails closed on a zero stamp, on any identity mismatch, on
`now_us < verdict.timestamp`, and on an age beyond the bound; a mismatch is reported as "nothing
published for this flight yet", which holds the release and alarms `pending` — the truth, because that
flight has no verdict.

Executed, not source-scanned: the harness compiles `FixedWingModeManager.cpp` and drives the release
branch. Sixteen `manager_release_*` observations, including the four that discriminate this fix:

| Observation | Measured | Meaning |
|-------------|----------|---------|
| `manager_release_matching_verdict_releases` | `neutral=0 enabled=1 takeoff_event=1 initialized=1` | the release and the takeoff initialisation it gates both happen |
| `manager_release_stale_verdict_holds_neutral` + `..._alarms_pending` | `neutral=1 enabled=0 takeoff_event=0 initialized=0`, `pending=1 refused=0` | a verdict that stopped being published holds |
| `manager_release_foreign_session_holds_neutral` + `..._alarms_pending` | same, `pending=1` | a verdict from the previous armed session holds after rearm |
| `manager_release_foreign_boot_nonce_holds_neutral` | same | a verdict from a previous boot holds |
| `manager_release_foreign_mission_holds_neutral` | same | a verdict for a replaced mission holds |
| `manager_release_foreign_identity_releases_again` | `neutral=0 enabled=1 takeoff_event=1 initialized=1` | and republishing for the current flight releases again — the hold is a binding, not a latch |
| `manager_release_refused_verdict_holds_neutral` + `..._alarms_refused` | `neutral=1`, `pending=0 refused=1` | a refusal still holds and still alarms as a refusal |
| `manager_release_no_verdict_holds_neutral` + `..._alarms_pending` | `neutral=1`, `pending=1 refused=0` | nothing published yet holds |

The `neutral=1` rows also assert the three outputs a held release must leave alone — the published
neutral `lon`/`thr`/`pitch` and the fact that the takeoff state machine was never initialised
(`initialized=0`) — which is the "neutral outputs, prevented takeoff initialization" half of G003-4.

### G003-3 — closed: an enabled refusal ends the mission instead of flying the upload

The refusal path no longer returns leaving the uploaded items to be converted. On
`Phase5PatternOutcome::kRefused` (`mission.cpp:383`) the caller withdraws the carried setpoint before
ending the mission:

```cpp
pos_sp_triplet->current.valid = false;
pos_sp_triplet->current.type = position_setpoint_s::SETPOINT_TYPE_IDLE;
mavlink_log_critical(_navigator->get_mavlink_log_pub(),
		     "Phase 5 landing geometry refused (%s): holding, not flying the uploaded landing\t", ...);
setEndOfMissionItems();
return;
```

Withdrawing the setpoint is not cosmetic. `setEndOfMissionItems()` takes the hold's coordinate from
whatever setpoint is already carried and prefers it when it is a loiter or a position — and on this
path the carried setpoint *is* the uploaded loiter centre, because a refusal is reached precisely
because nothing rewrote the items. Leaving it would have flown the vehicle to a point inside the
geometry the operator had just been told is not being flown. Clearing it makes the end-of-mission path
fall back to the vehicle's own position. No landing target is computed here and no second approach is
invented; the mission ends through PX4's own path, the mode manager turns that into AUTO_LOITER, and
the refusal stays on `phase5_landing_target` for the operator.

Measured, replacing the round-1 expectation that the finding identified as wrong:

| Observation | Measured | Expected |
|-------------|----------|----------|
| `refusal_flight_triplet_withdrawn` | `type=2 prev_valid=0 next_valid=0` | the carried setpoint is withdrawn, both halves |
| `refusal_flight_setpoint_is_not_the_uploaded_pattern` | held at `(5000.000000, 0.000000)` = the vehicle's own position; uploaded loiter `(700.000000, 0.000000)`, uploaded LAND `(−100.000000, 0.000000)` | the hold owes nothing to the refused upload |
| `refusal_flight_never_advances_to_land` | `land_seq=-1`, after 6 more cycles `resumed_seq=2 resumed_type=2` | the mission never reaches the LAND item, resumption included |
| `refusal_flight_stored_loiter_unchanged` | `stored_lat=47.406295251241` = `uploaded_lat` | the stored mission is still untouched — the refusal is a non-write, and now also a non-fly |

The last row is the distinction the two branches exist to preserve: a refusal leaves the *stored*
mission byte-for-byte as uploaded (it must — the operator's upload is never destroyed) while refusing
to *fly* it. The round-1 suite could not tell those two apart, which is why it recorded the fallback as
expected behaviour. `refusal_flight_setpoint_is_uploaded_loiter` is retired.

### G003-4 — closed: the manager's own release branch is compiled and executed

The harness now builds and links the production `FixedWingModeManager.cpp` — the file the finding says
was only being text-scanned — with `#define private public` and the same uORB/perf/param stubs the rest
of the suite uses, and drives `phase5_ground_release_blocked()` through the position controller's
ground-release branch at `FixedWingModeManager.cpp:1165`. The source pin that only checked the alarms
were still mentioned in the file is replaced by the executed 16-check matrix above: the release branch,
the neutral outputs, the prevented takeoff initialisation (`initialized=0`, `takeoff_event=0`), and the
alarm selection (`pending` versus `refused`, once per episode) are all observed rather than asserted
from text. The pure blocking predicate is still tested directly as well;
`groundReleaseBlocked()`'s truth table is a property of the plan and did not stop being one.

### Suite counts and the round-2 gate run

`test/phase5_navigator_landing_binding_harness.cpp` is now 3117 lines (sha256
`80349699b8dd60e12359cfaa30751cbc1c0f49c090f02bf4f67942fdedb6d3aa`) and emits **1204 uniquely-named
observations with 0 failures**; `test/phase5_navigator_landing_binding_test.py` is 40 tests (sha256
`ca0f3fea16292544e979dcd4a9d7dab50a68b4e6a9ca082ce3bd33b9e8667504`), including the new
`test_with_the_feature_off_the_uploaded_mission_is_the_one_that_is_flown`. The full module runs
`Ran 40 tests … OK`. Sources at the gate run: `mission.cpp` `9c1e17fe…`,
`FixedWingModeManager.cpp` `8ae4f9cec77b0efa6c8590aa76db0897f3e018a3008531ddac83a9ee28c035e3`,
`Phase5LandingPlan.cpp` `dc066f20a036bb326d3dba15c41880a49eb782968a051c4f6f1e9cef689fdd70`.

Two more stale evidence lines were found and fixed by the same mechanism as round 1's (a producing
call evaluated inside the check expression, so the detail line printed a default or NaN beside a PASS):
`refusal_flight_stored_loiter_unchanged` printed `stored_lat=0.0` and
`accept_cw_land_next_is_unrelated_item` printed `next=(nan,nan)`. Both now read through named locals
and report `stored_lat=47.406295251241 uploaded_lat=47.406295251241` and
`next=(1800.000000,900.000000) projected=1` in the retained stdout. The verdicts were correct in both
cases; the printed evidence was not, and printed evidence is what a reviewer has.

The gate run for this round:

```
cwd:      /home/raychill/FixedWing_Vision_Landing
argv:     python3 scripts/verify_phase5.py --evidence-dir outputs/phase5_g003_evidence/gate_rework
started:  2026-09-30T02:49:44Z
EXIT=0
```

`aggregate_acceptance.accepted` is **true** with **no** reasons, `continuing_waiver_fingerprint.matches`
is **true**, `evidence_bundle.complete` is **true** (34 files), and `phase5_coverage.passed` is true.
`report.json` sha256 `cb7620a91293c3614d7fa2c5af109bb40862e65951141ae8b2c21ad09d330789`. Retained as
`outputs/phase5_g003_evidence/invocation_rework2.txt`,
`outputs/phase5_g003_evidence/verify_phase5_rework2.{stdout,stderr,exit}` and the bundle under
`outputs/phase5_g003_evidence/gate_rework/`.

| Phase 5 entrypoint | Exit | Ran | Fail/Err |
|--------------------|------|-----|----------|
| `phase5_00_phase5_landing_geometry_native_conformance_test` | 0 | 20 | 0 / 0 |
| `phase5_01_phase5_landing_geometry_snapshot_test` | 0 | 12 | 0 / 0 |
| `phase5_02_phase5_mission_overlay_snapshot_test` | 0 | 10 | 0 / 0 |
| `phase5_03_phase5_navigator_landing_binding_test` | 0 | 40 | 0 / 0 |
| `phase5_04_phase5_session_record_snapshot_test` | 0 | 16 | 0 / 0 |

98 Phase 5 tests, 0 failures, 0 errors. Underlying suite exit codes are unchanged from round 1:
`px4_phase3_ground_alignment_state` is still exit 1 with its 3 reviewed waiver failures
(`waived_failures_still_visible`, the `<max_contacts>` assertions the operator addendum already
accepted), everything else 0. No ROS or Phase 3 result moved.

### Validation limits for this round

* **G003-2's bypass was not demonstrated reachable.** The finding is closed by binding the cached
  verdict to the current flight, and the new foreign-session, foreign-boot, foreign-mission and stale
  checks exercise that binding against the compiled manager — but no scenario was constructed in which
  the *old* cache was shown to authorize an actual release for a new flight. The discriminating power
  is by construction (a cache-only gate would find a still-`valid` verdict and release, so
  `..._holds_neutral` would fail), not mutation-verified: unlike G003-1, no mutated-manager run was
  retained for this finding. The rearm path is also host-simulated — the harness publishes a new
  `armed_session_id` on the record rather than performing a real arm/disarm cycle, which the SITL gate
  would have to do.
* **G003-1's mutation control is the only mutation run this round**, and it covers the disabled branch
  only. It proves those four observations are load-bearing; it says nothing about the refusal or gate
  branches.
* The manager checks run on the **host**, against stubs. `initialized=0` / `takeoff_event=0` mean the
  state machine was not initialised in the harness's model of it, not that a real vehicle refused to
  spin up.
* The release itself — the moment a real vehicle is let go — is still not exercised. What is verified
  is the branch's decision and its outputs.
* The round-1 evidence bundle at `gate_rework/report.json` was overwritten by this round's run, as
  recorded above; the round-1 numbers survive only as the text in this document, not as an artifact.
  The round-1 harness stdout is retained separately as
  `outputs/phase5_g003_evidence/binding_harness.stdout.txt`.

## Rework 2026-09-29 (round 3) — the gate-branch finding

One bounded finding this round, quoted verbatim:

> **G003-1 [blocker]**: A legal CONDITION_GATE → LOITER_TO_ALT → LAND mission bypasses the Phase 5
> overlay and refusal check. Mission::setActiveMissionItems() applies them only for a current position
> item, while the gate branch converts the next two uploaded items directly to setpoints
> (PX4-Autopilot/src/modules/navigator/mission.cpp:359-373,448-459). This can expose uploaded landing
> targets after geometry refusal. Apply the same decision before gate-branch conversion and add
> accepted and refused gate-prefix integration tests.

The finding is correct, and the two line ranges it cites are the two branches of the same `if`: 359-373
is the position branch, where round 2's fix lives, and 448-459 is the gate branch, which had no Phase 5
call at all. `item_contains_gate()` is a third mutually exclusive branch of `setActiveMissionItems()`,
and it converts `next_mission_items[0]` into the *current* setpoint and `[1]` into the *next* one —
so on a gate-prefixed upload it is the gate branch, not the position branch, that puts a landing target
into the triplet, and it did so with no decision taken. `pos_sp_triplet->next` is not a preview field:
it is what the native tangent rewrite reads at LAND activation.

### G003-1 — closed: the gate branch takes the same decision, from the same implementation

`mission.cpp:430` now opens the gate branch with the same call the position branch makes, before either
conversion, and answers a refusal with the same hold:

```cpp
} else if (item_contains_gate(_mission_item)) {
	...
	const Phase5PatternOutcome phase5_outcome =
		applyPhase5LandingOverlay(_mission.current_seq, _mission_item, next_mission_items_index,
					  next_mission_items, num_found_items);

	if (phase5_outcome == Phase5PatternOutcome::kRefused) {
		holdRefusedPhase5Landing();
		return;
	}

	if (num_found_items > 0u) { ... mission_item_to_position_setpoint(next_mission_items[0u], ...); }
	if (num_found_items >= 2u) { ... mission_item_to_position_setpoint(next_mission_items[1u], ...); }
```

Two properties make this the same decision rather than a second one:

* **The overlay already matches by mission index, so it needs no gate-specific case.** The plan's
  `loiter_index`/`land_index` come from the runtime adapter at `mission.cpp:751-757`, which reads the
  uploaded LAND item's own index out of `_mission.land_index` and takes its predecessor as
  `land_index - 1`. On a gate-prefixed upload those are 1 and 2, which are exactly the two indices the
  gate branch passes in `next_mission_items_index[]`. Nothing is rewritten on a mission whose landing
  pattern the gate does not precede — the index simply does not match — so this call is inert on every
  other gate-prefixed mission.
* **The refusal is one implementation, not two.** Round 2's inline refusal block moved into
  `Mission::holdRefusedPhase5Landing()`, and both branches now call it. The behaviour is unchanged
  (the same two setpoint withdrawals, the same `mavlink_log_critical` with the same reason token, the
  same `setEndOfMissionItems()`), but the two call sites can no longer drift apart. The coordinate
  reasoning is the position branch's and applies here for the same reason: a refusal is reached
  precisely because nothing rewrote the items, so the setpoint already being carried is the *uploaded*
  loiter centre, and `setEndOfMissionItems()` would prefer it if it were left valid.

On the gate path there is one extra piece of evidence that the hold ran, and the refused scenario
reads it: `setEndOfMissionItems()` replaces the navigator's copy of the current item with the hold's
own loiter item, so the item at the gate's index is a `NAV_CMD_LOITER_UNLIMITED` in the live item and
still a `NAV_CMD_CONDITION_GATE` in the stored mission. Both are asserted, because either alone is
ambiguous — a live gate with an uploaded triplet is exactly the pre-fix state.

### The gate scenarios

Two scenarios, in `test/phase5_navigator_landing_binding_harness.cpp`, each publishing a four-item
upload (`CONDITION_GATE`, `LOITER_TO_ALT`, `LAND`, unrelated waypoint) and driving it through
`NavigatorMode::run()`:

| Scenario | What it does | Observations |
|----------|--------------|--------------|
| `gate_accepted` | the shipped declarations; the vehicle is placed where PX4's own gate reach test sees the gate pass, and the mission is driven on to the item behind it | 27 |
| `gate_refused` | the same upload with the clearance declaration removed (`clearance_absent`), then driven for 6 more cycles | 25 |

The declarations each scenario arms are read as parameters first (`gate_*_param_*`, 18 each), so a
scenario cannot silently test a different declaration set than the one it declared.

Measured, from `binding_harness.stdout.txt`:

| Observation | Measured |
|-------------|----------|
| `gate_accepted_gate_is_the_current_item` | `current_seq=0 nav_cmd=4501 stored_nav_cmd=4501 target_loiter_index=1 target_land_index=2` |
| `gate_accepted_current_is_the_effective_loiter` | `setpoint=(−597.576416,100.000000)` = `effective`, uploaded `(700.000000,0.000000)` |
| `gate_accepted_next_is_the_effective_land` | `next=(0.000000,0.000000)` = `effective`, uploaded LAND `(−100.000000,0.000000)` |
| `gate_accepted_advances_past_the_gate` | `advanced=1 loiter_seq=1 cycles=0` — the advance is PX4's reach test, not the harness's |
| `gate_accepted_loiter_item_still_carries_the_effective_centre` | `setpoint=(−597.576416,100.000000)` after the advance |
| `gate_refused_gate_is_the_current_item` | `current_seq=0 stored_nav_cmd=4501 live_nav_cmd=17` — the boundary acted at the gate, and the live item is the hold's loiter |
| `gate_refused_refused` | `valid=0 token=clearance_absent refused=1 finished=1` |
| `gate_refused_next_is_not_the_uploaded_land` | `next_valid=0 next=(nan,nan)` — the uploaded LAND was not handed on |
| `gate_refused_holds_at_the_boundary` | `type=2 prev_valid=0 next_valid=0 setpoint=(5000.000000,0.000000)` = the vehicle's own position, uploaded loiter `(700.000000,0.000000)` |
| `gate_refused_never_advances_to_land` | after 6 more cycles parked on the uploaded LAND item: `resumed_seq=0 resumed_type=2` |
| `granted`/`refused` `stored_pattern_unchanged` | `stored_lat=47.406295251241` = `uploaded_lat`, `stored_land_lat=47.399100678394` = `uploaded_land_lat` |

The last row in each block is the distinction round 2 established for the position branch and the gate
branch preserves: a refusal leaves the *stored* mission byte-for-byte as uploaded and refuses to *fly*
it.

One placement detail is load-bearing and was found by the mutation control, not by design. PX4's gate
reach test is a sign test on the projection of (vehicle − gate) onto (setpoint − gate), and if it says
the gate was reached, the *same cycle* activates the item behind it — whose position branch would then
have produced the triplet the checks read. The gate is therefore placed at 1200 m north, beyond both
candidate setpoints (the uploaded loiter centre at 700 m and the effective centre the geometry derives
at −597.58 m), so the test is negative whichever of the two the branch converted. The first version of
this scenario placed the gate at 300 m, and under the mutation the pre-fix branch converted the uploaded
centre at 700 m, the test turned positive, the mission advanced in the same cycle, and the setpoint
checks read the *next* item's product and passed. The scenario was rebuilt rather than kept, because a
check that passes for the wrong reason is not evidence.

### Mutation controls — both halves of the finding, removed separately

Two controls, each a deterministic one-site edit of `mission.cpp`
(`9abea71af29b3e3199f8aad219d26d108b4bd294295ffd018f539f83a3a02a27`), built and run by the same driver,
then reverted (`diff` against the pre-mutation copy confirmed). The mutant hashes are of the transformed
text recomputed from that baseline, not of a stored copy.

| Control | Edit | Mutant sha256 | Result |
|---------|------|---------------|--------|
| A | the gate branch's `applyPhase5LandingOverlay()` call and its refusal deleted | `f45c0e740bdad8f0615cd3581564960e046a669993b410af2b0792a71372ab72` | `SUMMARY checks=1256 failures=8` |
| B | the overlay call kept, `holdRefusedPhase5Landing(); return;` replaced with `(void)phase5_outcome;` | `a05f2f980ba90740aa494b5a38391dc5ac8eded075124e4749c26b52792f0fe6` | `SUMMARY checks=1256 failures=4` |

Control A is the finding itself, measured. The triplet the gate branch produced becomes the uploaded
pair — `gate_accepted_current_is_the_effective_loiter FAIL setpoint=(700.000000,0.000000)`,
`gate_accepted_next_is_not_the_uploaded_land FAIL next=(−100.000000,0.000000) uploaded_land=(−100.000000,0.000000)`
— and on the refused geometry the same branch hands the vehicle the uploaded LAND behind a refusal the
operator was told about: `gate_refused_next_is_not_the_uploaded_land FAIL next_valid=1
next=(−100.000000,0.000000)` with `gate_refused_holds_at_the_boundary FAIL type=2 prev_valid=0
next_valid=1 setpoint=(700.000000,0.000000)` — the round-2 G003-3 failure mode, reached through the gate
branch instead of the position branch.

Control B separates the finding's two halves: removing only the hold leaves the accepted half passing
and fails exactly the four refusal observations. Together the two controls say the accepted checks are
load-bearing for the overlay and the refused checks for the hold, not one for both.

### Suite counts and the round-3 gate run

`test/phase5_navigator_landing_binding_harness.cpp` is 3523 lines (sha256
`117bc370a8bc959c46c7d017deb782fef2f1d3bae3ef7de89b380067a6203d1c`) and emits **1256 uniquely-named
observations with 0 failures** (1204 before this round; the 52 added are the two gate scenarios);
`test/phase5_navigator_landing_binding_test.py` is 1346 lines (sha256
`7742445dd32b8831a5d9c5b186b2b9e3561d1e85e23d617c645f4794f79326bf`) and 42 tests, including
`test_a_gate_prefixed_mission_flies_the_effective_targets_behind_the_gate` and
`test_a_refused_gate_prefixed_mission_holds_instead_of_flying_the_uploaded_landing`. The observation
contract grew by the two declared suffix groups `GATE_ACCEPTED_SUFFIXES` and `GATE_REFUSED_SUFFIXES`,
which are what fail the suite if a gate scenario is dropped or renamed rather than shrinking coverage
silently. The full module runs `Ran 42 tests … OK`; `mission.cpp` at the run is
`9abea71af29b3e3199f8aad219d26d108b4bd294295ffd018f539f83a3a02a27`.

The gate run for this round:

```
cwd:      /home/raychill/FixedWing_Vision_Landing
argv:     python3 scripts/verify_phase5.py --evidence-dir outputs/phase5_g003_evidence/gate_branch_rework
started:  2026-09-30T03:09:20Z
EXIT=0
```

`aggregate_acceptance.accepted` is **true** with **no** reasons, `continuing_waiver_fingerprint.matches`
is **true**, `evidence_bundle.complete` is **true**, and `phase5_coverage.passed` is true.
`report.json` sha256 `b20e927d1519a159a811f6d9fa34809756910921636cedcecaa44b8eaf73942c`. This round wrote
into a **new** evidence directory, so nothing from rounds 1 or 2 was overwritten by it.

| Phase 5 entrypoint | Exit | Ran | Fail/Err |
|--------------------|------|-----|----------|
| `phase5_00_phase5_landing_geometry_native_conformance_test` | 0 | 20 | 0 / 0 |
| `phase5_01_phase5_landing_geometry_snapshot_test` | 0 | 12 | 0 / 0 |
| `phase5_02_phase5_mission_overlay_snapshot_test` | 0 | 10 | 0 / 0 |
| `phase5_03_phase5_navigator_landing_binding_test` | 0 | 42 | 0 / 0 |
| `phase5_04_phase5_session_record_snapshot_test` | 0 | 16 | 0 / 0 |

100 Phase 5 tests, 0 failures, 0 errors. The underlying suites are unchanged from round 2:
`px4_phase3_ground_alignment_state` is still exit 1 with the same three reviewed waiver failures
(`waived_failures_still_visible`), every other entrypoint 0.

### Validation limits for this round

* **Host-only, as before.** Every tape is a host build of the production navigator driven through
  `NavigatorMode::run()`. The scenario's vehicle position, mission upload, estimator captures and
  parameter block are supplied by the harness; the decisions read from them are taken by production
  code. No simulator, airframe, radio link or real aircraft was involved, and none of this is evidence
  about how a vehicle would fly.
* **The gate placement is a construction of the test, not a property of the fix.** The argument that
  the accepted setpoint checks are about the gate branch rests on the vehicle being positioned so PX4's
  reach test keeps the gate current; a real flight that reached the gate in the same cycle would have
  the position branch produce the triplet instead. That is *also* safe — the position branch takes the
  same decision — but it is a different code path, and this suite does not claim to have driven it in
  the same cycle.
* **Only one gate geometry was driven.** A gate-prefixed upload with the loiter and LAND items in a
  different order (LAND before the loiter), or with the gate not immediately before the loiter, is not
  covered. The index-matched overlay argues they are inert, and `next_mission_items_index` was written
  for exactly that generality, but no scenario exercises it.
* **Control A's mutant text is reproducible, not retained.** The mutant hash is of the baseline with
  the recorded replacement applied; the mutated file itself was written, run, and reverted, so the tape
  is the only artifact of it. Control B's is likewise.
* **The refusal's operator-visible text is still not observed on this path.** The alarm the mode manager
  raises is checked by event id, and the reason the log carries is a token the harness cannot read out
  of a host build; `holdRefusedPhase5Landing()`'s `mavlink_log_critical` call is the same one the
  position branch makes, which is the argument that it is produced, not an observation that it was.
* **`gate_refused_never_advances_to_land` is bounded, not exhaustive.** It drives 6 cycles parked on
  the uploaded LAND item after the mission has finished. A fall-through that took longer than that to
  appear would not be caught; the mission is ended (`finished=1`) and the plan is locked, so no code
  path is known that would resume it.

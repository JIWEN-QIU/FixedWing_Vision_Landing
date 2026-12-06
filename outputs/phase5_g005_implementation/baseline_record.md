# G005 Phase 5 implementation — baseline lock (step 1)

Task: `5ddd7441-99dc-4946-b2f4-f7a14e4ce1af` (goal G005, revision 94).
Authority: Bridge execution-phase confirmation receipt, approval_id `7e285a83-fd8d-4abd-8b1a-d5045d58da4a`,
plan_digest `6766b8b53a9005d28355a70bde59cc838a930817bf0b99cfb69427b8d1e59989`.

This record is the pre-change reference the step-11 differential is measured against. It was taken
**before any source file in this repository was modified**. Every hash below was recomputed from the
working tree at capture time, not copied from a prior document.

## 1. Workspace

| | |
|---|---|
| Repo root | `/home/raychill/FixedWing_Vision_Landing` |
| Branch | `master` |
| Root `Makefile` | absent (confirmed); `PX4-Autopilot/Makefile` exists |
| Firmware build cwd | `/home/raychill/FixedWing_Vision_Landing/PX4-Autopilot` |

## 2. Reviewed source hashes (sha256, pre-change)

| sha256 | path |
|---|---|
| `e4a5444b4ce55a9e94f207cb4059baa474e79455668214d0a2c0ccf69cbcd895` | `PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/Phase5Rollout.h` |
| `c48a894d55a4f2dd37a0b5dc2f779e2ee6c197a3e3d6b665447e1e218d27aeba` | `PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/Phase5Rollout.cpp` |
| `9c382c965a479be7d1b201990d156a1b274f2dcf5bcbef7e24f0758607c72bbe` | `PX4-Autopilot/src/modules/fw_att_control/fw_wheel_controller.h` |
| `c70e9d8dbd33f2103393ad3ff55ce411133b59bb74ffafea224be6098599e0cd` | `PX4-Autopilot/src/modules/fw_att_control/fw_wheel_controller.cpp` |
| `27b0cbe385373c183facbf1c98ab57b886a1979d17b487e3079c95c65bcd3c88` | `PX4-Autopilot/src/modules/fw_att_control/FixedwingAttitudeControl.hpp` |
| `b7e25e8497619ca1c591ce00ed9bd6b7ffd60a9bebe4796ec44a8e0143807039` | `PX4-Autopilot/src/modules/fw_att_control/FixedwingAttitudeControl.cpp` |
| `a3a23032eb5a867b1271c35c27126865b563c6bd43fed43f088eb2ec453b98ab` | `PX4-Autopilot/src/modules/fw_mode_manager/FixedWingModeManager.cpp` |
| `368e64068d237d4350378e30048dcda9a5722a0fe6ccc595ce4cdcf244ee5888` | `PX4-Autopilot/msg/FixedWingRunwayControl.msg` |
| `b6308fc837587e617fd08594c022c99eb5bfbec99c62e0163239d0abcfd12915` | `PX4-Autopilot/msg/LandingGearWheel.msg` |
| `cf925b38074169db448c812b1efe0796dc13d0ec2908f612fc6f00c028bc88a2` | `PX4-Autopilot/msg/Phase5RolloutStatus.msg` |
| `b0994c92303e83aac18be8960cda9ab1e46be38f237040f2f726313484ada263` | `PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/CMakeLists.txt` |
| `f286ec19f9dafcabfe82fe4d6ec296ad737a34eeb9f47cb3b7b74348f7b85f04` | `PX4-Autopilot/src/modules/fw_att_control/CMakeLists.txt` |

Pinned suites that must keep passing unmodified:

| sha256 | path |
|---|---|
| `1baf5fa2fcd04d6a48b26e55118edd61bd3226d503c1b45d9c085bddccdf7ed8` | `PX4-Autopilot/test/phase5_rollout_snapshot_test.py` |
| `7f39128dc81e6cf98b620315a7b9d73adf94c4bfe8807684a7db71e2a1d4825e` | `PX4-Autopilot/test/phase5_neutral_reset_composition_test.py` |
| `862c9193dc01eb8515f608d06956ce0e6b7b301f9ddea7ca4182e4645734c37a` | `PX4-Autopilot/test/phase5_evidence_validity_state_test.py` |
| `a442dc537cb29933401cbb7bba1650b5c1b0fabc1bdde9ce619ad8b0e6ce72d3` | `PX4-Autopilot/test/phase5_landing_full_chain_test.py` |
| `8dad1048a8ae76ee18e8f5a91f0e3a277d6e6c2c655f946dd6ead25c8ced426f` | `PX4-Autopilot/test/phase5_navigator_landing_binding_harness.cpp` |

Full pre-change copies of every source the implementation touches are in
`outputs/phase5_g005_implementation/baseline/` with their own `baseline_manifest.txt`.

## 3. SDF triad (pre-change, unchanged by a build)

| part | sha256 |
|---|---|
| `phase3_steerable_plane.sdf.jinja` | `99030aeb70d17cf09c5d31153475f418dc7fcbca2b84a9bb2e735a8edb1b5bd3` |
| `phase3_steerable_plane.sdf` | `833e52ef4b7f76b7dfe272445f27af248862640b0a6ae501465a183ed6449df3` |
| `.last_generated` / combined | `833e52ef…` / **`8e894adefd10e5bf38ba64cf03c4e66e3aafbb4590ced42227c345aa219f158f`** |

`.sdf == .last_generated`, so `jinja_gen.py` regeneration during a build is byte-identical and a
`make` does not shift the triad.

## 4. Pre-change test battery (`outputs/phase5_g005_implementation/pre_change/`)

cwd for every command below: `/home/raychill/FixedWing_Vision_Landing/PX4-Autopilot`,
argv `[python3, test/<name>.py]`.

| suite | ran | result |
|---|---|---|
| `phase5_rollout_snapshot_test` | 19 | OK |
| `phase5_neutral_reset_composition_test` | 20 | OK |
| `phase5_landing_full_chain_test` | 27 | OK |
| `phase5_navigator_landing_binding_test` | 55 | OK |
| `phase5_evidence_admission_test` | 34 | OK |
| `phase5_evidence_validity_state_test` | 27 | OK |
| `phase5_landing_geometry_snapshot_test` | 12 | OK |
| `phase5_landing_fault_snapshot_test` | 16 | OK |
| `phase5_session_record_snapshot_test` | 16 | OK |
| `phase5_mission_overlay_snapshot_test` | 10 | OK |
| `phase3_ground_alignment_protocol_test` | 4 | OK |
| `phase3_ground_alignment_state_test` | 27 | **FAILED (failures=3)** — the exact G001 waiver |

### G001 waiver signature (must be byte-identical after implementation)

```
{"ran": 27, "failures": 3, "errors": 0, "skips": 0}
```

The three failing test ids, captured verbatim:

```
FAIL: test_front_contact_plane_matches_the_measured_rear_contact_depth (__main__.GroundAlignmentStateTest)
FAIL: test_front_steer_mapping_preserves_the_verified_phase3_sign (__main__.GroundAlignmentStateTest)
FAIL: test_phase4_passive_trace_is_built_and_sdf_is_synchronized (__main__.GroundAlignmentStateTest)
```

No other pre-change failure exists. A new failure or a new drift blocks; the existing exact G001
signature is preserved and is not expanded.

## 5. Constraints discovered while scoping the implementation (from the shipped tests)

These are the reasons several implementation choices are forced; they are recorded here because they
are pre-change facts, not implementation decisions.

1. `Phase5Rollout.h`'s include set is pinned to exactly `{"<cmath>", "<cstdint>", '"Phase5Rollout.h"'}`,
   so nothing may be added as a new include and no new header may be introduced. Any Phase 5 registry
   facility must live inside `Phase5Rollout.h`.
2. Files matching `Phase5*.cpp/.h/.hpp/.msg` under the runway dir and `msg/` are Phase 5-owned and are
   scanned (comment-stripped) for Phase 3 message names, `GroundAlignment::`, `acceptRequest`, and the
   Phase 3 vision-rule names. New Phase 5 code must not restate any of them.
3. `Phase5Rollout.cpp` is scanned for `throttle`, `airspeed`, `pitch`, `flap`, `elevator`,
   `attitude_sp`, `atan2`, `sinf`, `cosf`, `wrap_pi`, `matrix::`, `Eulerf`. None may appear, comments
   included.
4. `apply_phase5_rollout_wheel_control`'s body may write exactly
   `wheel_steering_enabled`, `wheel_steering_heading_rad`, `wheel_steering_neutral` on `control` — the
   provenance stamping therefore has to sit at its call sites, not inside it.
5. `FixedwingModeManager::update_phase5_rollout` must keep exactly one
   `Phase5Evidence::evaluate(admission, now, _phase5_evidence_state)` before exactly one
   `Phase5Rollout::evaluate(inputs, now, _phase5_rollout_state)`; `inputs.evidence_*` must be exactly the
   five pinned verdict copies; `inputs.wheel_consumer_heartbeat_us` must be assigned once from
   `_landing_gear_wheel_sub.get().timestamp` after `_landing_gear_wheel_sub.update()`. Additive
   statements with other names are permitted.
6. `Phase5Rollout.h`'s harness include set, the snapshot harness's `EXPECTED_CHECKS`/`EXPECTED_VALUES`,
   the composition harness's `DECLARED_CHECKS`, and the full-chain harness's 61 checks are all compared
   for equality. No existing suite may be modified, so new coverage has to be additive in new files and
   must not change any existing `Verdict` output on the existing scenarios.
7. The full-chain scenario runs a **vision cycle before the first wheel `Run()`** and never calls
   `FixedwingAttitudeControl::init()`; `full_chain_vision_takes_the_wheel` asserts visual ownership on
   that cycle. Therefore a consumer registration that only completes in `init()` or in `Run()` would
   refuse that cycle and break an unmodifiable suite. Registration must complete in the consumer's
   constructor.
8. `phase3_ground_alignment_state_test.py` asserts `_wheel_ctrl.reset_integrator();` appears in the
   neutral block of `FixedwingAttitudeControl.cpp`. The existing neutral branch must be left in place.

## 6. Attribution

Historical attribution of the pre-existing reviewed baseline remains `attribution_uncertain`; this
record claims only the current verified state, and attributes no historical change to any goal.

# G005-ROS-HANDOFF-FRESHNESS — rework record

Task: `5ddd7441-99dc-4946-b2f4-f7a14e4ce1af`
Plan: `plan-5ddd7441-99dc-4946-b2f4-f7a14e4ce1af-eab36e16`
Prompt: `prompt-5ddd7441-99dc-4946-b2f4-f7a14e4ce1af`
Finding: `G005-ROS-HANDOFF-FRESHNESS [major]`
Date: 2026-10-05

## 1. The finding

Verbatim from the review envelope:

> Phase3 transport 缓存最后一条 PX4 状态，bridge 每 0.1 秒重发缓存值；Phase5 gate 却把每次 ROS 收件时间当作新证据。重复重发旧的 handoff_eligible=true 状态可使超过 0.5 秒的交接证据重新开门。已用当前门控代码复现。应在 Phase5 自有通路校验不会被重播刷新的 PX4 证据，并增加旧状态重复重发的回归测试；不得修改冻结的 Phase3 路径。

Locations named: `ros_ws/src/phase5_landing_heading/scripts/phase5_landing_heading_gate.py:82`,
`ros_ws/src/phase5_landing_heading/scripts/phase5_heading_gate.py:262`.

The mechanism is real and is a property of the frozen Phase 3 bridge, not a Phase 5 bug in
isolation: `ground_alignment_bridge.py:189` re-publishes `status_observation()` on a 0.1 s
timer. After the handoff completes the bridge stops sending requests, so `last_sequence`,
`bridge_reason` and every PX4-derived field freeze, and the JSON bytes on
`/phase3_ground_alignment_bridge/status` become **byte-identical from one cycle to the next,
forever**. A freshness bound measured from the local ROS receipt time then proves only that
the publisher process is alive.

## 2. Reproduction, before and after

`/tmp/r3_repro/before_after.py` drives both policies with byte-identical inputs. The pre-fix
path is reproduced by removing only the corroboration step the fix added between the
eligibility check and the open, so the comparison is not against a remembered copy of the
module. Inputs: the frozen post-handoff Phase 3 payload, and a Phase 5 bridge status whose
`px4_status_age_sec` was stamped at MAVLink frame-parse time.

```
=== A: a real handoff, then only the Phase 3 publication loop runs ===
--- pre-fix policy (as reviewed) ---
  t=0.01 (PX4 genuinely alive)      open=1  reason=handoff_observed
  first close                       NEVER CLOSED
  after 3600 s of replay            open=1  reason=handoff_observed  age=0.0
  reset() + one replayed frame      open=1  reason=handoff_observed
--- post-fix policy ---
  t=0.01 (PX4 genuinely alive)      open=1  reason=handoff_observed
  first close                       t=0.51 reason=px4_status_evidence_stale
  after 3600 s of replay            open=0  reason=px4_status_evidence_stale  age=0.0
  reset() + one replayed frame      open=0  reason=px4_status_evidence_missing

=== B: the Phase 5-owned channel is what decides it ===
  Phase 3 handoff alone, no Phase 5 status yet   open=0  reason=px4_status_evidence_missing
  + a fresh Phase 5 PX4 observation              open=1  reason=handoff_observed
```

Three properties of the pre-fix policy are visible: an hour of replay never closes the gate;
the operator `reset()` escape hatch is defeated by a single replayed frame (a stale handoff is
re-labelled as a new observation); and `px4_handoff_eligible=true` alone is sufficient, so a
handoff that ended before a reboot can be replayed into control authority. The post-fix run
closes at `t=0.51` - one publication cycle after PX4 went quiet - and `reset()` now yields
`px4_status_evidence_missing` until a real PX4 frame arrives.

## 3. Why the fix could not be built on the Phase 3 topic

Every design that stays inside the Phase 3 status was evaluated and rejected:

| Design | Why it fails |
|---|---|
| Require the payload to change | After handoff the bytes are frozen, so the gate would starve Phase 5 permanently - a fail-closed bug traded for a fail-open one. |
| Edge-trigger the latch on the receipt of an eligible status | The attacker supplies the edge by re-delivering the frame; the local receipt stamp is exactly the thing being forged. |
| Use a PX4 timestamp or counter from the Phase 3 JSON | `status_observation()` exposes 13 keys and none of them carries a PX4 publication stamp, sequence, or counter. |
| Give the gate its own MAVLink transport | `SO_REUSEADDR` lets two sockets bind 14541 and the datagrams split between them; the Phase 5 bridge would silently lose frames. Unsafe. |
| Edit the Phase 3 bridge to publish a stamp | The Phase 3 path is frozen by the plan constraint and by `FROZEN_PHASE3_SHA256`. |
| Add a configuration knob | No knob can make a replayable channel unreplayable; a knob would only let an operator choose the hole. |

The one signal that survives all of the above is already on the Phase 5 side. The operator
requirement supplement (`operator_decision:3ba76e33-f545-46b4-b963-d2624a9353fd`) pre-authorized
exactly this: "**允许增加 Phase 5 专属证据入口，而且必须与 Phase 3 起飞请求通路隔离。**"

## 4. The rule

`Phase5LandingMavlinkTransport.poll_status` stamps `received_monotonic_sec` only when it
parses a real MAVLink frame; a cache re-serve never moves it
(`phase5_landing_mavlink.py:217,219`). `Phase5LandingHeadingBridge` republishes the derived
age as `px4_status_age_sec` on its own `~status` topic every 0.1 s
(`phase5_landing_heading_bridge.py:354-356`), recomputed on its own timer independent of the
gate. Replaying the Phase 3 topic cannot move that number.

`Phase5HeadingGate.evaluate()` now requires **two** keys before opening, in this order:

1. the existing Phase 3 handoff decision - unparseable / non-object / missing nonce /
   `status_age_sec > handoff_status_max_age_sec` / not eligible / boot nonce changed - all
   unchanged, and all evaluated **first**, so a Phase 3 fault still reports a Phase 3 reason;
2. the Phase 5 corroboration (`_corroboration`), which requires the Phase 5 status to be
   present, parseable, to carry `px4_status_age_sec`, to name a valid non-zero `px4_boot_nonce`
   **equal to the Phase 3 one**, and for `published_age + (now - receipt)` to be within
   `px4_status_max_age_sec`.

The age is `published_age + elapsed_since_receipt`, not the published value alone, so the
bound keeps running between the Phase 5 bridge's own publications and cannot be held open by
re-reading one stale Phase 5 status. Both channels derive their nonce from
`GroundAlignment::_boot_nonce` (`FixedWingModeManager.cpp:3479-3480`), so the equality check is
meaningful and a PX4 reboot closes the gate even if both bridges keep re-publishing.

New reasons, all fail-closed: `PX4_STATUS_MISSING`, `PX4_STATUS_INVALID`, `PX4_STATUS_STALE`,
`PX4_BOOT_NONCE_MISMATCH` (tokens `px4_status_evidence_missing` / `_invalid` / `_stale` /
`_boot_nonce_mismatch`). A phase-3-only condition can no longer open the gate under any
configuration.

## 5. The new edge, and why the cycle is benign

The gate now subscribes one more read-only topic:

```
gate →(gated guidance)→ bridge →(status, carrying px4_status_age_sec)→ gate
```

Both edges are `queue_size=1` `String` topics. The cycle is benign because the bridge
recomputes its status on its own 0.1 s `rospy.Timer`, not in response to anything the gate
publishes; `px4_status_age_sec` is a function of the transport's parse stamp and the local
clock only, so it is gate-independent. Removing the gate from the graph changes the bridge's
status not at all. The gate subscribes the bridge's `~status`, which is a Phase 5-owned topic
(`/phase5/phase5_landing_heading_bridge/status`) - the only Phase 3 topic the Phase 5 chain
touches remains the read-only `/phase3_ground_alignment_bridge/status`.

The wrapper passes the raw bytes and its receipt time to `observe_px4_status` and decides
nothing: it contains no `json.loads`, so the corroboration policy exists in exactly one place
(the pure module), and `evaluate()` remains the only thing consulted before a publish.

## 6. Changes

| File | Change |
|---|---|
| `scripts/phase5_heading_gate.py` | New `PX4_STATUS_AGE_KEY`, four `GateReason` members + tokens + texts, `GateConfig.px4_status_max_age_sec=0.5`, `GateDecision.px4_status_age_sec`, `observe_px4_status()`, `px4_status_age_sec()`, `_px4_published_age_sec()`, `_corroboration()`; `reset()` and `_config_is_valid()` extended; docstring section 22-63. |
| `scripts/phase5_landing_heading_gate.py` | New `~px4_status_topic` + `~px4_status_max_age_sec` params, one subscriber, one callback, two status fields. |
| `launch/phase5_landing_heading.launch` | The two new gate parameters, with the reason they exist. |
| `tests/test_phase5_heading_gate.py` | `GatePhase5CorroborationTest` (12 tests) incl. the reviewed attack replayed for 36000 cycles; 52 tests total. |
| `tests/test_phase5_landing_heading_wiring.py` | Two new tests: the gate reads the Phase 5 bridge status (topic equality with the bridge's `~status` resolution, Phase 5-owned, bound 0.5), and the wrapper hands the payload over undecoded. |

Nothing under `ros_ws/src/px4_interface/` or the Phase 3 launch surface was touched; the four
`FROZEN_PHASE3_SHA256` digests are unchanged (recomputed on disk, §7).

## 7. Verification (host-side only)

* `ros_ws/src/phase5_landing_heading`: 133 tests, all pass (was 131) -
  `PYTHONPATH=/opt/ros/noetic/lib/python3/dist-packages /usr/bin/python3 -m unittest discover -s tests -p 'test_phase5*.py'`
* The four frozen Phase 3 sources recomputed against `FROZEN_PHASE3_SHA256`: all four match
  (semantic_adapter, ground_alignment_bridge, ground_alignment_mavlink, runway_vision_node).
* `scripts/verify_phase5.py --evidence-dir outputs/phase5_g005_rework_r2_ros_handoff_freshness_acceptance`
  exits 0. From `report.json`:
  * `aggregate_acceptance = {"accepted": true, "reasons": []}`
  * `continuing_waiver_fingerprint.matches = true`, with
    `px3_state_raw_exit_code_nonzero = true` and the three waived Phase 3 baseline failures
    still listed in `waived_failures_still_visible` - the waiver was neither widened nor
    consumed.
  * All 16 discovered Phase 5 modules ran and passed. In this package the gate's own evidence
    bundle records: heading gate 52, wiring 40, lifecycle 15, bridge/adapter contract 10,
    Phase 3 isolation 16.

Boundary, unchanged by this rework and restated so it is not read as more than it is: these are
host-side software tests. Per the standing plan constraint, "软件测试通过不等于 SITL 或实机验收，
本计划不授权启动这些操作" - no SITL, Gazebo, roscore, `catkin_make` or aircraft operation was
started, and none is authorized by this record. The Phase 5 MAVLink endpoints (14581/14541) and
the second PX4 MAVLink instance remain deployment wiring outside this goal's authorization, and
`PX4 landed` remains an estimated state, not physical tyre contact.

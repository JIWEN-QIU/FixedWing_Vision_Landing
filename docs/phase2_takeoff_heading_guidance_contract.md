# Phase 2 Takeoff Heading Guidance Contract

## Purpose and boundary

Phase 2 exposes an actuator-free handoff for the later Phase 3 integration:

```text
Camera -> RunwayState -> Takeoff Heading Guidance -> GuidanceCommand
```

`GuidanceCommand` is a **Phase 3 input**. It communicates an image/runway-relative heading recommendation and its evidence context. It is not a vehicle, simulator, steering, or actuator command.

This contract preserves the manifest-backed accepted Phase 1 baseline as a separate regression path. In particular, it does not alter the Phase 1 controller, Gazebo-only ground-motion adapter, baseline launch, or baseline topic contract. Phase 2 uses a separate `/phase2` namespace for its state and guidance stages; the existing vision producer remains in `/runway_vision`.

The implementation sources of truth are [the runway-state contract](../ros_ws/src/runway_state_estimator/scripts/runway_state.py) and [the guidance contract](../ros_ws/src/fixedwing_visual_guidance/scripts/takeoff_heading_guidance.py). [The isolated launch](../ros_ws/src/bringup/launch/phase2_takeoff_heading_guidance.launch) shows the current Phase 2 composition.

## Current isolated-launch surface

The following names are the resolved ROS adapter surface when `phase2_takeoff_heading_guidance.launch` is used. They document the current isolated launch only; they do not choose a Phase 3 execution interface.

| Stage | Resolved name | Type | Meaning |
| --- | --- | --- | --- |
| Camera input | `/front_camera/image_raw` | `sensor_msgs/Image` | Default camera-image input to the included vision launch. |
| Camera-to-observation output | `/runway_vision/interface_valid` | `std_msgs/Bool` | Vision interface validity. |
| Camera-to-observation output | `/runway_vision/heading_error_deg` | `std_msgs/Float32` | Signed image/runway-relative heading error, in degrees. |
| Camera-to-observation output | `/runway_vision/lateral_error_runway_half_width` | `std_msgs/Float32` | Signed lateral context, normalized by runway half-width. |
| Camera-to-observation output | `/runway_vision/confidence` | `std_msgs/Float32` | Vision quality value. |
| Camera-to-observation output | `/runway_vision/heading_error_source` | `std_msgs/String` | Heading-evidence source label. |
| Camera-to-observation output | `/runway_vision/image_age_ms` | `std_msgs/Float32` | Image age, in milliseconds. |
| RunwayState | `/phase2/runway_state_estimation/state` | `std_msgs/String` | JSON-encoded `RunwayState`. |
| RunwayState diagnostics | `/phase2/runway_state_estimation/{valid,quality,freshness,stability,lateral_stability,validity_reason,lateral_edge_risk}` | `Bool`, `Float32`, or `String` | JSON fields republished as diagnostics. |
| GuidanceCommand | `/phase2/takeoff_heading_guidance/guidance_command` | `std_msgs/String` | JSON-encoded `GuidanceCommand`, for Phase 3 to consume. |

The state-estimation adapter consumes the six `/runway_vision/*` observation names above by default. The guidance adapter receives `/phase2/runway_state_estimation/state` explicitly. The Phase 2 launch reuses an already-running `/runway_vision` producer by default; `start_vision:=true` is only for an isolated session that has no other vision launch, preventing duplicate node/topic ownership. See [the estimator adapter](../ros_ws/src/runway_state_estimator/scripts/runway_state_estimation.py), [the guidance adapter](../ros_ws/src/fixedwing_visual_guidance/scripts/takeoff_heading_guidance_node.py), and [the vision launch](../ros_ws/src/runway_vision/launch/vision.launch).

## RunwayState schema

`RunwayState` has `schema_version: 2` and is JSON-encoded by the current adapter. Version 2 is the narrowly approved Phase 3 safety revision: it adds independent lateral stability and does not change heading mapping, availability, signs, limits, or smoothing.

| Field | Units or allowed values | Contract |
| --- | --- | --- |
| `heading_error_deg` | degrees, finite number or `null` | Positive means the inferred runway direction is right of image center. |
| `lateral_error_runway_half_width` | runway half-widths, finite number or `null` | Positive means the inferred runway center is right of image center. This is risk context, not a centerline-tracking request. |
| `heading_units` | `degrees` | Required heading unit declaration. |
| `positive_heading_convention` | `runway_direction_right_of_image_center` | Required heading-error sign declaration. |
| `positive_lateral_convention` | `runway_center_right_of_image_center` | Optional diagnostic lateral sign declaration; absent or malformed values do not gate heading guidance. |
| `quality` | finite number or `null` | Source confidence after finite-value qualification. |
| `source` | non-empty string or `unknown` | Heading-evidence source. |
| `freshness` | `fresh`, `stale`, or `missing` | Based on image age and the configured age limit (default 0.5 s). |
| `stability` | `stable`, `unstable`, or `unknown` | Heading-evidence stability. A stable result requires two consecutive fresh, valid observations with finite heading errors and the same non-empty heading source. |
| `lateral_stability` | `stable`, `unstable`, or `unknown` | Independent lateral evidence. `stable` requires two fresh, valid, finite, non-zero same-sided lateral observations whose change is at most `stable_lateral_delta_half_width` (default 0.10 runway half-width). It never gates heading validity. |
| `valid` | boolean | Heading-evidence validity. |
| `validity_reason` | string | Reason for validity or invalidity. |
| `lateral_edge_risk` | `none`, `caution`, `high`, or `unknown` | Lateral edge-risk annotation. |

The default lateral-risk thresholds are 0.60 (caution) and 0.85 (high) runway half-widths by absolute magnitude. These annotations do not affect `RunwayState.valid`.

### RunwayState invalid behavior

`valid` is `false` with the corresponding `validity_reason` when the vision interface is not explicitly valid, the observation is stale or missing, heading error is unavailable, quality is unavailable or below the configured minimum, heading source is unavailable, or heading evidence is not yet stable. The first otherwise-qualified observation is `stability: "unknown"` and `validity_reason: "heading_evidence_unavailable"`; it cannot be used until a compatible consecutive observation establishes `stable`. Missing or stale lateral evidence never changes heading freshness, stability, or validity; it yields `lateral_edge_risk: "unknown"`.

## Takeoff Heading Guidance and GuidanceCommand schema

Takeoff Heading Guidance accepts only a compatible, valid `RunwayState`. It requires schema version 2, degree units, and the declared heading sign convention. It maps heading error to a visual correction as follows:

1. Multiply `heading_error_deg` by `heading_to_correction_ratio` (default `1.0`).
2. Bound the result to the absolute `max_visual_correction_deg` (default `12.0` degrees).
3. If a previous available correction exists, exponentially smooth toward the bounded result with `smoothing_factor` (default `0.35`, clamped to `[0, 1]`).
4. Bound the final correction again to the same maximum.

`GuidanceCommand` has `schema_version: 2` and is JSON-encoded by the current adapter. Version-1 producers and consumers reject this revision fail-closed.

| Field | Units or allowed values | Contract |
| --- | --- | --- |
| `available` | boolean | Whether a heading recommendation is available. |
| `availability_reason` | `ok` or reason string | Explains availability or unavailability. |
| `heading_error_deg` | degrees or `null` | The underlying signed runway heading error used for the recommendation. |
| `visual_correction_deg` | degrees or `null` | Signed, bounded visual heading recommendation. |
| `correction_units` | `degrees` | Unit declaration for `visual_correction_deg`. |
| `positive_correction_convention` | `rightward_image_alignment_correction` | Positive correction is a rightward image-alignment correction. |
| `target` | `reduce_runway_heading_error_to_zero` | The sole Phase 2 guidance target. |
| `source`, `quality`, `freshness`, `stability`, `lateral_stability`, `lateral_edge_risk` | copied diagnostic context | Context from the input state; it does not change the heading mapping. |
| `edge_recovery_authorized` | boolean | True only for high risk with stable signed lateral evidence and a correction toward the runway center; it is a semantic authorization, not a lateral measurement. |

The heading-error and correction signs match: a positive heading error produces a positive visual correction before any configured scaling, limit, or smoothing. For example, with default configuration and no previous correction, `heading_error_deg: 3.0` produces `visual_correction_deg: 3.0`; `-3.0` produces `-3.0`.

### Guidance unavailable behavior

`available` is `false` and both degree fields are `null` when the state is missing, malformed, schema-incompatible, unit- or convention-incompatible, has an unknown heading source, is invalid, not fresh, not stable, lacks a finite heading error or quality, or has incoherent configuration. Schema version is exactly the non-boolean integer `2`, and a valid state must declare `validity_reason: "ok"`. The ratio and maximum are finite and non-negative; smoothing is finite and within `[0, 1]`. A negative `heading_to_correction_ratio` is rejected rather than reversing the stated sign convention. For invalid ratio, maximum, or smoothing parameters, the ROS adapter still passes its latest fresh state to the pure builder, which emits `guidance_configuration_invalid`. The ROS adapter also treats a state that has not arrived, or has exceeded its configured state timeout (default 0.75 s), as missing. It clears the saved correction after an unavailable result, so a later available state starts without prior-correction smoothing.

## Lateral-risk treatment and downstream arbitration

Lateral data remains non-gating for Phase 2 heading output. Missing or stale lateral input is normalized to `lateral_edge_risk: "unknown"` by the estimator without affecting heading freshness, stability, or validity. Malformed lateral-error or lateral-risk input is likewise normalized to `unknown` by guidance, without becoming a schema-availability gate. `lateral_error_runway_half_width` and `lateral_edge_risk` cannot change `GuidanceCommand.available`, `visual_correction_deg`, its sign, or its target. Only `edge_recovery_authorized` can permit a new Phase 3 request at high risk, and only with stable signed inward evidence; otherwise Phase 3 may retain exactly the prior valid request only within its configured short timeout.

This boundary intentionally excludes centerline tracking from Phase 2.

## Deliberately not selected

Phase 2 does not select a PX4 or MAVROS topic, mode, setpoint, actuator command, body-frame mapping, or world-frame mapping. It also does not define an execution transport, modify a PX4 controller, or add a simulator-motion path. Those decisions remain downstream of the `GuidanceCommand` handoff.

## Preservation and namespace checks

Phase 1 remains the accepted Gazebo-only baseline and can continue to run through [the baseline launch](../ros_ws/src/bringup/launch/align_baseline.launch). Its `/runway_clean_controller/*` and `/runway_ground_motion_assist/*` path is not part of the Phase 2 graph. The Phase 2 launch namespaces its estimator and guidance nodes beneath `/phase2`, preventing those stages from sharing the baseline controller names; it consumes the existing `/runway_vision/*` observations rather than replacing the vision producer.

## Verification evidence

The pure contract tests cover sign preservation, raw heading-error handoff, bounding and smoothing, unavailable state handling, malformed-state rejection, lateral non-interference, high-risk conflict reporting, state validity, freshness, consecutive-evidence stability, and lateral-risk annotation behavior:

```sh
cd ros_ws/src/runway_state_estimator && python3 -m unittest discover -s tests -p 'test_*.py'
cd ros_ws/src/fixedwing_visual_guidance && python3 -m unittest discover -s tests -p 'test_*.py'
```

These tests validate contract semantics only. They do not validate vehicle motion or select any downstream execution interface.

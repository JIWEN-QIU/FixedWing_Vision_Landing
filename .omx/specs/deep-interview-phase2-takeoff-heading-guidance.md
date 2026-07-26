# Phase 2: Takeoff Heading Guidance

## Metadata

- Interview profile: standard
- Context: brownfield
- Context snapshot: `.omx/context/phase2-takeoff-heading-guidance-20260718T141537Z.md`
- Interview summary: `.omx/interviews/phase2-takeoff-heading-guidance-20260718T141537Z.md`
- Requirements status: clarified for architecture planning; no implementation authorized by this artifact

## Intent

Refactor the accepted and already-validated Phase 1 heading-correction logic into a fixed-wing-appropriate flight-guidance abstraction. The objective is to replace Gazebo-only `steer_cmd` semantics, not to re-validate runway perception, error estimation, or the usefulness of error-based heading correction.

## Desired outcome

Define the Phase 3 input contract:

`Camera -> RunwayState -> Takeoff Heading Guidance -> GuidanceCommand`

`GuidanceCommand` communicates a runway-heading recommendation and its quality/safety context. It is the output of Phase 2 and the input to Phase 3 PX4 integration. It is not an actuator, steering, PWM, Gazebo-motion, PX4, or MAVROS command.

## Module boundaries

| Module | Responsibility | Must not do |
| --- | --- | --- |
| `runway_vision` | Continue providing the Phase 1-proven image-derived runway observations. | Re-validate or redesign perception as part of Phase 2; define flight-control actions or use Gazebo motion semantics. |
| `runway_state_estimation` | Package existing perception/error results as a stable, time-qualified runway state: signed relative heading misalignment, source/quality, freshness, and lateral edge-risk information. | Infer a global aircraft heading without flight-control attitude information; command aircraft motion. |
| `takeoff_heading_guidance` | Re-express the reusable Phase 1 error-to-correction logic as a signed numerical guidance recommendation with continuity/limiting semantics and lateral-risk context. | Track the centerline, publish `steer_cmd`, command steering/actuators, resolve flight-control safety arbitration, or bind to PX4/MAVROS. |
| PX4 interface (Phase 3) | Later translate an already-defined GuidanceCommand into an actual selected PX4/MAVROS execution path. | Be chosen or implemented in Phase 2. |

## GuidanceCommand semantic contract

Required semantic fields, without prescribing a ROS message or PX4 interface:

- **Signed relative heading error:** whether the aircraft is left/right of runway direction and by how many degrees.
- **Signed recommended heading correction:** a numerical angular recommendation derived from the heading error; it is a visual guidance recommendation, not a steering command.
- **Availability and quality:** valid/invalid, freshness, confidence/source, and stability qualification.
- **Lateral edge-risk indication:** risk/constraint information only. It never changes the heading target, signs, or correction angle, and never becomes centerline tracking.

If heading recommendation and edge-risk indication conflict, both are reported unchanged. The consumer owns arbitration.

## Controller evolution

### Retain as guidance concepts

- Heading-error definition and left/right sign convention.
- Error-to-guidance-recommendation mapping.
- Stable consecutive-evidence qualification.
- Freshness, invalid-input, and source-loss handling.
- Guidance-level smoothing, limiting, and continuity semantics.

### Refactor into GuidanceCommand semantics

- Rename and reinterpret all retained parameters in visual-guidance terms.
- Move state qualification and runway-state formation behind `runway_state_estimation` where appropriate.
- Replace `steer_cmd` with a signed angular guidance recommendation whose meaning does not depend on Gazebo turning authority.
- Express limits as bounded guidance recommendations, not simulated turning authority.

### Remove from the Phase 2 path

- `steer_cmd` output and its scale.
- Gazebo motion adapter coupling and its parameters.
- Model-motion assumptions and simulation-specific values.
- Experiment-tuned fixed gains/boosts whose meaning depends on Gazebo response.
- Any direct centerline-following correction.

## Non-goals

- PX4/MAVROS integration or selection of a transport, topic, mode, or setpoint type.
- PX4 controller modification, actuator/PWM control, or replacement of PX4.
- Re-validating Phase 1 perception, error estimation, or the effectiveness of error-based heading correction.
- Gazebo aircraft-motion control or flight-effect validation in the Phase 2 path.
- Full autonomous takeoff, real-aircraft deployment, landing guidance, landing, flare, and centerline tracking.

## Decision boundaries

OMX may choose module/message implementation details that preserve the semantic contract, existing project conventions, and testability. It must not choose a real PX4/MAVROS control interface, make lateral information alter the heading command, or remove/change the accepted Phase 1 baseline without an explicit future decision.

## Testable acceptance criteria

1. The Phase 2 path is structurally `Camera -> RunwayState -> Takeoff Heading Guidance -> GuidanceCommand`; GuidanceCommand is explicitly documented as the Phase 3 PX4-integration input and has no dependency on `runway_ground_motion_assist`, `steer_cmd`, or Gazebo model-motion interfaces.
2. GuidanceCommand replaces the Phase 1 `steer_cmd` semantic with a signed numerical heading-correction recommendation, exposes the underlying signed relative heading state, and carries explicit availability/quality semantics.
3. Heading output becomes unavailable for stale, missing, unstable, or invalid visual direction evidence.
4. Lateral information is emitted only as edge-risk/constraint context; no test may show it changing the heading correction, target, or sign.
5. A conflict test proves that an outward-pointing heading recommendation and edge-risk indication are emitted together without in-layer arbitration.
6. Guidance-level continuity/limiting behavior is preserved as a controller concept and documented without importing Phase 1 Gazebo-specific tuning values.
7. Phase 2 verification checks abstraction semantics and separation from Gazebo; it does not repeat Phase 1 perception/effectiveness validation or test aircraft motion. The Phase 1 Gazebo motion-adapter chain remains separately runnable and regressable without being repurposed as the Phase 2 execution path.
8. No PX4/MAVROS transport, mode, topic, setpoint, actuator, or internal-controller behavior is selected or implemented.

## Brownfield evidence and terminology ledger

- `README.md`, `BASELINE_NOTES.md`, and `SIMULATION_RUNBOOK.md`: Phase 1 is a Gazebo-only baseline and defers real PX4 guidance.
- `ros_ws/src/runway_state_estimator/README.md`: Phase 1 placeholder; Phase 2 supplies its role definition.
- `ros_ws/src/px4_interface/README.md`: Phase 1 placeholder; Phase 3 retains interface selection.
- `ros_ws/src/fixedwing_visual_guidance/scripts/runway_clean_controller.py`: contains Phase 1-proven heading/error/stability and error-to-correction logic plus non-portable `steer_cmd`, lateral-boundary, and Gazebo-tuned behavior. Phase 2 separates these categories rather than re-validating the former.
- `ros_ws/src/runway_vision/models/fixed_wing_vm_bundle/VISUAL_CONTROL_INTERFACE.md`: documents image-space heading and lateral signals. Its old centerline-centering interpretation is superseded for Phase 2 by the agreed lateral edge-risk-only semantic.

## Recommended next workflow

Use `$ralplan` to turn this architecture contract into a phased implementation and test plan. The plan must retain Phase 1 as a regression baseline and defer all PX4/MAVROS execution decisions to Phase 3.

# px4_interface Phase 3 Ground Alignment bridge

`ground_alignment_bridge.py` is the only Phase 3 ROS execution boundary. It
subscribes to the frozen `/phase2/takeoff_heading_guidance/guidance_command`
JSON topic and sends only the project custom `GROUND_ALIGNMENT_REQUEST` MAVLink
message. Normal GCS-link liveness is provided by QGC; the optional transport
heartbeat defaults off. It has no MAVROS, Offboard, RC, PWM, actuator, Gazebo,
or ground-truth dependency.

The bridge fails closed until it receives a current PX4-owned
`GROUND_ALIGNMENT_STATUS` handshake and a deployment-calibrated
`calibrated_yaw_sign` of `+1` or `-1`. It converts a valid Phase 2 visual
correction into `target_ground_heading_rad_ned`; raw visual angle fields are
never serialized across the PX4 boundary. `lateral_edge_risk=high` fails closed
unless the version-2 `edge_recovery_authorized` semantic is true: fresh, stable
signed visual evidence must prove that the unchanged visual correction points
toward the runway centre. Otherwise, for only the configured short timeout, it
may retain the exact immutable request that was already constructed and sent.
That retained request keeps its original target, boot nonce, session, sequence,
timestamp, risk, and authorization fields; it is not regenerated from current
heading or the high-risk message. After expiry there is no request.

The launch defaults the sign to `0`, deliberately disabling execution. A SITL
configuration must set the verified sign and point `dialect_xml` at the same
PX4 checkout that built the flight stack. The dialect is generated locally in
the temporary directory from that XML so its custom message CRC matches PX4.

The real-hardware entrypoint is
`bringup/phase3_ground_alignment_real.launch`. It requires explicit UDP
router endpoints and a calibrated sign, and defaults `request_tx_enabled` to
`false` so initial hardware bring-up is receive-only.
See `docs/phase3_hardware_migration.md` before enabling request transmission.

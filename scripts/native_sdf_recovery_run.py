#!/usr/bin/env python3
"""Fail-closed native SDF recovery entry point.

The default command is an offline dry run.  ``--execute-live`` is the sole
opt-in path to :meth:`Conductor.run_live`; its reviewed adapters are built only
after every static identity and configuration gate has passed.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import time
from pathlib import Path

from native_sdf_recovery.conductor import Conductor, ConductorConfig
from native_sdf_recovery.contracts import ContractViolation, StopReason
from native_sdf_recovery.processes import LaunchRequest, canonical_endpoint_key


_FROZEN_TRIAD = (
    ("phase3_steerable_plane.sdf.jinja", "0567539ca941cd1f7a2d0965d9950c731d9f7775ff7ab21e28a10a48572c544f"),
    ("phase3_steerable_plane.sdf", "f495eb4e00aea92a0815f2e0f6a79c3198e81f64b0b9fc69daeb95f19228bd37"),
    ("phase3_steerable_plane.sdf.last_generated", "f495eb4e00aea92a0815f2e0f6a79c3198e81f64b0b9fc69daeb95f19228bd37"),
)

# Fixed predeclared names for the frozen project model and runway.  The passive
# recorder refuses an observed name outside this dictionary rather than adding
# identities at runtime.
_CONTACT_COLLISION_NAMES = (
    "phase3_steerable_plane::base_link::base_link_collision",
    "phase3_steerable_plane::rotor_puller::rotor_puller_collision",
    "phase3_steerable_plane::front_wheel_link::front_wheel_collision",
    "phase3_steerable_plane::left_rear_wheel_link::left_rear_wheel_collision",
    "phase3_steerable_plane::right_rear_wheel_link::right_rear_wheel_collision",
    "asphalt_plane::link::collision",
    "ground_plane::link::collision",
)
_CONDUCTOR_ENDPOINT = "udpin:127.0.0.1:14550"
_PX4_LOCAL_GCS_LISTENER_PORT = 18570
_LAUNCH_READY_MAX_SECONDS = 60.0
_LAUNCH_READY_POLL_SECONDS = 0.2


def _verify_frozen_triad(px4_root: Path) -> str:
    model_dir = px4_root / "Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/phase3_steerable_plane"
    observed = []
    for name, expected in _FROZEN_TRIAD:
        try:
            digest = hashlib.sha256((model_dir / name).read_bytes()).hexdigest()
        except OSError as error:
            raise ContractViolation("frozen SDF triad is unreadable") from error
        if digest != expected:
            raise ContractViolation("frozen SDF triad hash mismatch")
        observed.append(digest)
    if observed[1] != observed[2]:
        raise ContractViolation("frozen generated SDF artifacts differ")
    return hashlib.sha256(("\n".join(observed) + "\n").encode("ascii")).hexdigest()


def _verify_current_triad(px4_root: Path, *, require_generated_sync: bool = True) -> str:
    """Compute the combined SHA-256 of the three triad files as they are on disk."""
    model_dir = px4_root / "Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/phase3_steerable_plane"
    observed = []
    for name in ("phase3_steerable_plane.sdf.jinja", "phase3_steerable_plane.sdf", "phase3_steerable_plane.sdf.last_generated"):
        try:
            digest = hashlib.sha256((model_dir / name).read_bytes()).hexdigest()
        except OSError as error:
            raise ContractViolation("current SDF triad is unreadable") from error
        observed.append(digest)
    if require_generated_sync and observed[1] != observed[2]:
        raise ContractViolation("current generated SDF artifacts differ")
    return hashlib.sha256(("\n".join(observed) + "\n").encode("ascii")).hexdigest()


def _load_json(path: Path, label: str) -> dict[str, object]:
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as error:
        raise ContractViolation(f"cannot load {label}") from error
    if not isinstance(value, dict):
        raise ContractViolation(f"{label} must be a JSON object")
    return value


def _require_existing_applied_trace_publisher(px4_root: Path) -> None:
    """Prove that the exact Gazebo plugin build exports the passive topic."""
    library = px4_root / "build/px4_sitl_default/build_gazebo-classic/libgazebo_mavlink_interface.so"
    try:
        binary = library.read_bytes()
    except OSError as error:
        raise ContractViolation("existing Gazebo MAVLink interface build is unavailable") from error
    if b"~/phase4/applied_sequence" not in binary:
        raise ContractViolation("existing Gazebo MAVLink interface build lacks the passive applied trace topic")


def _live_result(args: argparse.Namespace, conductor: Conductor, parser: argparse.ArgumentParser) -> int:
    required = (
        args.triad_sha256, args.launch_cwd, args.px4_command, args.px4_rootfs,
        args.rootfs_journal, args.run_rootfs_archive, args.px4_sim_model,
        args.mission_manifest, args.evidence_config, args.mavlink_endpoint,
        args.expanded_sha256, args.monitor_config, args.gzserver, args.ros_api_plugin,
        args.roscore, args.observer_python, args.launch_shim_dir, args.repository_id,
    )
    if not all(required):
        parser.error(
            "--execute-live requires --triad-sha256, --launch-cwd, --px4-command, "
            "--px4-rootfs, --rootfs-journal, --run-rootfs-archive, --px4-sim-model, "
            "--mission-manifest, --evidence-config, --monitor-config, --mavlink-endpoint, "
            "--expanded-sha256, --gzserver, --ros-api-plugin, --roscore, --observer-python, --launch-shim-dir, and --repository-id"
        )
    if args.run_kind == "stock" and args.stock_entitlement_index is None:
        parser.error("stock --execute-live requires --stock-entitlement-index")
    if args.mavlink_endpoint != _CONDUCTOR_ENDPOINT:
        parser.error("--mavlink-endpoint must be exactly udpin:127.0.0.1:14550; UDP 18570 is PX4's local GCS listener only")

    request = LaunchRequest(
        tuple(args.px4_command), cwd=args.launch_cwd,
        environment={"PX4_SYS_AUTOSTART": args.px4_sys_autostart, "PX4_SIM_MODEL": args.px4_sim_model},
    )
    try:
        # This is the complete static launch gate.  Nothing below it may import
        # pymavlink, bind an endpoint, or instantiate a live adapter.
        conductor.prepare_live(request)
        try:
            actual_triad = _verify_frozen_triad(args.launch_cwd)
        except ContractViolation:
            # SDF hypothesis groups intentionally modify the triad.  Fall back
            # to current-disk verification; the reservation's planned-after
            # digests are the authority for correctness.
            if args.run_kind != "project" or not args.triad_sha256:
                raise
            actual_triad = _verify_current_triad(args.launch_cwd)
        if args.triad_sha256 != actual_triad:
            raise ContractViolation("frozen SDF triad identity mismatch")
        from native_sdf_recovery.mission import (
            load_fixture, load_manifest, validate_mission_geometry,
            verify_readback, verify_source_identity,
        )
        manifest = load_manifest(args.mission_manifest)
        if not all(isinstance(manifest.get(key), str) and manifest[key] for key in (
            "upload_wire_sha256", "expected_readback_sha256",
        )):
            raise ContractViolation("mission_identity_mismatch")
        verify_source_identity(args.fixture, manifest)
        try:
            expanded_fixture = args.mission_manifest.parent / str(manifest["expanded_fixture"])
            expanded_sha256 = hashlib.sha256(expanded_fixture.read_bytes()).hexdigest()
        except (KeyError, OSError) as error:
            raise ContractViolation("mission_identity_mismatch") from error
        if args.expanded_sha256 != expanded_sha256:
            raise ContractViolation("mission_identity_mismatch")
        if not validate_mission_geometry(load_fixture(expanded_fixture), manifest):
            raise ContractViolation("mission_geometry_invalid")
        evidence_config = _load_json(args.evidence_config, "live evidence configuration")
        monitor_config = _load_json(args.monitor_config, "live monitor configuration")
        from native_sdf_recovery.native_launch import NativeLaunchSpec
        from native_sdf_recovery.runtime_evidence import LiveEvidencePolicy
        from native_sdf_recovery.runtime_observer import ObserverRuntimeSpec
        prefix = "gazebo-classic_"
        if not args.px4_sim_model.startswith(prefix):
            raise ContractViolation("PX4_SIM_MODEL must use the gazebo-classic_ prefix")
        model = args.px4_sim_model[len(prefix):]
        launch_spec = NativeLaunchSpec(
            tuple(args.px4_command), request.environment, model, args.launch_cwd,
            args.gzserver, args.ros_api_plugin, args.launch_shim_dir,
        )
        launch_spec.validate()
        _require_existing_applied_trace_publisher(args.launch_cwd)
        policy = LiveEvidencePolicy(
            **{key: int(evidence_config[key]) for key in (
                "max_trace_read_bytes", "max_trace_records", "ulog_min_bytes", "ulog_max_candidates",
                "max_host_receive_skew_ns", "max_residual_ns", "association_window_ns",
                "max_transport_trace_read_bytes", "max_transport_trace_records",
            )},
            max_abs_roll_pitch_rad=float(evidence_config["max_abs_roll_pitch_rad"]),
            minimum_model_z_m=float(evidence_config["minimum_model_z_m"]),
            max_gazebo_sample_age_seconds=float(evidence_config["max_gazebo_sample_age_seconds"]),
            liftoff_height_gain_m=float(evidence_config["liftoff_height_gain_m"]),
            liftoff_dwell_seconds=float(evidence_config["liftoff_dwell_seconds"]),
            groundtruth_min_speed_m_s=float(evidence_config["groundtruth_min_speed_m_s"]),
            groundtruth_max_position_residual_m=float(evidence_config["groundtruth_max_position_residual_m"]),
        )
        policy.validate()
        max_polls = int(monitor_config["max_polls"])
        poll_interval_seconds = float(monitor_config["poll_interval_seconds"])
        passive_messages = int(monitor_config["passive_telemetry_messages"])
        if max_polls <= 0 or poll_interval_seconds <= 0 or passive_messages <= 0:
            raise ContractViolation("monitor configuration requires positive finite bounds")
        if max_polls * poll_interval_seconds > 120.0:
            raise ContractViolation("monitor observation budget exceeds the authorized 120 seconds")
        if float(monitor_config.get("mavlink_receive_seconds", 0.0)) != 0.2 or int(monitor_config.get("mavlink_attempts", 0)) != 100:
            raise ContractViolation("startup heartbeat budget must remain the reviewed 20 seconds (100 x 0.2)")
        if args.observer_max_wall_seconds < max_polls * poll_interval_seconds + 30.0:
            raise ContractViolation("observer wall bound must cover the observation budget plus startup allowance")
        observer_spec = ObserverRuntimeSpec(
            args.roscore, args.observer_python, Path(__file__).resolve().with_name("native_sdf_recovery_ros_recorder.py"),
            model, args.run_id, args.evidence_dir / "gazebo_trace.jsonl", args.observer_max_wall_seconds,
            contact_recorder=Path(__file__).resolve().with_name("native_sdf_recovery_gazebo_contacts.py"),
            gz=args.gzserver.with_name("gz"), contact_output=args.evidence_dir / "gazebo_contacts.jsonl",
            contact_raw_output=args.evidence_dir / "gazebo_contacts_raw.jsonl",
            max_records=policy.max_trace_records,
            contact_collision_names=_CONTACT_COLLISION_NAMES,
            applied_recorder=Path(__file__).resolve().with_name("native_sdf_recovery_gazebo_applied.py"),
            applied_output=args.evidence_dir / "gazebo_applied.jsonl",
            applied_raw_output=args.evidence_dir / "gazebo_applied_raw.jsonl",
        )
        observer_spec.validate()
    except (ContractViolation, KeyError, TypeError, ValueError) as error:
        parser.error(str(error))

    from native_sdf_recovery.clock_bridge import GROUNDTRUTH_POSITION_BRIDGE_CONTRACT
    from native_sdf_recovery.control import ControlSurface
    from native_sdf_recovery.evidence import StockEntitlement
    from native_sdf_recovery.live_mavlink import LazyPymavlinkTransport, PymavlinkEndpointObserver
    from native_sdf_recovery.mavlink_adapter import FrozenMission, MavlinkTimeouts, PassiveIncomingTimeline
    from native_sdf_recovery.monitor import ObservationMonitor, TraceObservation
    from native_sdf_recovery.native_launch import create_native_launch_shims
    from native_sdf_recovery.processes import ProcessManager, RootfsJournal
    from native_sdf_recovery.runtime_evidence import GazeboModelStateCallbacks, ULogCallbacks, finalize_dual_source_evidence
    from native_sdf_recovery.runtime_observer import RunOwnedObserverRuntime

    started_wall_ns = time.time_ns()
    timeline = PassiveIncomingTimeline(run_id=args.run_id)
    timeouts = MavlinkTimeouts(
        float(monitor_config.get("mavlink_receive_seconds", 1.0)), int(monitor_config.get("mavlink_attempts", 3)),
        float(monitor_config.get("gcs_heartbeat_period_seconds", 1.0)), int(monitor_config.get("prearm_healthy_samples", 5)),
    )
    lazy_transport = LazyPymavlinkTransport(
        args.mavlink_endpoint, target_system=1, target_component=1, timeouts=timeouts, timeline=timeline,
    )
    endpoint = PymavlinkEndpointObserver(lambda: lazy_transport.connection, udp_port=_PX4_LOCAL_GCS_LISTENER_PORT, receive_seconds=timeouts.receive_seconds)
    gazebo = GazeboModelStateCallbacks(observer_spec.output, run_id=args.run_id, policy=policy)
    ulog = ULogCallbacks(args.px4_rootfs, not_before_wall_ns=started_wall_ns, policy=policy)
    def passive_telemetry_poll(remaining_seconds: float) -> TraceObservation:
        lazy_transport.drain_passive_telemetry(max_messages=passive_messages, max_wait_seconds=remaining_seconds)
        reason = timeline.safety_reason
        return TraceObservation(safety_triggered=reason is not None, reason=reason or "")
    monitor = ObservationMonitor(
        ulog_readiness=ulog.readiness, gazebo_readiness=gazebo.readiness, ulog_trace=ulog.trace, gazebo_trace=gazebo.trace,
        max_polls=max_polls, poll_interval_seconds=poll_interval_seconds, passive_telemetry_poll=passive_telemetry_poll,
        max_wall_seconds=max_polls * poll_interval_seconds,
    )
    process = ProcessManager(enabled=True)
    observer_runtime = RunOwnedObserverRuntime(observer_spec, enabled=True)
    def prepare_launch() -> LaunchRequest:
        shims = create_native_launch_shims(launch_spec)
        return LaunchRequest(request.command, cwd=request.cwd, environment={**request.environment, "PATH": shims.path_environment(os.environ.get("PATH", ""))})
    def finalize_evidence() -> object:
        audit = finalize_dual_source_evidence(
            run_id=args.run_id, gazebo_trace=observer_spec.output, ulog_root=args.run_rootfs_archive,
            ulog_not_before_wall_ns=started_wall_ns, evidence_directory=args.evidence_dir,
            px4_timeline=timeline, policy=policy,
            contact_trace=observer_spec.contact_output if args.run_kind == "project" else None,
            contact_raw_trace=observer_spec.contact_raw_output if args.run_kind == "project" else None,
            applied_trace=observer_spec.applied_output if args.run_kind == "project" else None,
            applied_raw_trace=observer_spec.applied_raw_output if args.run_kind == "project" else None,
        )
        if audit.artifact.get("clock_mapping_contract") != GROUNDTRUTH_POSITION_BRIDGE_CONTRACT:
            raise ContractViolation("clock mapping provenance is not the approved ULog-groundtruth bridge")
        return audit
    def record_prelaunch(bundle) -> None:
        archived = (
            (args.fixture, "source.plan"),
            (args.mission_manifest, "mission_manifest.json"),
            (expanded_fixture, "expanded_mission.json"),
            (args.evidence_config, "evidence_budget.json"),
            (args.monitor_config, "monitor_budget.json"),
        )
        archived_hashes = {}
        for source, name in archived:
            destination = bundle.copy_file_exclusive(source, name)
            archived_hashes[name] = hashlib.sha256(destination.read_bytes()).hexdigest()
        bundle.write_json_exclusive("run_identity.json", {
            "schema_version": 1, "run_id": args.run_id, "run_kind": args.run_kind,
            "frozen_triad_combined_sha256": actual_triad,
            "frozen_triad_files": dict(_FROZEN_TRIAD),
            "px4_command": list(request.command), "effective_environment": dict(request.environment),
            "mission": {"source_sha256": conductor.config.fixture_sha256, "expanded_sha256": expanded_sha256,
                        "upload_wire_sha256": manifest["upload_wire_sha256"], "expected_readback_sha256": manifest["expected_readback_sha256"]},
            "stock_entitlement_index": str(args.stock_entitlement_index) if args.stock_entitlement_index else None,
            "observer": {"roscore": str(args.roscore), "python": str(args.observer_python), "ros_api_plugin": str(args.ros_api_plugin),
                         "max_wall_seconds": args.observer_max_wall_seconds},
            "topology": {"conductor_endpoint": _CONDUCTOR_ENDPOINT, "px4_local_gcs_listener_port": _PX4_LOCAL_GCS_LISTENER_PORT,
                         "launch_ready_requires": ["same_owned_session", "stable_px4_descendant", "stable_listener"]},
            "phase_budgets": {"launch_ready_max_seconds": _LAUNCH_READY_MAX_SECONDS,
                              "launch_ready_poll_seconds": _LAUNCH_READY_POLL_SECONDS,
                              "startup_heartbeat_seconds": 20.0},
            "archived_input_sha256": archived_hashes,
        })
    entitlement = None
    if args.run_kind == "stock":
        entitlement = StockEntitlement(args.stock_entitlement_index, args.evidence_dir / "stock-arm-requested.json")
        expected_entitlement = StockEntitlement.default_shared_index(args.repository_id, conductor.config.fixture_sha256)
        if not args.stock_entitlement_index.is_absolute() or args.stock_entitlement_index != expected_entitlement:
            parser.error("stock entitlement index must be the canonical host-scoped repository/mission path")
        # Restart safety is a pre-launch condition: a consumed reference may
        # never be used to start another stock SITL in the hope of reaching Arm.
        if entitlement.is_consumed():
            parser.error("stock entitlement was already consumed")
    result = conductor.run_live(
        allow_live=True, request=request, process=process, control=ControlSurface(lazy_transport, enabled=True), observer=endpoint,
        rootfs=RootfsJournal(args.px4_rootfs, args.rootfs_journal, args.run_rootfs_archive),
        effective_config=process.verify_effective_environment, upload_payload=FrozenMission.from_manifest(manifest),
        verify_readback=lambda observed: verify_readback(observed, manifest), entitlement=entitlement,
        expanded_sha256=expanded_sha256, upload_wire_sha256=str(manifest["upload_wire_sha256"]), endpoint=conductor.config.lease_key,
        monitor=monitor, verify_hold=lazy_transport.verify_hold_heartbeat, observer_runtime=observer_runtime,
        verify_prearm_ready=lazy_transport.verify_prearm_ready,
        verify_observer_ready=lambda: gazebo.readiness().ready,
        finalize_evidence=finalize_evidence, prepare_launch=prepare_launch,
        readback_sha256=str(manifest["expected_readback_sha256"]),
        record_prelaunch=record_prelaunch,
    )
    print(result.value)
    # This only says the bounded acquisition/cleanup completed.  The following
    # ULog/Gazebo audit is still mandatory before any recovery decision.
    return 0 if result is StopReason.OBSERVATION_COMPLETE else 2


def main() -> int:
    parser = argparse.ArgumentParser(description="Validate or explicitly execute native SDF recovery; default is non-executing.")
    parser.add_argument("--fixture", type=Path, required=True)
    parser.add_argument("--evidence-dir", type=Path, required=True)
    parser.add_argument("--run-id", required=True)
    parser.add_argument("--execute-live", action="store_true", help="explicitly invoke the reviewed live conductor; never the default")
    parser.add_argument("--run-kind", choices=("stock", "project"), default="project")
    parser.add_argument("--triad-sha256", help="frozen SDF triad identity required for --execute-live")
    parser.add_argument("--launch-cwd", type=Path, help="PX4 checkout used by the direct native launcher")
    parser.add_argument("--px4-command", nargs="+", help="exact direct-native command, e.g. make px4_sitl gazebo-classic_plane")
    parser.add_argument("--px4-rootfs", type=Path, help="PX4 rootfs to quarantine for the live run")
    parser.add_argument("--rootfs-journal", type=Path, help="exclusive recovery-journal destination")
    parser.add_argument("--run-rootfs-archive", type=Path, help="run-owned archive destination for generated PX4 storage")
    parser.add_argument("--px4-sys-autostart", default="1030")
    parser.add_argument("--px4-sim-model", help="gazebo-classic_plane or gazebo-classic_phase3_steerable_plane")
    parser.add_argument("--mission-manifest", type=Path, help="reviewed manifest used to construct FrozenMission")
    parser.add_argument("--evidence-config", type=Path, help="reviewed immutable live-evidence configuration")
    parser.add_argument("--monitor-config", type=Path, help="reviewed monitor configuration; a live adapter remains externally injected")
    parser.add_argument("--mavlink-endpoint", help="required exact conductor endpoint: udpin:127.0.0.1:14550 (18570 remains PX4 local listener)")
    parser.add_argument("--expanded-sha256", help="reviewed expanded-fixture SHA-256 recorded at stock Arm")
    parser.add_argument("--stock-entitlement-index", type=Path, help="shared one-time stock entitlement index")
    parser.add_argument("--repository-id", help="canonical repository identity used to derive the stock entitlement path")
    parser.add_argument("--gzserver", type=Path, help="absolute Gazebo Classic gzserver executable for the read-only system-plugin shim")
    parser.add_argument("--ros-api-plugin", type=Path, help="absolute libgazebo_ros_api_plugin.so path")
    parser.add_argument("--roscore", type=Path, help="absolute roscore executable owned by this observer run")
    parser.add_argument("--observer-python", type=Path, help="absolute Python interpreter used only for the passive recorder")
    parser.add_argument("--observer-max-wall-seconds", type=float, default=150.0, help="finite passive recorder wall-time bound")
    parser.add_argument("--launch-shim-dir", type=Path, help="absent run-owned PATH overlay directory")
    args = parser.parse_args()
    digest = hashlib.sha256(args.fixture.read_bytes()).hexdigest()
    key = canonical_endpoint_key((args.mavlink_endpoint or _CONDUCTOR_ENDPOINT,), 1, 1, "http://127.0.0.1:11345", (14540, 14550, _PX4_LOCAL_GCS_LISTENER_PORT))
    config = ConductorConfig(args.run_id, args.fixture, digest, args.evidence_dir, key,
                             run_kind=args.run_kind, triad_sha256=args.triad_sha256 or "")
    conductor = Conductor(config)
    if args.execute_live:
        return _live_result(args, conductor, parser)
    result = conductor.dry_run()
    print(result.value)
    return 0 if result.value == "execution_disabled" else 2


if __name__ == "__main__":
    raise SystemExit(main())

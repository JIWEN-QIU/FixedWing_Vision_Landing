"""Fail-closed orchestration for one direct-native, dual-source-audited run."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import subprocess
import time
from typing import Callable

from .contracts import ContractViolation, RunState, StateMachine, StopReason
from .control import ControlSurface, EndpointObserver, verify_endpoint_exclusive
from .evidence import EvidenceBundle, StockEntitlement
from .mission import validate_source_fixture
from .monitor import ObservationMonitor, ObservationOutcome, ObservationTermination
from .processes import ControlLease, LaunchRequest, ProcessManager, RootfsJournal
from .runtime_observer import RunOwnedObserverRuntime


@dataclass(frozen=True)
class ConductorConfig:
    run_id: str
    fixture: Path
    fixture_sha256: str
    evidence_dir: Path
    lease_key: str
    run_kind: str = "project"
    target_system: int = 1
    target_component: int = 1
    triad_sha256: str = ""


class Conductor:
    """Owns the legal state transitions; adapters supply all live observations."""

    def __init__(self, config: ConductorConfig) -> None:
        self.config, self.state, self.bundle = config, StateMachine(), EvidenceBundle(config.evidence_dir)
        self._process_started = False
        self._mission_identity = {
            "expanded_sha256": "",
            "upload_wire_sha256": "",
            "readback_sha256": "",
        }
        self._launch_identity: dict[str, object] = {}

    def dry_run(self) -> StopReason:
        """Validate immutable prerequisites, then intentionally stop before SITL."""
        self.bundle.create()
        try:
            validate_source_fixture(self.config.fixture, self.config.fixture_sha256)
            self.bundle.append({"event": "fixture_validated", "state": self.state.state.value})
            with ControlLease(self.config.lease_key):
                self.state.transition(RunState.LEASED, "lease acquired for dry-run only")
                self.state.transition(RunState.ENDPOINTS_EXCLUSIVE, "no process or endpoint was started")
            self.bundle.append({"event": "execution_refused", "reason": StopReason.EXECUTION_DISABLED.value})
            self.state.transition(RunState.ARCHIVED_INCOMPLETE, "G1 does not execute SITL")
            self.bundle.seal_bundle(self._manifest(StopReason.EXECUTION_DISABLED), ("timeline.jsonl",))
            return StopReason.EXECUTION_DISABLED
        except ContractViolation:
            if self.state.state is not RunState.ARCHIVED_INCOMPLETE:
                self.state.transition(RunState.ARCHIVED_INCOMPLETE, "contract failure before execution")
            self.bundle.append({"event": "contract_failure"})
            self.bundle.seal_bundle(self._manifest(StopReason.CONTRACT_VIOLATION), ("timeline.jsonl",))
            return StopReason.CONTRACT_VIOLATION

    def consume_stock_entitlement(self, entitlement: StockEntitlement, *, expanded_sha256: str, upload_wire_sha256: str, endpoint: str) -> str:
        if self.config.run_kind != "stock":
            raise ContractViolation("stock entitlement is forbidden for a project run")
        if self.state.state is not RunState.READBACK_VERIFIED:
            raise ContractViolation("stock entitlement may be consumed only immediately before Arm")
        return entitlement.consume({
            "run_id": self.config.run_id, "source_sha256": self.config.fixture_sha256,
            "expanded_sha256": expanded_sha256, "upload_wire_sha256": upload_wire_sha256,
            "triad_sha256": self.config.triad_sha256, "wall_time": time.time(),
            "monotonic_ns": time.monotonic_ns(), "endpoint": endpoint, "state": "ARM_REQUESTED",
        })

    def prepare_live(self, request: LaunchRequest) -> None:
        """Validate the direct-native invocation without launching it.

        The CLI uses this seam before a deployment supplies real MAVLink and
        observation adapters to :meth:`run_live`.
        """
        request.validate()
        if self.config.run_kind not in {"stock", "project"}:
            raise ContractViolation("live run kind must be stock or project")
        if not self.config.triad_sha256:
            raise ContractViolation("live run requires a frozen SDF triad identity")

    def run_live(self, *, allow_live: bool, request: LaunchRequest, process: ProcessManager, control: ControlSurface,
                 observer: EndpointObserver, rootfs: RootfsJournal, effective_config: Callable[[], bool],
                 upload_payload: object, verify_readback: Callable[[object], bool], entitlement: StockEntitlement | None = None,
                 expanded_sha256: str = "", upload_wire_sha256: str = "", endpoint: str = "",
                 monitor: ObservationMonitor | None = None, verify_hold: Callable[[], bool] | None = None,
                 verify_prearm_ready: Callable[[], bool] | None = None,
                 verify_observer_ready: Callable[[], bool] | None = None,
                 observer_runtime: RunOwnedObserverRuntime | None = None,
                 finalize_evidence: Callable[[], object] | None = None,
                 prepare_launch: Callable[[], LaunchRequest] | None = None,
                 readback_sha256: str = "",
                 record_prelaunch: Callable[[EvidenceBundle], None] | None = None) -> StopReason:
        """Explicit G3 seam. No default CLI path can reach it; failures terminalize fail-closed."""
        if not allow_live:
            raise ContractViolation("live execution requires explicit G3 authorization")
        if monitor is None:
            raise ContractViolation("live execution requires an injected bounded observation monitor")
        if verify_hold is None:
            raise ContractViolation("live execution requires an injected HOLD verification adapter")
        self._mission_identity = {
            "expanded_sha256": expanded_sha256,
            "upload_wire_sha256": upload_wire_sha256,
            "readback_sha256": readback_sha256,
        }
        self.bundle.create()
        manager_started = False
        observer_runtime_started = False
        rootfs_prepared = False
        stop_reason = StopReason.INSUFFICIENT_EVIDENCE
        observation: ObservationOutcome | None = None
        terminalized = False
        finalization_supports_safety_completion = False
        try:
            if record_prelaunch is not None:
                record_prelaunch(self.bundle)
                self.bundle.append({"event": "immutable_run_identity_archived"})
            validate_source_fixture(self.config.fixture, self.config.fixture_sha256)
            with ControlLease(self.config.lease_key):
                self.state.transition(RunState.LEASED, "host-scoped lease acquired")
                if observer.port_owners():
                    raise ContractViolation("MAVLink or simulator endpoint is already owned")
                self.state.transition(RunState.ENDPOINTS_EXCLUSIVE, "port ownership preflight passed")
                rootfs.prepare()
                rootfs_prepared = True
                self.state.transition(RunState.STARTING_NATIVE_SITL, "rootfs quarantined")
                if observer_runtime is not None:
                    observer_runtime.start()
                    observer_runtime_started = True
                    self.bundle.append({"event": "passive_observer_started"})
                launch_request = prepare_launch() if prepare_launch is not None else request
                launch_request.validate()
                process.start(
                    launch_request,
                    stdout_path=self.bundle.directory / "native_stdout.log",
                    stderr_path=self.bundle.directory / "native_stderr.log",
                )
                manager_started = self._process_started = True
                try:
                    ready_snapshot = process.wait_launch_ready(listener_port=18570, max_seconds=60.0, poll_seconds=0.2)
                except (ContractViolation, OSError, ValueError) as error:
                    last_sample = getattr(process, "last_launch_sample", None)
                    ready_snapshot = {"phase": "launch_ready", "timeout": True, "detail": str(error),
                                      "last_sample": last_sample if isinstance(last_sample, dict) else self._process_snapshot_artifact(process, "launch_ready")}
                    self._launch_identity = {"launch_ready": ready_snapshot}
                    self._write_process_snapshot("process_launch_ready.json", ready_snapshot)
                    raise
                self._launch_identity = {"launch_ready": ready_snapshot}
                self._write_process_snapshot("process_launch_ready.json", ready_snapshot)
                self.bundle.append({"event": "launch_ready", "listener_port": 18570, "samples_required": 2})
                if observer_runtime is not None:
                    observer_runtime.start_contact_capture()
                    self.bundle.append({"event": "passive_contact_observer_started"})
                    observer_runtime.start_applied_capture()
                    self.bundle.append({"event": "passive_applied_observer_started"})
                if not effective_config():
                    raise ContractViolation("effective native PX4 configuration is not proven")
                self.state.transition(RunState.EFFECTIVE_CONFIG_VERIFIED, "effective config verified")
                control.heartbeat()
                self.state.transition(RunState.CONNECTED, "PX4 heartbeat received")
                verify_endpoint_exclusive(
                    observer, target_system=self.config.target_system, target_component=self.config.target_component,
                    check_port_owners=False,
                )
                self.state.transition(RunState.FOREIGN_GCS_CLEAR, "three heartbeat periods are GCS-clean")
                control.upload_fixture(upload_payload)
                self.state.transition(RunState.FIXTURE_UPLOADED, "immutable fixture upload acknowledged")
                if not verify_readback(control.readback_fixture()):
                    raise ContractViolation("mission read-back identity mismatch")
                self.state.transition(RunState.READBACK_VERIFIED, "read-back identity verified")
                if observer_runtime is not None:
                    # Contact discovery is a pre-Arm evidence gate, but it must
                    # not consume PX4's bounded startup-heartbeat window.
                    observer_runtime.wait_contact_topic_verified()
                    observer_runtime.wait_applied_topic_verified()
                if verify_observer_ready is None or not verify_observer_ready():
                    raise ContractViolation("Gazebo simulation-time observer is not proven before Arm")
                if verify_prearm_ready is None or not verify_prearm_ready():
                    raise ContractViolation("PX4 pre-Arm health is not proven")
                if self.config.run_kind == "stock":
                    if entitlement is None:
                        raise ContractViolation("stock run requires a pre-Arm entitlement store")
                    self.consume_stock_entitlement(entitlement, expanded_sha256=expanded_sha256, upload_wire_sha256=upload_wire_sha256, endpoint=endpoint)
                self.state.transition(RunState.ARM_REQUESTED, "pre-Arm gates and entitlement recorded")
                control.arm()
                self.state.transition(RunState.ARMED, "arm acknowledged")
                control.auto_mission()
                self.state.transition(RunState.AUTO_MISSION, "AUTO.MISSION acknowledged")
                self.state.transition(RunState.OBSERVING, "read-only evidence collection")
                observation = monitor.observe()
                self.bundle.append({
                    "event": "observation_complete",
                    "termination": observation.termination.value,
                    "reason": observation.reason,
                    "polls": observation.polls,
                    "flight_state": observation.flight_state.value,
                })
                stop_reason = self.terminalize(
                    control,
                    landed=observation.safe_to_disarm,
                    hold_verified=verify_hold,
                    observation_complete=observation.termination is ObservationTermination.COMPLETE,
                )
                terminalized = self.state.state in {RunState.DISARMED, RunState.DISARM_SKIPPED_AIRBORNE}
        except ContractViolation as error:
            self.bundle.append({"event": "contract_failure", "detail": str(error)})
            stop_reason = StopReason.CONTRACT_VIOLATION
        except Exception as error:
            self.bundle.append({"event": "observation_failure", "detail": str(error)})
            stop_reason = StopReason.INSUFFICIENT_EVIDENCE
        finally:
            if self.state.state is RunState.OBSERVING:
                # An adapter exception may bypass the monitor's own fail-closed
                # outcome. It still gets an explicit HOLD request and the same
                # read-only PX4 heartbeat verification used for normal exits.
                self.bundle.append({"event": "observation_failure", "detail": "monitor did not return a terminal outcome; verifying HOLD"})
                stop_reason = self.terminalize(control, landed=False, hold_verified=verify_hold)
            if manager_started:
                self._cleanup_live(process, rootfs, observer_runtime if observer_runtime_started else None)
            elif rootfs_prepared:
                if observer_runtime_started:
                    observer_runtime.terminate_owned()
                rootfs.restore()
                if self.state.state is RunState.STARTING_NATIVE_SITL:
                    self.state.transition(RunState.PROCESS_STOPPED, "launcher did not establish an owned process")
                    self.state.transition(RunState.STORAGE_RESTORED, "rootfs journal restored")
            if manager_started and self.state.state is RunState.STORAGE_RESTORED and finalize_evidence is not None:
                try:
                    finalization = finalize_evidence()
                    finalization_supports_safety_completion = bool(
                        getattr(finalization, "supports_safety_completion", False)
                    )
                    if (
                        observation is not None
                        and observation.termination is ObservationTermination.SAFETY_TRIGGER
                        and finalization_supports_safety_completion
                    ):
                        stop_reason = StopReason.OBSERVATION_COMPLETE
                    self.bundle.append({"event": "dual_source_evidence_finalized"})
                except Exception as error:
                    self.bundle.append({"event": "evidence_finalization_failed", "detail": str(error)})
                    stop_reason = StopReason.INSUFFICIENT_EVIDENCE
            self._seal_live(
                stop_reason, observation, terminalized,
                finalization_supports_safety_completion=finalization_supports_safety_completion,
            )
        return stop_reason

    def terminalize(self, control: ControlSurface, *, landed: bool, hold_verified: bool | Callable[[], bool], observation_complete: bool = False) -> StopReason:
        """Bounded semantic safety sequence; process cleanup remains an outer finally duty."""
        if self.state.state is not RunState.OBSERVING:
            raise ContractViolation("terminalization requires an observing run")
        self.state.transition(RunState.STOP_REQUESTED, "terminal stop requested")
        try:
            control.hold()
            if callable(hold_verified):
                hold_verified = hold_verified()
            if not hold_verified:
                raise ContractViolation("HOLD was not verified before timeout")
            self.state.transition(RunState.HOLD_CONFIRMED, "HOLD verified")
        except Exception:
            self.state.transition(RunState.HOLD_FAILED, "HOLD failure or timeout")
            return StopReason.SAFETY_STOP_TIMEOUT
        if not landed:
            self.state.transition(RunState.DISARM_SKIPPED_AIRBORNE, "airborne state not safe for disarm")
            return StopReason.OBSERVATION_COMPLETE if observation_complete else StopReason.INSUFFICIENT_EVIDENCE
        try:
            control.disarm()
            self.state.transition(RunState.DISARMED, "disarm acknowledged")
            return StopReason.INSUFFICIENT_EVIDENCE
        except ContractViolation:
            self.state.transition(RunState.DISARM_FAILED, "disarm failure")
            return StopReason.SAFETY_STOP_TIMEOUT

    def _cleanup_live(self, process: ProcessManager, rootfs: RootfsJournal,
                      observer_runtime: RunOwnedObserverRuntime | None = None) -> None:
        try:
            if self.state.state in {RunState.EFFECTIVE_CONFIG_VERIFIED, RunState.CONNECTED, RunState.FOREIGN_GCS_CLEAR,
                                    RunState.FIXTURE_UPLOADED, RunState.READBACK_VERIFIED, RunState.ARMED,
                                    RunState.AUTO_MISSION}:
                self.state.transition(RunState.STOP_REQUESTED, "implicit finally stop")
            before_cleanup = self._process_snapshot_artifact(process, "before_cleanup")
            self._launch_identity["before_cleanup"] = before_cleanup
            self._write_process_snapshot("process_before_cleanup.json", before_cleanup)
        finally:
            # Process termination is never contingent on evidence collection.
            try:
                process.terminate_owned()
            finally:
                process.finalize_capture()
            if self.state.state is RunState.STOP_REQUESTED:
                self.state.transition(RunState.PROCESS_STOPPED, "control terminalization unavailable")
            elif self.state.state in {RunState.STARTING_NATIVE_SITL, RunState.HOLD_CONFIRMED, RunState.HOLD_FAILED, RunState.DISARMED, RunState.DISARM_FAILED, RunState.DISARM_SKIPPED_AIRBORNE}:
                self.state.transition(RunState.PROCESS_STOPPED, "owned process cleanup")
        try:
            after_cleanup = self._process_snapshot_artifact(process, "after_cleanup")
            self._launch_identity["after_cleanup"] = after_cleanup
            self._write_process_snapshot("process_after_cleanup.json", after_cleanup)
        finally:
            try:
                if observer_runtime is not None:
                    observer_runtime.terminate_owned()
            finally:
                rootfs.restore()
                if self.state.state is RunState.PROCESS_STOPPED:
                    self.state.transition(RunState.STORAGE_RESTORED, "rootfs journal restored")

    def _process_snapshot_artifact(self, process: ProcessManager, phase: str, *, error: Exception | None = None) -> dict[str, object]:
        if error is not None:
            return {"phase": phase, "snapshot_failure": str(error)}
        snapshot = getattr(process, "snapshot", None)
        if not callable(snapshot):
            return {"phase": phase, "snapshot_failure": "process manager has no snapshot adapter"}
        try:
            return {"phase": phase, "snapshot": snapshot()}
        except Exception as snapshot_error:
            return {"phase": phase, "snapshot_failure": str(snapshot_error)}

    def _write_process_snapshot(self, name: str, value: dict[str, object]) -> None:
        if self.bundle.directory.is_dir():
            self.bundle.write_json_exclusive(name, value)

    def _seal_live(
        self, stop_reason: StopReason, observation: ObservationOutcome | None, terminalized: bool,
        *, finalization_supports_safety_completion: bool = False,
    ) -> None:
        if self.bundle.seal.exists():
            return
        complete = (
            observation is not None
            and (
                observation.termination is ObservationTermination.COMPLETE
                or (
                    observation.termination is ObservationTermination.SAFETY_TRIGGER
                    and finalization_supports_safety_completion
                )
            )
            and terminalized
            and self.state.state is RunState.STORAGE_RESTORED
        )
        if complete:
            try:
                self.bundle.require_dual_source(additional=self._transport_artifact_names())
            except ContractViolation as error:
                self.bundle.append({"event": "evidence_incomplete", "detail": str(error)})
                complete = False
        if self.state.state is RunState.STORAGE_RESTORED:
            self.state.transition(
                RunState.ARCHIVED if complete else RunState.ARCHIVED_INCOMPLETE,
                "dual-source observation completed" if complete else "live run requires dual-source review",
            )
        if self.state.state is RunState.ARCHIVED:
            required = ("timeline.jsonl", "native_stdout.log", "native_stderr.log", "process_launch_ready.json", "process_before_cleanup.json", "process_after_cleanup.json", "ulog.ulg", "gazebo_trace.jsonl", "clock_mapping.json", *self._transport_artifact_names())
            self.bundle.seal_bundle(
                self._manifest(stop_reason),
                required,
            )
            self._package_evidence()
            return
        self._seal_incomplete(stop_reason)

    def _seal_incomplete(self, stop_reason: StopReason) -> None:
        if self.bundle.seal.exists():
            return
        if self.state.state is RunState.STORAGE_RESTORED:
            self.state.transition(RunState.ARCHIVED_INCOMPLETE, "live run requires dual-source review")
        elif self.state.state is RunState.STARTING_NATIVE_SITL:
            self.state.transition(RunState.PROCESS_STOPPED, "launch failed before process identity was established")
            self.state.transition(RunState.STORAGE_RESTORED, "rootfs recovery is pending")
            self.state.transition(RunState.ARCHIVED_INCOMPLETE, "launch failure")
        elif not self._process_started and self.state.state is not RunState.ARCHIVED_INCOMPLETE:
            self.state.transition(RunState.ARCHIVED_INCOMPLETE, "failure before process start")
        self.bundle.seal_bundle(
            self._manifest(stop_reason),
            ("timeline.jsonl", "native_stdout.log", "native_stderr.log", "process_launch_ready.json", "process_before_cleanup.json", "process_after_cleanup.json", "ulog.ulg", "gazebo_trace.jsonl", "clock_mapping.json", *self._transport_artifact_names()),
        )

    def _package_evidence(self) -> None:
        """Package sealed evidence + current SDF triad to Desktop."""
        packager = Path(__file__).resolve().parents[1] / "package_evidence.sh"
        if not packager.is_file():
            return
        try:
            subprocess.run(
                [str(packager), str(self.bundle.directory), self.config.run_id],
                check=False, capture_output=True, timeout=30,
            )
        except (OSError, subprocess.SubprocessError):
            pass

    def _transport_artifact_names(self) -> tuple[str, ...]:
        """Project v2 evidence is sealed only with both parsed and raw streams."""
        if self.config.run_kind != "project":
            return ()
        return (
            "gazebo_contacts.jsonl", "gazebo_contacts_raw.jsonl",
            "gazebo_applied.jsonl", "gazebo_applied_raw.jsonl",
        )

    def _manifest(self, stop_reason: StopReason) -> dict[str, object]:
        terminal_verdict = "pass" if self.state.state is RunState.ARCHIVED else "insufficient_evidence"
        artifacts = {"timeline": "timeline.jsonl"}
        artifacts.update({
            "native_stdout": "native_stdout.log", "native_stderr": "native_stderr.log",
            "process_launch_ready": "process_launch_ready.json",
            "process_before_cleanup": "process_before_cleanup.json",
            "process_after_cleanup": "process_after_cleanup.json",
        })
        if self.config.run_kind == "project":
            artifacts.update({
                "gazebo_contacts": "gazebo_contacts.jsonl",
                "gazebo_contacts_raw": "gazebo_contacts_raw.jsonl",
                "gazebo_applied": "gazebo_applied.jsonl",
                "gazebo_applied_raw": "gazebo_applied_raw.jsonl",
            })
        return {"schema_version": 1, "run_id": self.config.run_id, "terminal_verdict": terminal_verdict,
                "mission_identity": {
                    "source_sha256": self.config.fixture_sha256,
                    "expanded_commands": [22, 16, 189, 31, 21],
                    **self._mission_identity,
                },
                "artifacts": artifacts, "sealed_at": str(time.time_ns()),
                "stop_reason": stop_reason.value, "states": [entry.current.value for entry in self.state.transitions],
                "launch_identity": self._launch_identity,
                "topology": {"conductor_endpoint": "udpin:127.0.0.1:14550", "px4_local_gcs_listener_port": 18570},
                "phase_budgets": {"launch_ready_max_seconds": 60.0, "launch_ready_poll_seconds": 0.2,
                                  "startup_heartbeat_seconds": 20.0}}

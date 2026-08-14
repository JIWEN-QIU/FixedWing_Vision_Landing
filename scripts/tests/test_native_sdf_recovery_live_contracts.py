import tempfile
import unittest
import signal
from pathlib import Path
from unittest.mock import patch

from scripts.native_sdf_recovery.contracts import ContractViolation, RunState, StateMachine, StopReason
from scripts.native_sdf_recovery.conductor import Conductor, ConductorConfig
from scripts.native_sdf_recovery.evidence import EvidenceBundle, StockEntitlement
from scripts.native_sdf_recovery.processes import (
    LaunchRequest,
    OwnedProcess,
    ProcessManager,
    RootfsJournal,
    canonical_endpoint_key,
)


class RootfsJournalContractTest(unittest.TestCase):
    def test_prepare_quarantines_existing_rootfs_and_exposes_an_empty_run_rootfs(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            rootfs = root / "rootfs"
            rootfs.mkdir()
            (rootfs / "parameters.bson").write_bytes(b"before-run")
            journal = RootfsJournal(rootfs, root / "recovery" / "quarantined-rootfs", root / "archive" / "run-rootfs")

            journal.prepare()

            self.assertTrue(rootfs.is_dir())
            self.assertEqual(list(rootfs.iterdir()), [])
            self.assertEqual((journal.journal / "parameters.bson").read_bytes(), b"before-run")

    def test_restore_archives_run_storage_and_restores_the_quarantined_rootfs(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            rootfs = root / "rootfs"
            rootfs.mkdir()
            (rootfs / "parameters.bson").write_bytes(b"before-run")
            journal = RootfsJournal(rootfs, root / "recovery" / "quarantined-rootfs", root / "archive" / "run-rootfs")
            journal.prepare()
            (rootfs / "dataman").write_bytes(b"run-data")

            journal.restore()

            self.assertEqual((rootfs / "parameters.bson").read_bytes(), b"before-run")
            self.assertEqual((journal.run_rootfs / "dataman").read_bytes(), b"run-data")

    def test_prepare_refuses_to_overwrite_a_preexisting_recovery_journal(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            rootfs = root / "rootfs"
            rootfs.mkdir()
            journal_path = root / "recovery" / "quarantined-rootfs"
            journal_path.parent.mkdir()
            journal_path.mkdir()

            with self.assertRaisesRegex(ContractViolation, "pre-existing rootfs recovery journal"):
                RootfsJournal(rootfs, journal_path, root / "archive" / "run-rootfs").prepare()


class EndpointAndOwnedProcessContractTest(unittest.TestCase):
    def test_canonical_endpoint_key_is_independent_of_endpoint_and_port_order(self):
        first = canonical_endpoint_key(("udp:127.0.0.1:14550", "udp:127.0.0.1:14551"), 1, 1, "http://127.0.0.1:11345", (14540, 14550))
        second = canonical_endpoint_key(("udp:127.0.0.1:14551", "udp:127.0.0.1:14550"), 1, 1, "http://127.0.0.1:11345", (14550, 14540))
        self.assertEqual(first, second)

    def test_canonical_endpoint_key_changes_when_the_target_vehicle_changes(self):
        first = canonical_endpoint_key(("udp:127.0.0.1:14550",), 1, 1, "http://127.0.0.1:11345", (14540, 14550))
        second = canonical_endpoint_key(("udp:127.0.0.1:14550",), 2, 1, "http://127.0.0.1:11345", (14540, 14550))
        self.assertNotEqual(first, second)

    def test_foreign_gcs_heartbeat_fails_preflight_before_a_control_operation(self):
        from scripts.native_sdf_recovery.control import EndpointObserver, Heartbeat, verify_endpoint_exclusive

        class FakeObserver:
            def port_owners(self):
                return ()

            def heartbeats(self, minimum_periods):
                if minimum_periods != 3:
                    raise AssertionError("foreign-GCS gate must observe three heartbeat periods")
                return (
                Heartbeat(system_id=1, component_id=1, mav_type="fixed_wing", monotonic_ns=1),
                Heartbeat(system_id=1, component_id=1, mav_type="fixed_wing", monotonic_ns=2),
                Heartbeat(system_id=1, component_id=1, mav_type="fixed_wing", monotonic_ns=3),
                Heartbeat(system_id=255, component_id=190, mav_type="gcs", monotonic_ns=4),
                )

        observer = FakeObserver()

        with self.assertRaisesRegex(ContractViolation, "foreign GCS"):
            verify_endpoint_exclusive(observer, target_system=1, target_component=1, minimum_periods=3)

    def test_existing_endpoint_owner_fails_before_vehicle_observation(self):
        from scripts.native_sdf_recovery.control import verify_endpoint_exclusive

        class OccupiedEndpoint:
            def port_owners(self):
                return ("pid=91 udp:14550",)

            def heartbeats(self, _minimum_periods):
                raise AssertionError("occupied endpoint must stop before collecting heartbeats")

        with self.assertRaisesRegex(ContractViolation, "already owned"):
            verify_endpoint_exclusive(OccupiedEndpoint(), target_system=1, target_component=1)

    def test_post_launch_vehicle_gate_does_not_mistake_the_owned_endpoint_for_a_foreign_conflict(self):
        from scripts.native_sdf_recovery.control import Heartbeat, verify_endpoint_exclusive

        class RunOwnedEndpoint:
            def port_owners(self):
                return ("pid=run-owned udp:18570",)

            def heartbeats(self, minimum_periods):
                return tuple(Heartbeat(1, 1, "fixed_wing", index) for index in range(minimum_periods))

        beats = verify_endpoint_exclusive(
            RunOwnedEndpoint(), target_system=1, target_component=1, check_port_owners=False,
        )
        self.assertEqual(len(beats), 3)

    def test_owned_process_rejects_a_reused_pid_before_any_signal_is_sent(self):
        manager = ProcessManager(enabled=True)
        manager.owned = OwnedProcess(pid=123, start_ticks="old", command=("px4",))
        manager._process = None
        with patch.object(OwnedProcess, "still_matches", return_value=False), patch("os.killpg") as killpg:
            with self.assertRaisesRegex(ContractViolation, "reused or unverified"):
                manager.terminate_owned(timeout_s=0)
        killpg.assert_not_called()

    def test_process_manager_uses_a_new_session_for_an_enabled_direct_launch(self):
        request = LaunchRequest(("make", "px4_sitl", "gazebo-classic_plane"), environment={"PX4_SYS_AUTOSTART": "1030"})
        manager = ProcessManager(enabled=True)
        with tempfile.TemporaryDirectory() as directory, patch("scripts.native_sdf_recovery.processes.subprocess.Popen") as popen, patch.object(OwnedProcess, "capture", return_value=OwnedProcess(5, "ticks", request.command)):
            popen.return_value.pid = 5
            manager.start(request, stdout_path=Path(directory) / "native_stdout.log", stderr_path=Path(directory) / "native_stderr.log")
            manager.finalize_capture()
        self.assertTrue(popen.call_args.kwargs["start_new_session"])
        self.assertIsNot(popen.call_args.kwargs["stdout"], popen.call_args.kwargs["stderr"])

    def test_process_manager_refuses_to_overwrite_a_capture_artifact(self):
        request = LaunchRequest(("make", "px4_sitl", "gazebo-classic_plane"), environment={"PX4_SYS_AUTOSTART": "1030"})
        with tempfile.TemporaryDirectory() as directory:
            stdout, stderr = Path(directory) / "native_stdout.log", Path(directory) / "native_stderr.log"
            stdout.write_text("prior evidence", encoding="utf-8")
            with patch("scripts.native_sdf_recovery.processes.subprocess.Popen") as popen:
                with self.assertRaisesRegex(ContractViolation, "capture path already exists"):
                    ProcessManager(enabled=True).start(request, stdout_path=stdout, stderr_path=stderr)
            popen.assert_not_called()

    def test_process_manager_signals_only_the_verified_owned_process_group(self):
        manager = ProcessManager(enabled=True)
        manager.owned = OwnedProcess(pid=123, start_ticks="ticks", command=("px4",))

        class ExitedProcess:
            def poll(self):
                return 0

        manager._process = ExitedProcess()
        with patch.object(OwnedProcess, "still_matches", return_value=True), patch("os.killpg") as killpg:
            manager.terminate_owned(timeout_s=0.1)
        killpg.assert_called_once_with(123, signal.SIGINT)

    def test_effective_environment_requires_the_verified_owned_launcher_and_exact_native_values(self):
        manager = ProcessManager(enabled=True)
        request = LaunchRequest(("make", "px4_sitl", "gazebo-classic_plane"), environment={"PX4_SYS_AUTOSTART": "1030", "PX4_SIM_MODEL": "gazebo-classic_plane"})
        manager.request, manager.owned = request, OwnedProcess(123, "ticks", request.command)
        with patch.object(OwnedProcess, "still_matches", return_value=True), patch("pathlib.Path.read_bytes", return_value=b"PX4_SYS_AUTOSTART=1030\0PX4_SIM_MODEL=gazebo-classic_plane\0"):
            self.assertTrue(manager.verify_effective_environment())
        with patch.object(OwnedProcess, "still_matches", return_value=True), patch("pathlib.Path.read_bytes", return_value=b"PX4_SYS_AUTOSTART=22000\0PX4_SIM_MODEL=gazebo-classic_plane\0"):
            self.assertFalse(manager.verify_effective_environment())

    def test_launch_ready_requires_two_identical_owned_px4_and_listener_samples(self):
        manager = ProcessManager(enabled=True)
        manager.owned = OwnedProcess(10, "root", ("make", "px4_sitl", "gazebo-classic_plane"))
        sample = {
            "root_pid": 10, "session_id": 10,
            "processes": [
                {"pid": 10, "ppid": 1, "pgid": 10, "sid": 10, "start_ticks": "root", "command": ["make"], "exit": None},
                {"pid": 11, "ppid": 10, "pgid": 10, "sid": 10, "start_ticks": "px4", "command": ["px4"], "exit": None},
                {"pid": 12, "ppid": 10, "pgid": 10, "sid": 10, "start_ticks": "gz", "command": ["gzserver"], "exit": None},
            ],
        }
        with patch.object(manager, "snapshot", side_effect=[sample, sample]), patch.object(manager, "_udp_listener_pids", return_value=frozenset({11})), patch("scripts.native_sdf_recovery.processes.time.sleep"):
            ready = manager.wait_launch_ready(max_seconds=1, poll_seconds=0.2)
        self.assertEqual(ready["listener_pids"], [11])
        self.assertEqual(ready["processes"][1]["ppid"], 10)
        self.assertEqual(ready["processes"][1]["pgid"], 10)
        self.assertEqual(ready["processes"][1]["sid"], 10)
        self.assertIn("exit", ready["processes"][1])

    def test_launch_ready_rejects_a_listener_owned_outside_the_run_session(self):
        manager = ProcessManager(enabled=True)
        manager.owned = OwnedProcess(10, "root", ("make", "px4_sitl", "gazebo-classic_plane"))
        sample = {"root_pid": 10, "session_id": 10, "processes": [
            {"pid": 10, "ppid": 1, "pgid": 10, "sid": 10, "start_ticks": "root", "command": ["make"], "exit": None},
            {"pid": 11, "ppid": 10, "pgid": 10, "sid": 10, "start_ticks": "px4", "command": ["px4"], "exit": None},
        ]}
        ticks = iter((0.0, 0.0, 1.1))
        with patch.object(manager, "snapshot", return_value=sample), patch.object(manager, "_udp_listener_pids", return_value=frozenset({11, 99})), patch("scripts.native_sdf_recovery.processes.time.monotonic", side_effect=lambda: next(ticks)), patch("scripts.native_sdf_recovery.processes.time.sleep"):
            with self.assertRaisesRegex(ContractViolation, "launch-ready timed out"):
                manager.wait_launch_ready(max_seconds=1, poll_seconds=0.2)

    def test_launch_ready_rejects_a_gzserver_listener_even_when_px4_is_stable(self):
        manager = ProcessManager(enabled=True)
        manager.owned = OwnedProcess(10, "root", ("make", "px4_sitl", "gazebo-classic_plane"))
        sample = {"root_pid": 10, "session_id": 10, "processes": [
            {"pid": 10, "ppid": 1, "pgid": 10, "sid": 10, "start_ticks": "root", "command": ["make"], "exit": None},
            {"pid": 11, "ppid": 10, "pgid": 10, "sid": 10, "start_ticks": "px4", "command": ["px4"], "exit": None},
            {"pid": 12, "ppid": 10, "pgid": 10, "sid": 10, "start_ticks": "gz", "command": ["gzserver"], "exit": None},
        ]}
        ticks = iter((0.0, 0.0, 1.1))
        with patch.object(manager, "snapshot", return_value=sample), patch.object(manager, "_udp_listener_pids", return_value=frozenset({12})), patch("scripts.native_sdf_recovery.processes.time.monotonic", side_effect=lambda: next(ticks)), patch("scripts.native_sdf_recovery.processes.time.sleep"):
            with self.assertRaisesRegex(ContractViolation, "launch-ready timed out"):
                manager.wait_launch_ready(max_seconds=1, poll_seconds=0.2)


class EntitlementAndTerminalContractTest(unittest.TestCase):
    def test_project_manifest_declares_all_v2_parsed_and_raw_transport_artifacts(self):
        with tempfile.TemporaryDirectory() as directory:
            conductor = Conductor(
                ConductorConfig("project-1", Path("fixture.plan"), "source", Path(directory) / "evidence", "lease", triad_sha256="triad")
            )
            manifest = conductor._manifest(StopReason.INSUFFICIENT_EVIDENCE)
            self.assertEqual(
                manifest["artifacts"],
                {
                    "timeline": "timeline.jsonl",
                    "native_stdout": "native_stdout.log",
                    "native_stderr": "native_stderr.log",
                    "process_launch_ready": "process_launch_ready.json",
                    "process_before_cleanup": "process_before_cleanup.json",
                    "process_after_cleanup": "process_after_cleanup.json",
                    "gazebo_contacts": "gazebo_contacts.jsonl",
                    "gazebo_contacts_raw": "gazebo_contacts_raw.jsonl",
                    "gazebo_applied": "gazebo_applied.jsonl",
                    "gazebo_applied_raw": "gazebo_applied_raw.jsonl",
                },
            )

    def _entitlement_record(self):
        return {
            "run_id": "stock-1",
            "source_sha256": "source",
            "expanded_sha256": "expanded",
            "upload_wire_sha256": "wire",
            "triad_sha256": "triad",
            "wall_time": 1.0,
            "monotonic_ns": 2,
            "endpoint": "endpoint-key",
            "state": "ARM_REQUESTED",
        }

    def test_entitlement_crash_after_shared_index_blocks_a_second_stock_attempt(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            shared = root / "shared" / "stock.json"
            marker = root / "run" / "arm-requested.json"
            shared.parent.mkdir(parents=True)
            shared.write_text("already-durable", encoding="utf-8")

            with self.assertRaisesRegex(ContractViolation, "already consumed"):
                StockEntitlement(shared, marker).consume(self._entitlement_record())
            self.assertFalse(marker.exists())

    def test_entitlement_crash_after_local_marker_blocks_a_second_stock_attempt(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            shared = root / "shared" / "stock.json"
            marker = root / "run" / "arm-requested.json"
            marker.parent.mkdir(parents=True)
            marker.write_text("already-durable", encoding="utf-8")

            with self.assertRaisesRegex(ContractViolation, "already consumed"):
                StockEntitlement(shared, marker).consume(self._entitlement_record())
            self.assertFalse(shared.exists())

    def test_entitlement_can_be_consumed_when_neither_durable_marker_exists(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            entitlement = StockEntitlement(root / "shared" / "stock.json", root / "run" / "arm-requested.json")

            digest = entitlement.consume(self._entitlement_record())

            self.assertEqual(len(digest), 64)
            self.assertTrue(entitlement.shared_index.is_file())
            self.assertTrue(entitlement.run_marker.is_file())

    def test_stock_entitlement_cannot_be_consumed_before_readback_verification(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            conductor = Conductor(
                ConductorConfig(
                    "stock-1", Path("fixture.plan"), "source", root / "evidence", "stock-lease", run_kind="stock", triad_sha256="triad"
                )
            )
            entitlement = StockEntitlement(root / "shared" / "stock.json", root / "run" / "marker.json")

            with self.assertRaisesRegex(ContractViolation, "immediately before Arm"):
                conductor.consume_stock_entitlement(entitlement, expanded_sha256="expanded", upload_wire_sha256="wire", endpoint="endpoint-key")
            self.assertFalse(entitlement.is_consumed())

    def test_disarm_failure_still_reaches_incomplete_archive_after_process_and_storage_cleanup(self):
        machine = StateMachine(RunState.HOLD_CONFIRMED)

        machine.transition(RunState.DISARM_FAILED)
        machine.transition(RunState.PROCESS_STOPPED)
        machine.transition(RunState.STORAGE_RESTORED)
        machine.transition(RunState.ARCHIVED_INCOMPLETE)

        self.assertEqual(machine.state, RunState.ARCHIVED_INCOMPLETE)

    def test_missing_clock_mapping_blocks_evidence_completeness(self):
        with tempfile.TemporaryDirectory() as directory:
            bundle = EvidenceBundle(Path(directory) / "bundle")
            bundle.create()
            (bundle.directory / "ulog.ulg").write_bytes(b"ulog")
            (bundle.directory / "gazebo_trace.jsonl").write_text("{}\n", encoding="utf-8")

            with self.assertRaisesRegex(ContractViolation, "clock_mapping.json"):
                bundle.require_dual_source()

    def test_complete_dual_source_evidence_is_accepted_only_after_all_required_artifacts_exist(self):
        with tempfile.TemporaryDirectory() as directory:
            bundle = EvidenceBundle(Path(directory) / "bundle")
            bundle.create()
            (bundle.directory / "ulog.ulg").write_bytes(b"ulog")
            (bundle.directory / "gazebo_trace.jsonl").write_text("{}\n", encoding="utf-8")
            (bundle.directory / "clock_mapping.json").write_text("{}\n", encoding="utf-8")

            self.assertIsNone(bundle.require_dual_source())

    def test_calibrated_dual_source_safety_trigger_can_archive_as_complete_evidence(self):
        from scripts.native_sdf_recovery.monitor import (
            FlightState,
            ObservationOutcome,
            ObservationTermination,
        )
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            conductor = Conductor(ConductorConfig(
                "project-a", root / "fixture.plan", "digest", root / "evidence", "lease", triad_sha256="triad",
            ))
            conductor.bundle.create()
            for name in (
                "ulog.ulg", "gazebo_trace.jsonl", "clock_mapping.json",
                "gazebo_contacts.jsonl", "gazebo_contacts_raw.jsonl",
                "gazebo_applied.jsonl", "gazebo_applied_raw.jsonl",
            ):
                (conductor.bundle.directory / name).write_bytes(b"evidence")
            conductor.state = StateMachine(RunState.STORAGE_RESTORED)
            observation = ObservationOutcome(
                ObservationTermination.SAFETY_TRIGGER, "dual-source attitude anomaly", 1, None,
                FlightState.AIRBORNE, True, True, (), (),
            )
            conductor._seal_live(
                StopReason.INSUFFICIENT_EVIDENCE, observation, True,
                finalization_supports_safety_completion=True,
            )
            self.assertEqual(conductor.state.state, RunState.ARCHIVED)
            manifest = __import__("json").loads((conductor.bundle.directory / "manifest.json").read_text())
            self.assertEqual(manifest["terminal_verdict"], "pass")

    def test_project_cannot_archive_pass_without_all_four_v2_transport_artifacts(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            conductor = Conductor(ConductorConfig(
                "project-a", root / "fixture.plan", "digest", root / "evidence", "lease", triad_sha256="triad",
            ))
            conductor.bundle.create()
            for name in ("ulog.ulg", "gazebo_trace.jsonl", "clock_mapping.json"):
                (conductor.bundle.directory / name).write_bytes(b"evidence")
            conductor.state = StateMachine(RunState.STORAGE_RESTORED)
            from scripts.native_sdf_recovery.monitor import FlightState, ObservationOutcome, ObservationTermination
            conductor._seal_live(
                StopReason.INSUFFICIENT_EVIDENCE,
                ObservationOutcome(ObservationTermination.SAFETY_TRIGGER, "test", 1, None, FlightState.AIRBORNE, True, True, (), ()),
                True, finalization_supports_safety_completion=True,
            )
            manifest = __import__("json").loads((conductor.bundle.directory / "manifest.json").read_text())
            self.assertEqual(conductor.state.state, RunState.ARCHIVED_INCOMPLETE)
            self.assertEqual(manifest["terminal_verdict"], "insufficient_evidence")

    def test_terminal_hold_failure_returns_safety_timeout_without_skipping_to_disarm(self):
        class RefusingControl:
            def hold(self):
                raise ContractViolation("HOLD dispatch failed")

        config = ConductorConfig("unit-terminal", Path("fixture.plan"), "digest", Path(tempfile.gettempdir()) / "unused-evidence", "unit-terminal-lease")
        conductor = Conductor(config)
        conductor.state = StateMachine(RunState.OBSERVING)

        result = conductor.terminalize(RefusingControl(), landed=True, hold_verified=True)

        self.assertEqual(result.value, "safety_stop_timeout")
        self.assertEqual(conductor.state.state, RunState.HOLD_FAILED)

    def test_terminal_airborne_state_skips_disarm_after_verified_hold(self):
        class RecordingControl:
            def __init__(self):
                self.disarm_called = False

            def hold(self):
                return None

            def disarm(self):
                self.disarm_called = True

        config = ConductorConfig("unit-terminal", Path("fixture.plan"), "digest", Path(tempfile.gettempdir()) / "unused-evidence", "unit-terminal-lease")
        conductor = Conductor(config)
        conductor.state = StateMachine(RunState.OBSERVING)
        control = RecordingControl()

        result = conductor.terminalize(control, landed=False, hold_verified=True)

        self.assertEqual(result.value, "insufficient_evidence")
        self.assertEqual(conductor.state.state, RunState.DISARM_SKIPPED_AIRBORNE)
        self.assertFalse(control.disarm_called)

    def test_observer_failure_finally_path_verifies_hold_before_airborne_terminalization(self):
        class RecordingControl:
            def __init__(self):
                self.hold_called = False

            def hold(self):
                self.hold_called = True

        config = ConductorConfig("unit-terminal", Path("fixture.plan"), "digest", Path(tempfile.gettempdir()) / "unused-evidence", "unit-terminal")
        conductor = Conductor(config)
        conductor.state = StateMachine(RunState.OBSERVING)
        control = RecordingControl()
        verified = []

        result = conductor.terminalize(control, landed=False, hold_verified=lambda: verified.append(True) or True)

        self.assertEqual(result.value, "insufficient_evidence")
        self.assertTrue(control.hold_called)
        self.assertEqual(verified, [True])
        self.assertEqual(conductor.state.state, RunState.DISARM_SKIPPED_AIRBORNE)

    def test_live_cleanup_stops_the_passive_observer_after_owned_sitl_and_before_rootfs_restore(self):
        class RecordingProcess:
            def __init__(self, events): self.events = events
            def terminate_owned(self): self.events.append("sitl")
            def finalize_capture(self): self.events.append("capture")

        class RecordingRootfs:
            def __init__(self, events): self.events = events
            def restore(self): self.events.append("rootfs")

        class RecordingObserver:
            def __init__(self, events): self.events = events
            def terminate_owned(self): self.events.append("observer")

        events = []
        conductor = Conductor(ConductorConfig("cleanup", Path("fixture.plan"), "digest", Path(tempfile.gettempdir()) / "unused-cleanup", "cleanup-lease"))
        conductor.state = StateMachine(RunState.HOLD_CONFIRMED)

        conductor._cleanup_live(RecordingProcess(events), RecordingRootfs(events), RecordingObserver(events))

        self.assertEqual(events, ["sitl", "capture", "observer", "rootfs"])
        self.assertEqual(conductor.state.state, RunState.STORAGE_RESTORED)

    def test_finalizer_is_not_run_until_an_owned_live_process_has_reached_storage_restoration(self):
        class FakeProcess:
            def start(self, _, **__): raise ContractViolation("start refused")

        class Rootfs:
            def __init__(self): self.prepared = False
            def prepare(self): self.prepared = True
            def restore(self): self.prepared = False

        with tempfile.TemporaryDirectory() as directory:
            fixture = Path(directory) / "fixture.plan"
            fixture.write_text("fixture", encoding="utf-8")
            config = ConductorConfig("no-finalizer", fixture, "wrong-digest", Path(directory) / "evidence", "finalizer-lease", triad_sha256="triad")
            conductor = Conductor(config)
            finalized = []
            from scripts.native_sdf_recovery.control import ControlSurface
            from scripts.native_sdf_recovery.monitor import ObservationMonitor, ReadinessObservation, TraceObservation
            class Endpoint:
                def port_owners(self): return ()
                def heartbeats(self, _): return ()
            monitor = ObservationMonitor(
                ulog_readiness=lambda: ReadinessObservation(False), gazebo_readiness=lambda: ReadinessObservation(False),
                ulog_trace=lambda: TraceObservation(), gazebo_trace=lambda: TraceObservation(), max_polls=1,
            )
            result = conductor.run_live(
                allow_live=True, request=LaunchRequest(("make", "px4_sitl", "gazebo-classic_plane")), process=FakeProcess(),
                control=ControlSurface(enabled=False), observer=Endpoint(), rootfs=Rootfs(), effective_config=lambda: True,
                upload_payload=object(), verify_readback=lambda _: True, monitor=monitor, verify_hold=lambda: True,
                finalize_evidence=lambda: finalized.append(True),
            )
        self.assertEqual(result.value, "contract_violation")
        self.assertEqual(finalized, [])

    def test_live_launcher_factory_is_called_only_after_rootfs_and_passive_observer_start(self):
        events = []
        class Process:
            def start(self, request, **_):
                events.append(("process", request.command))
                raise ContractViolation("stop fake run")
        class Rootfs:
            def prepare(self): events.append("rootfs")
            def restore(self): events.append("restore")
        class ObserverRuntime:
            def start(self): events.append("observer")
            def terminate_owned(self): events.append("observer-stop")
        with tempfile.TemporaryDirectory() as directory:
            fixture = Path(directory) / "fixture.plan"
            fixture.write_text("fixture", encoding="utf-8")
            digest = __import__("hashlib").sha256(fixture.read_bytes()).hexdigest()
            conductor = Conductor(ConductorConfig("factory", fixture, digest, Path(directory) / "evidence", "factory-lease", triad_sha256="triad"))
            from scripts.native_sdf_recovery.control import ControlSurface
            from scripts.native_sdf_recovery.monitor import ObservationMonitor, ReadinessObservation, TraceObservation
            class Endpoint:
                def port_owners(self): return ()
                def heartbeats(self, _): return ()
            monitor = ObservationMonitor(ulog_readiness=lambda: ReadinessObservation(False), gazebo_readiness=lambda: ReadinessObservation(False), ulog_trace=lambda: TraceObservation(), gazebo_trace=lambda: TraceObservation(), max_polls=1)
            conductor.run_live(
                allow_live=True, request=LaunchRequest(("make", "px4_sitl", "gazebo-classic_plane")), process=Process(),
                control=ControlSurface(enabled=False), observer=Endpoint(), rootfs=Rootfs(), effective_config=lambda: True,
                upload_payload=object(), verify_readback=lambda _: True, monitor=monitor, verify_hold=lambda: True,
                observer_runtime=ObserverRuntime(), prepare_launch=lambda: events.append("overlay") or LaunchRequest(("make", "px4_sitl", "gazebo-classic_plane")),
            )
        self.assertEqual(events[:4], ["rootfs", "observer", "overlay", ("process", ("make", "px4_sitl", "gazebo-classic_plane"))])

    def test_launch_ready_timeout_seals_artifacts_before_any_mavlink_operation(self):
        events = []
        class Process:
            def start(self, _request, *, stdout_path, stderr_path):
                events.append(("start", stdout_path.name, stderr_path.name))
                stdout_path.write_text("stdout", encoding="utf-8")
                stderr_path.write_text("stderr", encoding="utf-8")
            def wait_launch_ready(self, **kwargs):
                events.append(("ready", kwargs))
                raise ContractViolation("launch-ready timed out")
            def terminate_owned(self): events.append("terminate")
            def finalize_capture(self): events.append("capture")
        class Rootfs:
            def prepare(self): events.append("prepare")
            def restore(self): events.append("restore")
        class Endpoint:
            def port_owners(self): return ()
            def heartbeats(self, _): raise AssertionError("heartbeat must not run before launch-ready")
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            fixture = root / "fixture.plan"
            fixture.write_text("fixture", encoding="utf-8")
            digest = __import__("hashlib").sha256(fixture.read_bytes()).hexdigest()
            conductor = Conductor(ConductorConfig("ready-timeout", fixture, digest, root / "evidence", "ready-timeout-lease", triad_sha256="triad"))
            from scripts.native_sdf_recovery.control import ControlSurface
            from scripts.native_sdf_recovery.monitor import ObservationMonitor, ReadinessObservation, TraceObservation
            monitor = ObservationMonitor(ulog_readiness=lambda: ReadinessObservation(False), gazebo_readiness=lambda: ReadinessObservation(False), ulog_trace=lambda: TraceObservation(), gazebo_trace=lambda: TraceObservation(), max_polls=1)
            result = conductor.run_live(
                allow_live=True, request=LaunchRequest(("make", "px4_sitl", "gazebo-classic_plane")), process=Process(),
                control=ControlSurface(enabled=False), observer=Endpoint(), rootfs=Rootfs(), effective_config=lambda: True,
                upload_payload=object(), verify_readback=lambda _: True, monitor=monitor, verify_hold=lambda: True,
            )
            self.assertTrue((root / "evidence" / "SEALED").is_file())
            manifest = __import__("json").loads((root / "evidence" / "manifest.json").read_text())
            timeout_snapshot = __import__("json").loads((root / "evidence" / "process_launch_ready.json").read_text())
        self.assertEqual(result, StopReason.CONTRACT_VIOLATION)
        self.assertEqual(events[1], ("start", "native_stdout.log", "native_stderr.log"))
        self.assertEqual(events[2][0], "ready")
        self.assertEqual(events[2][1], {"listener_port": 18570, "max_seconds": 60.0, "poll_seconds": 0.2})
        self.assertEqual(manifest["terminal_verdict"], "insufficient_evidence")
        self.assertTrue(timeout_snapshot["timeout"])
        self.assertIn("last_sample", timeout_snapshot)
        self.assertTrue({"native_stdout.log", "native_stderr.log", "process_launch_ready.json", "process_before_cleanup.json", "process_after_cleanup.json"} <= set(manifest["artifact_sha256"]))

    def test_snapshot_failure_still_terminates_the_started_process(self):
        events = []
        class Process:
            def snapshot(self): raise OSError("proc read failed")
            def terminate_owned(self): events.append("terminate")
            def finalize_capture(self): events.append("capture")
        class Rootfs:
            def restore(self): events.append("restore")
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            conductor = Conductor(ConductorConfig("snapshot-fail", root / "fixture", "digest", root / "evidence", "snapshot-fail-lease"))
            conductor.bundle.create()
            conductor.state = StateMachine(RunState.STARTING_NATIVE_SITL)
            conductor._cleanup_live(Process(), Rootfs())
            before = __import__("json").loads((root / "evidence" / "process_before_cleanup.json").read_text())
        self.assertEqual(events, ["terminate", "capture", "restore"])
        self.assertEqual(before["snapshot_failure"], "proc read failed")


class DualSourceClockContractTest(unittest.TestCase):
    def test_clock_calibration_accepts_three_ordered_same_message_anchors_within_residual_limit(self):
        from scripts.native_sdf_recovery.reducer import ClockAnchor, calibrate_clocks

        calibration = calibrate_clocks(
            (
                ClockAnchor(px4_hrt_us=100, gazebo_sim_ns=1_000_000, receive_sequence=1),
                ClockAnchor(px4_hrt_us=200, gazebo_sim_ns=2_000_010, receive_sequence=2),
                ClockAnchor(px4_hrt_us=300, gazebo_sim_ns=3_000_000, receive_sequence=3),
            ),
            max_residual_ns=20,
            association_window_ns=40_000_000,
        )

        self.assertLessEqual(calibration.max_residual_ns, 20)

    def test_clock_calibration_rejects_a_mapping_outside_the_residual_limit(self):
        from scripts.native_sdf_recovery.reducer import ClockAnchor, calibrate_clocks

        with self.assertRaisesRegex(ContractViolation, "residual"):
            calibrate_clocks(
                (
                    ClockAnchor(px4_hrt_us=100, gazebo_sim_ns=1_000_000, receive_sequence=1),
                    ClockAnchor(px4_hrt_us=200, gazebo_sim_ns=2_000_000, receive_sequence=2),
                    ClockAnchor(px4_hrt_us=300, gazebo_sim_ns=4_000_000, receive_sequence=3),
                ),
                max_residual_ns=10,
                association_window_ns=40_000_000,
            )


if __name__ == "__main__":
    unittest.main()

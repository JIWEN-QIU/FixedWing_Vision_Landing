import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from scripts.native_sdf_recovery.conductor import Conductor, ConductorConfig
from scripts.native_sdf_recovery.contracts import ContractViolation, RunState, StateMachine, StopReason
from scripts.native_sdf_recovery.control import ControlSurface, Operation
from scripts.native_sdf_recovery.evidence import EvidenceBundle
from scripts.native_sdf_recovery.processes import ControlLease, LaunchRequest, ProcessManager


SOURCE_SHA256 = "1688e9b6f503bef3a61d63c66d555f6683af22ffcd40e080613ff0131eca3229"
ROOT = Path(__file__).resolve().parents[2]
FIXTURE = ROOT / "scripts" / "fixtures" / "native_takeoff_automation_1.plan"


class RecordingTransport:
    def __init__(self):
        self.operations = []

    def dispatch(self, operation, payload):
        self.operations.append((operation, payload))
        return operation.value


class ControlSurfaceContractTest(unittest.TestCase):
    def test_whitelist_dispatches_each_reviewed_operation(self):
        transport = RecordingTransport()
        control = ControlSurface(transport, enabled=True)
        for operation in Operation:
            control.perform(operation, {"operation": operation.value})
        self.assertEqual([operation for operation, _ in transport.operations], list(Operation))

    def test_disabled_control_refuses_a_whitelisted_operation_before_dispatch(self):
        transport = RecordingTransport()
        with self.assertRaisesRegex(ContractViolation, "control is disabled"):
            ControlSurface(transport, enabled=False).arm()
        self.assertEqual(transport.operations, [])

    def test_unknown_control_operation_is_rejected_before_dispatch(self):
        transport = RecordingTransport()
        with self.assertRaisesRegex(ContractViolation, "unrecognized control operation"):
            ControlSurface(transport, enabled=True).perform("manual_control")
        self.assertEqual(transport.operations, [])

    def test_second_hold_is_rejected_without_a_second_transport_dispatch(self):
        transport = RecordingTransport()
        control = ControlSurface(transport, enabled=True)
        control.hold()
        with self.assertRaisesRegex(ContractViolation, "at most once"):
            control.hold()
        self.assertEqual([operation for operation, _ in transport.operations], [Operation.HOLD])


class StateAndLeaseContractTest(unittest.TestCase):
    def test_state_machine_rejects_a_transition_that_skips_the_lease(self):
        machine = StateMachine()
        with self.assertRaisesRegex(ContractViolation, "invalid state transition"):
            machine.transition(RunState.STARTING_NATIVE_SITL)
        self.assertEqual(machine.state, RunState.PREFLIGHT)

    def test_second_control_lease_acquisition_fails_before_sharing_the_lock(self):
        with tempfile.TemporaryDirectory() as directory:
            first = ControlLease("shared-endpoint", Path(directory))
            second = ControlLease("shared-endpoint", Path(directory))
            first.acquire()
            try:
                with self.assertRaisesRegex(ContractViolation, "already held"):
                    second.acquire()
            finally:
                first.release()


class ProcessManagerContractTest(unittest.TestCase):
    def test_launch_request_rejects_the_forbidden_22000_airframe(self):
        request = LaunchRequest(("make", "px4_sitl", "gazebo-classic_plane", "PX4_SYS_AUTOSTART=22000"))
        with self.assertRaisesRegex(ContractViolation, "22000"):
            request.validate()

    def test_launch_request_rejects_roslaunch_indirection(self):
        request = LaunchRequest(("roslaunch", "bringup", "px4_sitl", "gazebo-classic_plane"))
        with self.assertRaisesRegex(ContractViolation, "roslaunch"):
            request.validate()

    def test_process_manager_refuses_a_valid_native_launch_until_g3(self):
        manager = ProcessManager()
        request = LaunchRequest(("make", "px4_sitl", "gazebo-classic_plane"))
        with self.assertRaisesRegex(ContractViolation, "execution is disabled"):
            manager.start(request)

    def test_process_manager_refuses_termination_without_an_owned_process(self):
        with self.assertRaisesRegex(ContractViolation, "termination is disabled"):
            ProcessManager().terminate_owned()


class EvidenceAndConductorContractTest(unittest.TestCase):
    def _complete_manifest(self):
        return {
            "schema_version": 1,
            "run_id": "unit-dry-run",
            "terminal_verdict": "insufficient_evidence",
            "mission_identity": {
                "source_sha256": SOURCE_SHA256,
                "expanded_commands": [22, 16, 189, 31, 21],
                "upload_wire_sha256": "0" * 64,
                "readback_sha256": "0" * 64,
            },
            "artifacts": {"timeline": "timeline.jsonl"},
            "sealed_at": "unit-test",
        }

    def test_evidence_bundle_rejects_a_manifest_missing_required_schema_fields(self):
        with tempfile.TemporaryDirectory() as directory:
            bundle = EvidenceBundle(Path(directory) / "bundle")
            bundle.create()
            bundle.append({"event": "created"})
            with self.assertRaisesRegex(ContractViolation, "required"):
                bundle.seal_bundle({"run_id": "incomplete"}, ("timeline.jsonl",))

    def test_evidence_bundle_seal_records_complete_required_artifacts(self):
        with tempfile.TemporaryDirectory() as directory:
            bundle = EvidenceBundle(Path(directory) / "bundle")
            bundle.create()
            bundle.append({"event": "created"})
            (bundle.directory / "ulog.ulg").write_bytes(b"fake-ulog")
            bundle.seal_bundle(self._complete_manifest(), ("timeline.jsonl", "ulog.ulg"))
            sealed_manifest = json.loads(bundle.manifest.read_text(encoding="utf-8"))
            self.assertEqual(sealed_manifest["completeness"], "complete")

    def test_conductor_dry_run_refuses_execution_without_calling_process_start(self):
        with tempfile.TemporaryDirectory() as directory:
            config = ConductorConfig(
                run_id="unit-dry-run",
                fixture=FIXTURE,
                fixture_sha256=SOURCE_SHA256,
                evidence_dir=Path(directory) / "evidence",
                lease_key="unit-dry-run-lease",
            )
            with patch("scripts.native_sdf_recovery.processes.ProcessManager.start") as start:
                result = Conductor(config).dry_run()
            self.assertEqual(result, StopReason.EXECUTION_DISABLED)
            start.assert_not_called()


if __name__ == "__main__":
    unittest.main()

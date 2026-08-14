import json
import signal
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from scripts.native_sdf_recovery.contracts import ContractViolation
from scripts.native_sdf_recovery.processes import OwnedProcess
from scripts.native_sdf_recovery.runtime_observer import ObserverRuntimeSpec, RunOwnedObserverRuntime


class ObserverRuntimeContractTest(unittest.TestCase):
    def _spec(self, root: Path) -> ObserverRuntimeSpec:
        for name in ("roscore", "python", "recorder"):
            path = root / name
            path.write_text("#!/bin/sh\n", encoding="utf-8")
            path.chmod(0o700)
        return ObserverRuntimeSpec(root / "roscore", root / "python", root / "recorder", "plane", "run-a", root / "evidence" / "gazebo_trace.jsonl", 10.0)

    @staticmethod
    def _write_v2(output: Path, raw_output: Path, *, header, verified, parsed, raw) -> None:
        output.write_text("\n".join(json.dumps(record) for record in (header, verified, *parsed)) + "\n", encoding="utf-8")
        raw_output.write_text("\n".join(json.dumps(record) for record in (header, verified, *raw)) + "\n", encoding="utf-8")

    def _write_contact_payload(self, output: Path, raw_output: Path, *, payload=None) -> None:
        from scripts.native_sdf_recovery_gazebo_contacts import _contact_records, _source_record

        topic = "/gazebo/default/physics/contacts"
        payload = payload or ('time { sec: 1 nsec: 0 } contact { collision1: "wheel" collision2: "ground" depth: -0.0 '
                              'wrench { body_1_name: "wheel" body_1_wrench { force { x: 0 y: 0 z: 1 } torque { x: 0 y: 0 z: 0 } } } }')
        header = {"schema_version": 2, "record_type": "header", "source": "gazebo_transport_contacts_recorder", "run_id": "run-a", "read_only_contract": "gz_topic_list_info_echo_only", "parser_version": "contacts-lf-v2", "dictionary": {"collisions": ["wheel", "ground"]}}
        verified = {"record_type": "topic_verified", "run_id": "run-a", "topic": topic, "message_type": "gazebo.msgs.Contacts", "monotonic_ns": 1}
        source = _source_record("run-a", 1, topic, payload)
        source["received_monotonic_ns"] = 10
        parsed = _contact_records("run-a", 1, topic, payload, {"wheel": 0, "ground": 1}, received_monotonic_ns=10)
        self._write_v2(output, raw_output, header=header, verified=verified, parsed=parsed, raw=[source])

    def _write_applied_payload(self, output: Path, raw_output: Path, *, channel: int = 7, control_type: str = "position_kinematic", action: str = "SetPosition") -> None:
        from scripts.native_sdf_recovery_gazebo_applied import _record, _source_record

        topic = "/gazebo/default/phase4/applied_sequence"
        payload = (f'data: "seq=1 hrt_us=1 sim_time_usec=1 channel={channel} type={control_type} '
                   f'action={action} target=0 current=nan error=nan applied=0"')
        header = {"schema_version": 2, "record_type": "header", "source": "gazebo_transport_applied_recorder", "run_id": "run-a", "read_only_contract": "gz_topic_list_info_echo_only", "parser_version": "applied-lf-v2"}
        verified = {"record_type": "topic_verified", "run_id": "run-a", "topic": topic, "message_type": "gazebo.msgs.GzString", "monotonic_ns": 1}
        source = _source_record("run-a", 1, topic, payload)
        source["received_monotonic_ns"] = 10
        parsed = _record("run-a", 1, topic, payload, source)
        self.assertIsNotNone(parsed)
        parsed["r"] = False
        self._write_v2(output, raw_output, header=header, verified=verified, parsed=[parsed], raw=[source])

    def test_refuses_invalid_or_disabled_observer_before_any_popen(self):
        with tempfile.TemporaryDirectory() as directory:
            runtime = RunOwnedObserverRuntime(self._spec(Path(directory)))
            with patch("scripts.native_sdf_recovery.runtime_observer.subprocess.Popen") as popen:
                with self.assertRaisesRegex(ContractViolation, "disabled"):
                    runtime.start()
            popen.assert_not_called()

    def test_starts_only_roscore_and_passive_recorder_in_distinct_owned_sessions(self):
        with tempfile.TemporaryDirectory() as directory:
            spec = self._spec(Path(directory))
            runtime = RunOwnedObserverRuntime(spec, enabled=True)
            with patch("scripts.native_sdf_recovery.runtime_observer.subprocess.Popen") as popen, patch.object(OwnedProcess, "capture", side_effect=lambda pid, command: OwnedProcess(pid, "ticks", command)), patch.object(RunOwnedObserverRuntime, "_ros_master_listening", side_effect=[False, True]):
                popen.side_effect = [type("P", (), {"pid": 10, "poll": lambda self: None})(), type("P", (), {"pid": 11, "poll": lambda self: None})()]
                runtime.start()
            self.assertEqual(popen.call_count, 2)
            self.assertTrue(all(call.kwargs["start_new_session"] for call in popen.call_args_list))
            self.assertEqual(popen.call_args_list[0].args[0], (str(spec.roscore),))
            recorder_command = popen.call_args_list[1].args[0]
            self.assertIn("--model", recorder_command)
            self.assertIn("plane", recorder_command)
            self.assertNotIn("roslaunch", recorder_command)

    def test_starts_contact_recorder_only_after_the_owned_runtime_started(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            spec = self._spec(root)
            contact, gz = root / "contacts", root / "gz"
            contact.write_text("#!/bin/sh\n", encoding="utf-8")
            gz.write_text("#!/bin/sh\n", encoding="utf-8")
            contact.chmod(0o700); gz.chmod(0o700)
            spec = ObserverRuntimeSpec(spec.roscore, spec.python, spec.recorder, spec.model, spec.run_id, spec.output, spec.max_wall_seconds,
                                       contact_recorder=contact, gz=gz, contact_output=spec.output.parent / "gazebo_contacts.jsonl",
                                       contact_raw_output=spec.output.parent / "gazebo_contacts_raw.jsonl",
                                       contact_collision_names=("wheel", "ground"))
            runtime = RunOwnedObserverRuntime(spec, enabled=True)
            with patch("scripts.native_sdf_recovery.runtime_observer.subprocess.Popen") as popen, patch.object(OwnedProcess, "capture", side_effect=lambda pid, command: OwnedProcess(pid, "ticks", command)), patch.object(RunOwnedObserverRuntime, "_ros_master_listening", side_effect=[False, True]):
                popen.side_effect = [type("P", (), {"pid": 10, "poll": lambda self: None})(), type("P", (), {"pid": 11, "poll": lambda self: None})(), type("P", (), {"pid": 12, "poll": lambda self: None})()]
                runtime.start()
                runtime.start_contact_capture()
            self.assertEqual(popen.call_count, 3)
            command = popen.call_args_list[2].args[0]
            self.assertIn("--gz", command)
            self.assertIn(str(gz), command)
            self.assertIn("--raw-output", command)
            self.assertIn("--collision-name", command)

    def test_contact_topic_requires_a_verified_read_only_identity_before_arm(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            spec = self._spec(root)
            output = spec.output.parent / "gazebo_contacts.jsonl"
            raw_output = spec.output.parent / "gazebo_contacts_raw.jsonl"
            output.parent.mkdir(parents=True)
            for name in ("contacts", "gz"):
                path = root / name
                path.write_text("#!/bin/sh\n", encoding="utf-8")
                path.chmod(0o700)
            spec = ObserverRuntimeSpec(spec.roscore, spec.python, spec.recorder, spec.model, spec.run_id, spec.output, spec.max_wall_seconds,
                                       contact_recorder=root / "contacts", gz=root / "gz", contact_output=output,
                                       contact_raw_output=raw_output, contact_collision_names=("wheel", "ground"))
            runtime = RunOwnedObserverRuntime(spec, enabled=True)
            self._write_contact_payload(output, raw_output)
            runtime.wait_contact_topic_verified(timeout_seconds=0.01)

    def test_contact_prearm_gate_retries_only_the_raw_first_parsed_later_window(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            spec = self._spec(root)
            output, raw_output = spec.output.parent / "gazebo_contacts.jsonl", spec.output.parent / "gazebo_contacts_raw.jsonl"
            output.parent.mkdir(parents=True)
            for name in ("contacts", "gz"):
                path = root / name
                path.write_text("#!/bin/sh\n", encoding="utf-8")
                path.chmod(0o700)
            spec = ObserverRuntimeSpec(spec.roscore, spec.python, spec.recorder, spec.model, spec.run_id, spec.output, spec.max_wall_seconds,
                                       contact_recorder=root / "contacts", gz=root / "gz", contact_output=output,
                                       contact_raw_output=raw_output, contact_collision_names=("wheel", "ground"))
            runtime = RunOwnedObserverRuntime(spec, enabled=True)
            self._write_contact_payload(output, raw_output)
            parsed_later = output.read_text(encoding="utf-8")
            output.write_text("\n".join(parsed_later.splitlines()[:2]) + "\n", encoding="utf-8")
            with patch("scripts.native_sdf_recovery.runtime_observer.time.sleep", side_effect=lambda _: output.write_text(parsed_later, encoding="utf-8")) as sleep:
                runtime.wait_contact_topic_verified(timeout_seconds=0.1)
            sleep.assert_called_once_with(0.02)

    def test_prearm_v2_identity_rejects_a_conflicting_header_instead_of_accepting_substrings(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            spec = self._spec(root)
            for name in ("contacts", "gz"):
                path = root / name
                path.write_text("#!/bin/sh\n", encoding="utf-8")
                path.chmod(0o700)
            output, raw = spec.output.parent / "gazebo_contacts.jsonl", spec.output.parent / "gazebo_contacts_raw.jsonl"
            output.parent.mkdir(parents=True)
            spec = ObserverRuntimeSpec(spec.roscore, spec.python, spec.recorder, spec.model, spec.run_id, spec.output, spec.max_wall_seconds,
                                       contact_recorder=root / "contacts", gz=root / "gz", contact_output=output,
                                       contact_raw_output=raw, contact_collision_names=("wheel", "ground"))
            runtime = RunOwnedObserverRuntime(spec, enabled=True)
            output.write_text('{"schema_version":2,"record_type":"header","source":"wrong","run_id":"run-a"}\n', encoding="utf-8")
            with self.assertRaisesRegex(ContractViolation, "conflicts"):
                runtime._v2_topic_verified(
                    output, source="gazebo_transport_contacts_recorder", message_type="gazebo.msgs.Contacts",
                    parser_version="contacts-lf-v2", dictionary={"collisions": ["wheel", "ground"]},
                )

    def test_prearm_v2_identity_rejects_a_complete_header_with_the_wrong_topic_suffix(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            spec = self._spec(root)
            for name in ("contacts", "gz"):
                path = root / name
                path.write_text("#!/bin/sh\n", encoding="utf-8")
                path.chmod(0o700)
            output, raw = spec.output.parent / "gazebo_contacts.jsonl", spec.output.parent / "gazebo_contacts_raw.jsonl"
            output.parent.mkdir(parents=True)
            spec = ObserverRuntimeSpec(spec.roscore, spec.python, spec.recorder, spec.model, spec.run_id, spec.output, spec.max_wall_seconds,
                                       contact_recorder=root / "contacts", gz=root / "gz", contact_output=output,
                                       contact_raw_output=raw, contact_collision_names=("wheel", "ground"))
            runtime = RunOwnedObserverRuntime(spec, enabled=True)
            output.write_text(
                '{"dictionary":{"collisions":["wheel","ground"]},"parser_version":"contacts-lf-v2","read_only_contract":"gz_topic_list_info_echo_only","record_type":"header","run_id":"run-a","schema_version":2,"source":"gazebo_transport_contacts_recorder"}\n'
                '{"message_type":"gazebo.msgs.Contacts","monotonic_ns":1,"record_type":"topic_verified","run_id":"run-a","topic":"/gazebo/default/not_contacts"}\n',
                encoding="utf-8",
            )
            with self.assertRaisesRegex(ContractViolation, "suffix"):
                runtime._v2_topic_verified(
                    output, source="gazebo_transport_contacts_recorder", message_type="gazebo.msgs.Contacts",
                    parser_version="contacts-lf-v2", dictionary={"collisions": ["wheel", "ground"]},
                )

    def test_starts_and_verifies_applied_recorder_after_gazebo_exists(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            spec = self._spec(root)
            applied, gz = root / "applied", root / "gz"
            for path in (applied, gz):
                path.write_text("#!/bin/sh\n", encoding="utf-8")
                path.chmod(0o700)
            output = spec.output.parent / "gazebo_applied.jsonl"
            raw_output = spec.output.parent / "gazebo_applied_raw.jsonl"
            spec = ObserverRuntimeSpec(spec.roscore, spec.python, spec.recorder, spec.model, spec.run_id, spec.output, spec.max_wall_seconds,
                                       gz=gz, applied_recorder=applied, applied_output=output, applied_raw_output=raw_output)
            runtime = RunOwnedObserverRuntime(spec, enabled=True)
            with patch("scripts.native_sdf_recovery.runtime_observer.subprocess.Popen") as popen, patch.object(OwnedProcess, "capture", side_effect=lambda pid, command: OwnedProcess(pid, "ticks", command)), patch.object(RunOwnedObserverRuntime, "_ros_master_listening", side_effect=[False, True]):
                popen.side_effect = [type("P", (), {"pid": 10, "poll": lambda self: None})(), type("P", (), {"pid": 11, "poll": lambda self: None})(), type("P", (), {"pid": 12, "poll": lambda self: None})()]
                runtime.start()
                runtime.start_applied_capture()
            command = popen.call_args_list[2].args[0]
            self.assertIn(str(applied), command)
            self.assertIn("--max-bytes", command)
            self.assertIn("--raw-output", command)
            self.assertIn("--expected-channels", command)
            self._write_applied_payload(output, raw_output)
            runtime.wait_applied_topic_verified(timeout_seconds=0.01)

    def test_prearm_contact_gate_rejects_empty_or_unreplayable_payloads(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            spec = self._spec(root)
            for name in ("contacts", "gz"):
                path = root / name
                path.write_text("#!/bin/sh\n", encoding="utf-8")
                path.chmod(0o700)
            output, raw_output = spec.output.parent / "gazebo_contacts.jsonl", spec.output.parent / "gazebo_contacts_raw.jsonl"
            output.parent.mkdir(parents=True)
            spec = ObserverRuntimeSpec(spec.roscore, spec.python, spec.recorder, spec.model, spec.run_id, spec.output, spec.max_wall_seconds,
                                       contact_recorder=root / "contacts", gz=root / "gz", contact_output=output,
                                       contact_raw_output=raw_output, contact_collision_names=("wheel", "ground"))
            runtime = RunOwnedObserverRuntime(spec, enabled=True)
            self._write_contact_payload(output, raw_output, payload="time { sec: 1 nsec: 0 }")
            with self.assertRaises(ContractViolation):
                runtime.wait_contact_topic_verified(timeout_seconds=0.01)
            self._write_contact_payload(output, raw_output)
            output.write_bytes(output.read_bytes().replace(b'"h": "', b'"h": "0', 1))
            with self.assertRaises(ContractViolation):
                runtime.wait_contact_topic_verified(timeout_seconds=0.01)

    def test_prearm_applied_gate_rejects_topic_identity_conflict(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            spec = self._spec(root)
            for name in ("applied", "gz"):
                path = root / name
                path.write_text("#!/bin/sh\n", encoding="utf-8")
                path.chmod(0o700)
            output, raw_output = spec.output.parent / "gazebo_applied.jsonl", spec.output.parent / "gazebo_applied_raw.jsonl"
            output.parent.mkdir(parents=True)
            spec = ObserverRuntimeSpec(spec.roscore, spec.python, spec.recorder, spec.model, spec.run_id, spec.output, spec.max_wall_seconds,
                                       gz=root / "gz", applied_recorder=root / "applied", applied_output=output, applied_raw_output=raw_output)
            runtime = RunOwnedObserverRuntime(spec, enabled=True)
            # Write parsed and raw with different topic strings.
            header = {"schema_version": 2, "record_type": "header", "source": "gazebo_transport_applied_recorder", "run_id": "run-a", "read_only_contract": "gz_topic_list_info_echo_only", "parser_version": "applied-lf-v2"}
            self._write_v2(output, raw_output, header=header,
                           verified={"record_type": "topic_verified", "run_id": "run-a", "topic": "/gazebo/default/phase4/applied_sequence", "message_type": "gazebo.msgs.GzString", "monotonic_ns": 1},
                           parsed=[], raw=[])
            # Overwrite raw's topic with a different one
            raw_data = raw_output.read_bytes()
            raw_data = raw_data.replace(b"/phase4/applied_sequence", b"/phase4/different_topic")
            raw_output.write_bytes(raw_data)
            with self.assertRaisesRegex(ContractViolation, "suffix"):
                runtime.wait_applied_topic_verified(timeout_seconds=0.01)

    def test_prearm_applied_gate_accepts_any_expected_channel(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            spec = self._spec(root)
            for name in ("applied", "gz"):
                path = root / name
                path.write_text("#!/bin/sh\n", encoding="utf-8")
                path.chmod(0o700)
            output, raw_output = spec.output.parent / "gazebo_applied.jsonl", spec.output.parent / "gazebo_applied_raw.jsonl"
            output.parent.mkdir(parents=True)
            spec = ObserverRuntimeSpec(spec.roscore, spec.python, spec.recorder, spec.model, spec.run_id, spec.output, spec.max_wall_seconds,
                                       gz=root / "gz", applied_recorder=root / "applied", applied_output=output, applied_raw_output=raw_output)
            runtime = RunOwnedObserverRuntime(spec, enabled=True)
            self._write_applied_payload(output, raw_output, channel=4)
            runtime.wait_applied_topic_verified(timeout_seconds=0.01)

    def test_prearm_payload_gate_fail_closes_bad_jsonl_framing_and_capture_failure(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            spec = self._spec(root)
            for name in ("contacts", "gz"):
                path = root / name
                path.write_text("#!/bin/sh\n", encoding="utf-8")
                path.chmod(0o700)
            output, raw_output = spec.output.parent / "gazebo_contacts.jsonl", spec.output.parent / "gazebo_contacts_raw.jsonl"
            output.parent.mkdir(parents=True)
            spec = ObserverRuntimeSpec(spec.roscore, spec.python, spec.recorder, spec.model, spec.run_id, spec.output, spec.max_wall_seconds,
                                       contact_recorder=root / "contacts", gz=root / "gz", contact_output=output,
                                       contact_raw_output=raw_output, contact_collision_names=("wheel", "ground"))
            runtime = RunOwnedObserverRuntime(spec, enabled=True)
            for suffix in (b"\r", b"tail", b"\xff\n", b"\n"):
                self._write_contact_payload(output, raw_output)
                raw_output.write_bytes(raw_output.read_bytes() + suffix)
                with self.assertRaisesRegex(ContractViolation, "payload"):
                    runtime.wait_contact_topic_verified(timeout_seconds=0.01)
            self._write_contact_payload(output, raw_output)
            marker = json.dumps({"record_type": "capture_failure", "run_id": "run-a", "reason": "parser_failure"}).encode("utf-8") + b"\n"
            output.write_bytes(output.read_bytes() + marker)
            raw_output.write_bytes(raw_output.read_bytes() + marker)
            with self.assertRaisesRegex(ContractViolation, "payload"):
                runtime.wait_contact_topic_verified(timeout_seconds=0.01)

    def test_refuses_an_existing_ros_master_before_any_run_owned_process(self):
        with tempfile.TemporaryDirectory() as directory:
            runtime = RunOwnedObserverRuntime(self._spec(Path(directory)), enabled=True)
            with patch.object(RunOwnedObserverRuntime, "_ros_master_listening", return_value=True), patch("scripts.native_sdf_recovery.runtime_observer.subprocess.Popen") as popen:
                with self.assertRaisesRegex(ContractViolation, "already occupied"):
                    runtime.start()
            popen.assert_not_called()

    def test_cleanup_refuses_reused_pid_without_signalling_it(self):
        with tempfile.TemporaryDirectory() as directory:
            runtime = RunOwnedObserverRuntime(self._spec(Path(directory)), enabled=True)
            process = type("P", (), {"poll": lambda self: None})()
            runtime._processes = [(process, OwnedProcess(10, "old", ("roscore",)))]
            with patch.object(OwnedProcess, "still_matches", return_value=False), patch("os.killpg") as killpg:
                with self.assertRaisesRegex(ContractViolation, "identity changed"):
                    runtime.terminate_owned()
            killpg.assert_not_called()

    def test_cleanup_signals_only_owned_observer_process_groups(self):
        with tempfile.TemporaryDirectory() as directory:
            runtime = RunOwnedObserverRuntime(self._spec(Path(directory)), enabled=True)
            class Process:
                def __init__(self): self.calls = 0
                def poll(self):
                    self.calls += 1
                    return None if self.calls == 1 else 0
            runtime._processes = [(Process(), OwnedProcess(10, "ticks", ("roscore",)))]
            with patch.object(OwnedProcess, "still_matches", return_value=True), patch("os.killpg") as killpg:
                runtime.terminate_owned()
            killpg.assert_called_once_with(10, signal.SIGINT)


if __name__ == "__main__":
    unittest.main()

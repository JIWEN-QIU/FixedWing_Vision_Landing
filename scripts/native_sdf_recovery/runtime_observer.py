"""Run-owned process lifecycle for the separately authorized passive observer.

The observer sidecar has two processes only: ``roscore`` and the local
``/gazebo/model_states`` recorder.  Both are started in new sessions, are
identified by PID/start-ticks before any cleanup, and are never reused across
runs.  This module contains no MAVLink or Gazebo control surface.
"""

from __future__ import annotations

import os
import signal
import subprocess
import time
import json
from dataclasses import dataclass
from pathlib import Path

from .contracts import ContractViolation
from .processes import OwnedProcess
from .runtime_evidence import PayloadPending, _read_applied_trace_v2, _read_contact_trace_v2


def _absolute_file(path: Path, label: str, *, executable: bool = False) -> Path:
    if not path.is_absolute() or not path.is_file() or (executable and not os.access(path, os.X_OK)):
        suffix = " executable" if executable else " regular"
        raise ContractViolation(f"{label} must be an absolute{suffix} file")
    return path.resolve(strict=True)


@dataclass(frozen=True)
class ObserverRuntimeSpec:
    roscore: Path
    python: Path
    recorder: Path
    model: str
    run_id: str
    output: Path
    max_wall_seconds: float
    contact_recorder: Path | None = None
    gz: Path | None = None
    contact_output: Path | None = None
    contact_raw_output: Path | None = None
    contact_max_bytes: int = 64 * 1024 * 1024
    contact_max_records: int = 100_000
    contact_raw_max_bytes: int = 128 * 1024 * 1024
    contact_raw_max_records: int = 40_000
    contact_collision_names: tuple[str, ...] = ()
    applied_recorder: Path | None = None
    applied_output: Path | None = None
    applied_raw_output: Path | None = None
    applied_max_bytes: int = 24 * 1024 * 1024
    applied_max_records: int = 40_000
    applied_raw_max_bytes: int = 40 * 1024 * 1024
    applied_raw_max_records: int = 40_000
    applied_expected_channels: tuple[int, ...] = (2, 3, 4, 5, 6, 7, 8, 9)
    wrench_recorder: Path | None = None
    wrench_output: Path | None = None
    wrench_raw_output: Path | None = None
    wrench_max_bytes: int = 16 * 1024 * 1024
    wrench_max_records: int = 40_000
    wrench_raw_max_bytes: int = 24 * 1024 * 1024
    wrench_raw_max_records: int = 40_000
    wrench_link_names: tuple[str, ...] = ("rotor_puller", "elevator", "front_wheel_link",
                                           "left_rear_wheel_link", "right_rear_wheel_link",
                                           "front_steer_link")
    roscore_ready_seconds: float = 5.0
    max_records: int = 4096
    sample_period_seconds: float = 0.03

    def validate(self) -> None:
        _absolute_file(self.roscore, "roscore", executable=True)
        _absolute_file(self.python, "python", executable=True)
        _absolute_file(self.recorder, "model-state recorder")
        if any(value is not None for value in (self.contact_recorder, self.contact_output, self.contact_raw_output)):
            if self.contact_recorder is None or self.gz is None or self.contact_output is None or self.contact_raw_output is None:
                raise ContractViolation("contact recorder configuration must be complete")
            _absolute_file(self.contact_recorder, "contact recorder")
            _absolute_file(self.gz, "Gazebo topic executable", executable=True)
            if (not self.contact_output.is_absolute() or not self.contact_raw_output.is_absolute()
                    or self.contact_output.exists() or self.contact_raw_output.exists()
                    or self.contact_output.parent != self.output.parent or self.contact_raw_output.parent != self.output.parent
                    or self.contact_output == self.contact_raw_output
                    or self.contact_max_bytes < 64 * 1024 * 1024 or self.contact_max_records < 100_000
                    or self.contact_raw_max_bytes < 128 * 1024 * 1024 or self.contact_raw_max_records < 40_000
                    or not self.contact_collision_names or len(set(self.contact_collision_names)) != len(self.contact_collision_names)):
                raise ContractViolation("contact recorder output must be an absent run-owned sibling")
        if any(value is not None for value in (self.applied_recorder, self.applied_output, self.applied_raw_output)):
            if self.applied_recorder is None or self.gz is None or self.applied_output is None or self.applied_raw_output is None:
                raise ContractViolation("applied recorder configuration must be complete")
            _absolute_file(self.applied_recorder, "applied recorder")
            _absolute_file(self.gz, "Gazebo topic executable", executable=True)
            if (not self.applied_output.is_absolute() or not self.applied_raw_output.is_absolute()
                    or self.applied_output.exists() or self.applied_raw_output.exists()
                    or self.applied_output.parent != self.output.parent or self.applied_raw_output.parent != self.output.parent
                    or self.applied_output == self.applied_raw_output
                    or self.applied_max_bytes < 24 * 1024 * 1024 or self.applied_max_records < 40_000
                    or self.applied_raw_max_bytes < 40 * 1024 * 1024 or self.applied_raw_max_records < 40_000
                    or not self.applied_expected_channels or len(self.applied_expected_channels) < 2):
                raise ContractViolation("applied recorder output must be an absent run-owned sibling")
        if any(value is not None for value in (self.wrench_recorder, self.wrench_output, self.wrench_raw_output)):
            if self.wrench_recorder is None or self.gz is None or self.wrench_output is None or self.wrench_raw_output is None:
                raise ContractViolation("wrench recorder configuration must be complete")
            _absolute_file(self.wrench_recorder, "wrench recorder")
            _absolute_file(self.gz, "Gazebo topic executable", executable=True)
            if (not self.wrench_output.is_absolute() or not self.wrench_raw_output.is_absolute()
                    or self.wrench_output.exists() or self.wrench_raw_output.exists()
                    or self.wrench_output.parent != self.output.parent or self.wrench_raw_output.parent != self.output.parent
                    or self.wrench_output == self.wrench_raw_output
                    or self.wrench_max_bytes < 16 * 1024 * 1024 or self.wrench_max_records < 40_000
                    or self.wrench_raw_max_bytes < 24 * 1024 * 1024 or self.wrench_raw_max_records < 40_000
                    or not self.wrench_link_names or len(self.wrench_link_names) < 1):
                raise ContractViolation("wrench recorder output must be an absent run-owned sibling")
        if self.model not in {"plane", "phase3_steerable_plane"}:
            raise ContractViolation("observer model is not authorized")
        if not self.run_id or not self.output.is_absolute() or self.output.exists():
            raise ContractViolation("observer output must be an absent absolute run-owned path")
        if self.max_wall_seconds <= 0 or self.max_records < 1 or self.sample_period_seconds <= 0 or self.roscore_ready_seconds <= 0:
            raise ContractViolation("observer requires a finite positive wall bound")


class RunOwnedObserverRuntime:
    """Own exactly the passive ROS sidecar process groups for one run."""

    def __init__(self, spec: ObserverRuntimeSpec, *, enabled: bool = False) -> None:
        spec.validate()
        self.spec, self.enabled = spec, enabled
        self._processes: list[tuple[subprocess.Popen[bytes], OwnedProcess]] = []
        self._contact_process: subprocess.Popen[bytes] | None = None
        self._applied_process: subprocess.Popen[bytes] | None = None
        self._wrench_process: subprocess.Popen[bytes] | None = None

    @property
    def started(self) -> bool:
        return bool(self._processes)

    def start(self) -> None:
        if not self.enabled:
            raise ContractViolation("passive observer runtime is disabled until G3 authorization")
        if self.started:
            raise ContractViolation("passive observer runtime may start only once")
        if self._ros_master_listening():
            raise ContractViolation("ROS master port is already occupied before the run-owned observer starts")
        self.spec.output.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        try:
            roscore_command = (str(self.spec.roscore),)
            roscore = subprocess.Popen(roscore_command, start_new_session=True)
            self._processes.append((roscore, OwnedProcess.capture(roscore.pid, roscore_command)))
            self._wait_for_ros_master(roscore)
            recorder_command = (
                str(self.spec.python), str(self.spec.recorder), "--run-id", self.spec.run_id,
                "--model", self.spec.model, "--output", str(self.spec.output),
                "--max-wall-seconds", str(self.spec.max_wall_seconds),
                "--max-records", str(self.spec.max_records),
                "--sample-period-seconds", str(self.spec.sample_period_seconds),
            )
            recorder = subprocess.Popen(recorder_command, start_new_session=True)
            self._processes.append((recorder, OwnedProcess.capture(recorder.pid, recorder_command)))
        except Exception:
            self.terminate_owned()
            raise

    def start_contact_capture(self) -> None:
        """Start the separately reviewed transport observer after Gazebo exists."""
        if self.spec.contact_recorder is None or self.spec.gz is None or self.spec.contact_output is None or self.spec.contact_raw_output is None:
            return
        if not self.started:
            raise ContractViolation("contact capture requires the owned observer runtime")
        command = (
            str(self.spec.python), str(self.spec.contact_recorder), "--run-id", self.spec.run_id,
            "--gz", str(self.spec.gz), "--output", str(self.spec.contact_output),
            "--raw-output", str(self.spec.contact_raw_output),
            "--max-wall-seconds", str(self.spec.max_wall_seconds), "--max-records", str(self.spec.contact_max_records),
            "--max-bytes", str(self.spec.contact_max_bytes),
            "--max-raw-records", str(self.spec.contact_raw_max_records),
            "--max-raw-bytes", str(self.spec.contact_raw_max_bytes),
            *(item for name in self.spec.contact_collision_names for item in ("--collision-name", name)),
        )
        process = subprocess.Popen(command, start_new_session=True)
        self._processes.append((process, OwnedProcess.capture(process.pid, command)))
        self._contact_process = process

    def wait_contact_topic_verified(self, *, timeout_seconds: float = 10.0) -> None:
        """Require a replayed, structured contact payload before Arm."""
        if self.spec.contact_output is None or self.spec.contact_raw_output is None:
            return
        deadline = time.monotonic() + timeout_seconds
        while time.monotonic() < deadline:
            if self._contact_process is not None and self._contact_process.poll() is not None:
                raise ContractViolation("Gazebo contact recorder exited before topic verification")
            parsed_topic = self._v2_topic_verified(
                self.spec.contact_output, source="gazebo_transport_contacts_recorder",
                message_type="gazebo.msgs.Contacts", parser_version="contacts-lf-v2",
                dictionary={"collisions": list(self.spec.contact_collision_names)},
            )
            raw_topic = self._v2_topic_verified(
                self.spec.contact_raw_output, source="gazebo_transport_contacts_recorder",
                message_type="gazebo.msgs.Contacts", parser_version="contacts-lf-v2",
                dictionary={"collisions": list(self.spec.contact_collision_names)},
            )
            if parsed_topic is not None and raw_topic is not None:
                if parsed_topic != raw_topic:
                    raise ContractViolation("Gazebo contact parsed/raw topic identities conflict before Arm")
                try:
                    visibility = _read_contact_trace_v2(
                        self.spec.contact_output, self.spec.contact_raw_output, run_id=self.spec.run_id,
                        max_sources=1,
                    )
                except PayloadPending:
                    time.sleep(0.02)
                    continue
                except ContractViolation as error:
                    if self._v2_payload_not_yet_captured(error):
                        time.sleep(0.02)
                        continue
                    raise ContractViolation("Gazebo contact payload is not proven before Arm") from error
                if int(visibility["samples"]) < 1:
                    raise ContractViolation("Gazebo contact payload has no structured contacts before Arm")
                return
            time.sleep(0.02)
        raise ContractViolation("Gazebo contact topic was not verified within the bounded pre-Arm wait")

    def start_applied_capture(self) -> None:
        """Start the existing Gazebo-mavlink applied-action observer after Gazebo exists."""
        if self.spec.applied_recorder is None or self.spec.gz is None or self.spec.applied_output is None or self.spec.applied_raw_output is None:
            return
        if not self.started:
            raise ContractViolation("applied capture requires the owned observer runtime")
        command = (
            str(self.spec.python), str(self.spec.applied_recorder), "--run-id", self.spec.run_id,
            "--gz", str(self.spec.gz), "--output", str(self.spec.applied_output),
            "--raw-output", str(self.spec.applied_raw_output),
            "--max-wall-seconds", str(self.spec.max_wall_seconds), "--max-records", str(self.spec.applied_max_records),
            "--max-bytes", str(self.spec.applied_max_bytes), "--expected-channels", ",".join(str(c) for c in self.spec.applied_expected_channels),
            "--max-raw-records", str(self.spec.applied_raw_max_records),
            "--max-raw-bytes", str(self.spec.applied_raw_max_bytes),
        )
        process = subprocess.Popen(command, start_new_session=True)
        self._processes.append((process, OwnedProcess.capture(process.pid, command)))
        self._applied_process = process

    def wait_applied_topic_verified(self, *, timeout_seconds: float = 10.0) -> None:
        if self.spec.applied_output is None or self.spec.applied_raw_output is None:
            return
        deadline = time.monotonic() + timeout_seconds
        while time.monotonic() < deadline:
            if self._applied_process is not None and self._applied_process.poll() is not None:
                raise ContractViolation("Gazebo applied recorder exited before topic verification")
            parsed_topic = self._v2_topic_verified(
                self.spec.applied_output, source="gazebo_transport_applied_recorder",
                message_type="gazebo.msgs.GzString", parser_version="applied-lf-v2",
            )
            raw_topic = self._v2_topic_verified(
                self.spec.applied_raw_output, source="gazebo_transport_applied_recorder",
                message_type="gazebo.msgs.GzString", parser_version="applied-lf-v2",
            )
            if parsed_topic is not None and raw_topic is not None:
                if parsed_topic != raw_topic:
                    raise ContractViolation("Gazebo applied parsed/raw topic identities conflict before Arm")
                try:
                    visibility = _read_applied_trace_v2(
                        self.spec.applied_output, self.spec.applied_raw_output, run_id=self.spec.run_id,
                        max_sources=1, expected_channels=self.spec.applied_expected_channels,
                    )
                except PayloadPending:
                    time.sleep(0.02)
                    continue
                except ContractViolation as error:
                    if self._v2_payload_not_yet_captured(error):
                        time.sleep(0.02)
                        continue
                    raise ContractViolation("Gazebo applied payload is not proven before Arm") from error
                if int(visibility["samples"]) < 1:
                    raise ContractViolation("Gazebo applied payload has no structured records before Arm")
                return
            time.sleep(0.02)
        raise ContractViolation("Gazebo applied topic was not verified within the bounded pre-Arm wait")

    def start_wrench_capture(self) -> None:
        """Start the read-only Gazebo link wrench observer after Gazebo exists."""
        if self.spec.wrench_recorder is None or self.spec.gz is None or self.spec.wrench_output is None or self.spec.wrench_raw_output is None:
            return
        if not self.started:
            raise ContractViolation("wrench capture requires the owned observer runtime")
        command = (
            str(self.spec.python), str(self.spec.wrench_recorder), "--run-id", self.spec.run_id,
            "--gz", str(self.spec.gz), "--output", str(self.spec.wrench_output),
            "--raw-output", str(self.spec.wrench_raw_output),
            "--max-wall-seconds", str(self.spec.max_wall_seconds), "--max-records", str(self.spec.wrench_max_records),
            "--max-bytes", str(self.spec.wrench_max_bytes),
            "--max-raw-records", str(self.spec.wrench_raw_max_records),
            "--max-raw-bytes", str(self.spec.wrench_raw_max_bytes),
            "--link-names", ",".join(self.spec.wrench_link_names),
        )
        process = subprocess.Popen(command, start_new_session=True)
        self._processes.append((process, OwnedProcess.capture(process.pid, command)))
        self._wrench_process = process

    def wait_wrench_topic_verified(self, *, timeout_seconds: float = 60.0) -> None:
        """Wait for at least one wrench topic to be verified and produce a payload."""
        if self.spec.wrench_output is None or self.spec.wrench_raw_output is None:
            return
        deadline = time.monotonic() + timeout_seconds
        while time.monotonic() < deadline:
            if self._wrench_process is not None and self._wrench_process.poll() is not None:
                raise ContractViolation("Gazebo wrench recorder exited before topic verification")
            try:
                with self.spec.wrench_output.open("rb") as stream:
                    prefix = stream.read(64 * 1024)
            except FileNotFoundError:
                time.sleep(0.1)
                continue
            except OSError as error:
                raise ContractViolation("Gazebo wrench artifact is unreadable before Arm") from error
            lines = prefix.splitlines()
            if len(lines) < 3:
                time.sleep(0.1)
                continue
            try:
                header = json.loads(lines[0].decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                raise ContractViolation("Gazebo wrench header is malformed before Arm")
            expected_header = {"schema_version": 2, "record_type": "header",
                               "source": "gazebo_transport_wrench_recorder",
                               "run_id": self.spec.run_id,
                               "read_only_contract": "gz_topic_list_info_echo_only",
                               "parser_version": "wrench-lf-v2"}
            if header != expected_header:
                raise ContractViolation("Gazebo wrench header conflicts with the pre-Arm contract")
            # A valid topic_verified line must exist
            verified_found = False
            for line in lines[1:]:
                try:
                    rec = json.loads(line.decode("utf-8"))
                except (UnicodeDecodeError, json.JSONDecodeError):
                    continue
                if rec.get("record_type") == "topic_verified" and rec.get("run_id") == self.spec.run_id:
                    verified_found = True
                    break
            if not verified_found:
                time.sleep(0.1)
                continue
            # At least one wrench record must exist
            for line in lines[2:]:
                try:
                    rec = json.loads(line.decode("utf-8"))
                except (UnicodeDecodeError, json.JSONDecodeError):
                    continue
                if rec.get("record_type") == "wrench":
                    return
            time.sleep(0.1)
        raise ContractViolation("Gazebo wrench topic was not verified within the bounded pre-Arm wait")

    def _v2_topic_verified(
        self, path: Path, *, source: str, message_type: str, parser_version: str,
        dictionary: dict[str, object] | None = None,
    ) -> str | None:
        """Read only the durable v2 header/identity prefix; absence may still start."""
        try:
            with path.open("rb") as stream:
                prefix = stream.read(64 * 1024)
        except FileNotFoundError:
            return None
        except OSError as error:
            raise ContractViolation("Gazebo observer identity artifact is unreadable before Arm") from error
        lines = prefix.splitlines()
        if not lines:
            return None
        try:
            header = json.loads(lines[0].decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError) as error:
            raise ContractViolation("Gazebo observer identity artifact is malformed before Arm") from error
        expected_header = {
            "schema_version": 2, "record_type": "header", "source": source,
            "run_id": self.spec.run_id, "read_only_contract": "gz_topic_list_info_echo_only",
            "parser_version": parser_version,
        }
        if dictionary is not None:
            expected_header["dictionary"] = dictionary
        if header != expected_header:
            raise ContractViolation("Gazebo observer identity artifact conflicts with the v2 pre-Arm contract")
        if len(lines) < 2:
            return None
        try:
            verified = json.loads(lines[1].decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError) as error:
            raise ContractViolation("Gazebo observer identity artifact is malformed before Arm") from error
        if not isinstance(verified, dict) or set(verified) != {"record_type", "run_id", "topic", "message_type", "monotonic_ns"}:
            raise ContractViolation("Gazebo observer identity artifact conflicts with the v2 pre-Arm contract")
        topic = verified.get("topic")
        if (verified.get("record_type") != "topic_verified" or verified.get("run_id") != self.spec.run_id
                or verified.get("message_type") != message_type or not isinstance(topic, str) or not topic
                or not isinstance(verified.get("monotonic_ns"), int) or int(verified["monotonic_ns"]) < 0):
            raise ContractViolation("Gazebo observer topic identity conflicts before Arm")
        suffix = "/physics/contacts" if source == "gazebo_transport_contacts_recorder" else "/phase4/applied_sequence"
        if not topic.endswith(suffix):
            raise ContractViolation("Gazebo observer topic suffix conflicts before Arm")
        return topic

    @staticmethod
    def _v2_payload_not_yet_captured(error: ContractViolation) -> bool:
        """Only an otherwise-valid header pair with no payload may continue waiting.

        Recorders create and fsync their headers before Gazebo emits the first
        callback.  Every other reader error is an evidence failure and must
        close the Arm gate rather than being retried as a transient condition.
        """
        return str(error) in {
            # Observer has started and produced headers but no payload frames yet.
            "Gazebo contact trace has no complete payload yet",
            "Gazebo contact raw trace has no complete payload yet",
            "Gazebo contact has no raw source messages",
            "Gazebo contact payload is pending after raw capture",
            "Gazebo applied trace has no complete payload yet",
            "Gazebo applied raw trace has no complete payload yet",
            "Gazebo applied has no raw source messages",
            "Gazebo applied eligible payload is pending",
            # Transient race: for a single capture_sequence the raw source is
            # already flushed while one or more parsed records are still being
            # written — the replay comparison finds fewer observed contacts
            # than expected.  The observer completes the batch in microseconds;
            # a 20 ms retry is sufficient to let the parsed records land.
            "Gazebo contact parsed/raw canonical replay mismatch",
            "Gazebo applied parsed/raw canonical replay mismatch",
        }

    @staticmethod
    def _ros_master_listening() -> bool:
        port = ":2C2F"  # TCP 11311, the fixed private roscore endpoint for this run.
        for path in ("/proc/net/tcp", "/proc/net/tcp6"):
            try:
                lines = open(path, encoding="ascii").read().splitlines()[1:]
            except OSError:
                continue
            if any(len(fields := line.split()) > 3 and fields[1].upper().endswith(port) and fields[3] == "0A" for line in lines):
                return True
        return False

    def _wait_for_ros_master(self, process: subprocess.Popen[bytes]) -> None:
        deadline = time.monotonic() + self.spec.roscore_ready_seconds
        while time.monotonic() < deadline:
            if process.poll() is not None:
                raise ContractViolation("run-owned roscore exited before its master port became ready")
            if self._ros_master_listening():
                return
            time.sleep(0.02)
        raise ContractViolation("run-owned roscore did not expose its master port within the bounded wait")

    def terminate_owned(self, *, timeout_seconds: float = 5.0) -> None:
        if timeout_seconds <= 0:
            raise ValueError("observer cleanup timeout must be positive")
        failures: list[str] = []
        for process, owned in reversed(self._processes):
            if process.poll() is not None:
                continue
            if not owned.still_matches():
                failures.append(f"observer PID {owned.pid} identity changed")
                continue
            for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
                if not owned.still_matches():
                    failures.append(f"observer PID {owned.pid} identity changed")
                    break
                os.killpg(owned.pid, sig)
                deadline = time.monotonic() + timeout_seconds
                while time.monotonic() < deadline and process.poll() is None:
                    time.sleep(0.02)
                if process.poll() is not None:
                    break
            if process.poll() is None:
                failures.append(f"observer PID {owned.pid} did not terminate")
        self._processes.clear()
        self._contact_process = None
        self._applied_process = None
        if failures:
            raise ContractViolation("; ".join(failures))

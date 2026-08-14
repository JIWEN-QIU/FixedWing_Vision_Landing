"""Read-only live callbacks and post-stop evidence finalization for G3.

The live phase reads only an append-only model-state JSONL file and observes
the existence/stability of PX4's ULog.  After the owned process groups stop,
the finalizer copies exactly one stable ULog and emits the transparently
labelled host-receive clock mapping.  It never invokes ROS, Gazebo, MAVLink,
or any process-control API.
"""

from __future__ import annotations

import json
import os
import shutil
import math
import hashlib
import importlib.util
from functools import lru_cache
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Callable

from .clock_bridge import (
    GazeboPositionSample,
    GroundtruthClockBridge,
    Px4GroundtruthSample,
    calibrate_groundtruth_position_bridge,
    write_clock_mapping,
)
from .contracts import ContractViolation
from .mavlink_adapter import PassiveIncomingTimeline
from .monitor import ReadinessObservation, TraceObservation
from .observer import JsonlModelStateObserver, LinkStateBatch, ModelState, PassiveULogDiscovery


@dataclass(frozen=True)
class LiveEvidencePolicy:
    max_trace_read_bytes: int
    max_trace_records: int
    ulog_min_bytes: int
    ulog_max_candidates: int
    max_host_receive_skew_ns: int
    max_residual_ns: int
    association_window_ns: int
    max_abs_roll_pitch_rad: float
    minimum_model_z_m: float
    max_gazebo_sample_age_seconds: float
    liftoff_height_gain_m: float = 0.20
    liftoff_dwell_seconds: float = 0.20
    groundtruth_min_speed_m_s: float = 5.0
    groundtruth_max_position_residual_m: float = 1.0
    max_transport_trace_read_bytes: int = 33_554_432
    max_transport_trace_records: int = 40_000

    def validate(self) -> None:
        if any(value <= 0 for value in (
            self.max_trace_read_bytes, self.max_trace_records, self.ulog_min_bytes,
            self.ulog_max_candidates, self.max_host_receive_skew_ns,
            self.association_window_ns, self.max_transport_trace_read_bytes,
            self.max_transport_trace_records,
        )) or self.max_residual_ns < 0 or not math.isfinite(self.max_abs_roll_pitch_rad) or not math.isfinite(self.minimum_model_z_m) or not math.isfinite(self.max_gazebo_sample_age_seconds) or self.max_gazebo_sample_age_seconds <= 0 or not 0 < self.max_abs_roll_pitch_rad < math.pi or not math.isfinite(self.liftoff_height_gain_m) or self.liftoff_height_gain_m <= 0 or not math.isfinite(self.liftoff_dwell_seconds) or self.liftoff_dwell_seconds <= 0 or not math.isfinite(self.groundtruth_min_speed_m_s) or self.groundtruth_min_speed_m_s <= 0 or not math.isfinite(self.groundtruth_max_position_residual_m) or self.groundtruth_max_position_residual_m <= 0:
            raise ContractViolation("live evidence policy has invalid bounds")


class GazeboModelStateCallbacks:
    """Cache one JSONL poll so monitor readiness and trace share the same read."""

    def __init__(self, path: Path, *, run_id: str, policy: LiveEvidencePolicy) -> None:
        policy.validate()
        self._reader = JsonlModelStateObserver(
            path, run_id=run_id, max_read_bytes=policy.max_trace_read_bytes,
            max_records=policy.max_trace_records,
        )
        self._policy = policy
        self._cached: tuple[ModelState, ...] = ()
        self._last_state_monotonic_ns: int | None = None
        self._ground_z_m: float | None = None
        self._liftoff_candidate_sim_ns: int | None = None

    def readiness(self) -> ReadinessObservation:
        batch = self._reader.read_new()
        self._cached = batch.model_states
        if batch.model_states:
            self._last_state_monotonic_ns = batch.model_states[-1].monotonic_ns
        if self._last_state_monotonic_ns is None:
            return ReadinessObservation(ready=False)
        age_ns = time.monotonic_ns() - self._last_state_monotonic_ns
        if age_ns > int(self._policy.max_gazebo_sample_age_seconds * 1_000_000_000):
            return ReadinessObservation(
                ready=False,
                safety_triggered=True,
                reason="read-only evidence guard: Gazebo trajectory is stale",
            )
        return ReadinessObservation(ready=True)

    def trace(self) -> TraceObservation:
        events, self._cached = self._cached, ()
        for state in events:
            if state.position_xyz[2] < self._policy.minimum_model_z_m:
                return TraceObservation(
                    safety_triggered=True,
                    reason=("read-only anomaly guard: Gazebo model z below "
                            f"{self._policy.minimum_model_z_m:.3f} m"),
                    events=events,
                )
            roll, pitch = _roll_pitch(state.orientation_xyzw)
            if abs(roll) > self._policy.max_abs_roll_pitch_rad or abs(pitch) > self._policy.max_abs_roll_pitch_rad:
                return TraceObservation(
                    safety_triggered=True,
                    reason=("read-only anomaly guard: Gazebo model roll/pitch exceeds "
                            f"{self._policy.max_abs_roll_pitch_rad:.6f} rad"),
                    events=events,
                )
            # The stock plane has no wheels.  Its read-only liftoff witness is
            # therefore sustained base-ground separation from the lowest
            # observed settled base height.  Completion only bounds the live
            # observation; the post-stop ULog/Gazebo audit remains mandatory.
            if self._ground_z_m is None or state.position_xyz[2] < self._ground_z_m:
                self._ground_z_m = state.position_xyz[2]
            height_gain = state.position_xyz[2] - self._ground_z_m
            if height_gain >= self._policy.liftoff_height_gain_m:
                if self._liftoff_candidate_sim_ns is None:
                    self._liftoff_candidate_sim_ns = state.gazebo_sim_ns
                elif state.gazebo_sim_ns - self._liftoff_candidate_sim_ns >= int(self._policy.liftoff_dwell_seconds * 1_000_000_000):
                    return TraceObservation(
                        complete=True,
                        reason="read-only stock base-ground liftoff witness completed",
                        landed=False,
                        events=events,
                    )
            else:
                self._liftoff_candidate_sim_ns = None
        return TraceObservation(events=events)


def _roll_pitch(orientation_xyzw: tuple[float, float, float, float]) -> tuple[float, float]:
    """Return Gazebo quaternion roll and pitch for a read-only guard."""
    x, y, z, w = orientation_xyzw
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    sine = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sine) if abs(sine) >= 1.0 else math.asin(sine)
    return roll, pitch


class ULogCallbacks:
    """Bounded passive ULog readiness; live parsing waits for post-stop stability."""

    def __init__(self, root: Path, *, not_before_wall_ns: int, policy: LiveEvidencePolicy) -> None:
        policy.validate()
        self._discovery = PassiveULogDiscovery(
            root, not_before_wall_ns=not_before_wall_ns,
            min_bytes=policy.ulog_min_bytes, max_candidates=policy.ulog_max_candidates,
        )

    def readiness(self) -> ReadinessObservation:
        return ReadinessObservation(ready=self._discovery.readiness().ready)

    @staticmethod
    def trace() -> TraceObservation:
        return TraceObservation()


@dataclass(frozen=True)
class DynamicAudit:
    """Post-stop, calibrated flight-event verdict with no control authority."""

    decision: str
    supports_safety_completion: bool
    artifact: dict[str, object]
    bridge: GroundtruthClockBridge

    @property
    def contract(self) -> str:
        return self.bridge.contract

    @property
    def paired_samples(self) -> int:
        return self.bridge.paired_samples


def _write_json_exclusive(path: Path, payload: dict[str, object], *, label: str) -> None:
    if path.exists():
        raise ContractViolation(f"{label} destination already exists")
    encoded = json.dumps(payload, sort_keys=True, separators=(",", ":"), indent=2).encode("utf-8") + b"\n"
    try:
        with path.open("xb") as stream:
            stream.write(encoded)
            stream.flush()
            os.fsync(stream.fileno())
    except FileExistsError as error:
        raise ContractViolation(f"{label} destination already exists") from error
    directory_fd = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(directory_fd)
    finally:
        os.close(directory_fd)


def _read_contact_trace_v1(path: Path, *, run_id: str, max_bytes: int, max_records: int) -> dict[str, object]:
    """Validate immutable, passive Gazebo transport contact evidence."""
    if not path.is_file() or path.stat().st_size > max_bytes:
        raise ContractViolation("Gazebo contact trace is absent or exceeds its bounded budget")
    try:
        records = [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()]
    except (OSError, json.JSONDecodeError) as error:
        raise ContractViolation("Gazebo contact trace is unreadable") from error
    if len(records) < 3 or len(records) > max_records + 2:
        raise ContractViolation("Gazebo contact trace has no bounded contact evidence")
    header, verified, *contacts = records
    if header != {"schema_version": 1, "record_type": "header", "source": "gazebo_transport_contacts_recorder", "run_id": run_id, "read_only_contract": "gz_topic_list_info_echo_only"}:
        raise ContractViolation("Gazebo contact trace header is invalid")
    if not isinstance(verified, dict) or verified.get("record_type") != "topic_verified" or verified.get("run_id") != run_id or verified.get("message_type") != "gazebo.msgs.Contacts" or not isinstance(verified.get("topic"), str):
        raise ContractViolation("Gazebo contact topic identity is invalid")
    last_sequence = 0
    for record in contacts:
        if isinstance(record, dict) and record.get("record_type") == "capture_limit_reached":
            raise ContractViolation("Gazebo contact trace reached a capture limit")
        if not isinstance(record, dict) or record.get("record_type") != "gazebo_contact_raw" or record.get("run_id") != run_id or record.get("topic") != verified["topic"] or record.get("message_type") != "gazebo.msgs.Contacts":
            raise ContractViolation("Gazebo contact trace record identity is invalid")
        try:
            sequence, received, sim = int(record["sequence"]), int(record["received_monotonic_ns"]), int(record["gazebo_sim_ns"])
            pairs = record["collision_pairs"]
        except (KeyError, TypeError, ValueError) as error:
            raise ContractViolation("Gazebo contact trace record is malformed") from error
        raw_text, raw_digest = record.get("raw_protobuf_text"), record.get("raw_protobuf_sha256")
        if sequence <= last_sequence or received < 0 or sim < 0 or not isinstance(pairs, list) or not pairs or (not isinstance(raw_text, str) and not (isinstance(raw_digest, str) and len(raw_digest) == 64)):
            raise ContractViolation("Gazebo contact trace record violates its passive contract")
        last_sequence = sequence
    return {"topic": verified["topic"], "samples": len(contacts), "first_gazebo_sim_ns": contacts[0]["gazebo_sim_ns"], "last_gazebo_sim_ns": contacts[-1]["gazebo_sim_ns"]}


def _read_applied_trace_v1(path: Path, *, run_id: str, max_bytes: int, max_records: int) -> dict[str, object]:
    """Validate passive Gazebo-mavlink application records, not physics causality."""
    if not path.is_file() or path.stat().st_size > max_bytes:
        raise ContractViolation("Gazebo applied trace is absent or exceeds its bounded budget")
    try:
        records = [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()]
    except (OSError, json.JSONDecodeError) as error:
        raise ContractViolation("Gazebo applied trace is unreadable") from error
    if len(records) < 3 or len(records) > max_records + 2:
        raise ContractViolation("Gazebo applied trace has no bounded applied evidence")
    header, verified, *applied = records
    if header != {"schema_version": 1, "record_type": "header", "source": "gazebo_transport_applied_recorder", "run_id": run_id, "read_only_contract": "gz_topic_list_info_echo_only"}:
        raise ContractViolation("Gazebo applied trace header is invalid")
    if not isinstance(verified, dict) or verified.get("record_type") != "topic_verified" or verified.get("run_id") != run_id or verified.get("message_type") != "gazebo.msgs.GzString" or not isinstance(verified.get("topic"), str):
        raise ContractViolation("Gazebo applied topic identity is invalid")
    # ``gz topic -e`` preserves its own receive order, but Gazebo transport can
    # deliver adjacent source publications out of simulation-time order.  Keep
    # that fact visible instead of rejecting otherwise intact passive evidence.
    # The local capture and receive clocks are the only ordering guarantees of
    # this recorder; consumers that compare source time must sort explicitly.
    last_sequence, last_received = 0, -1
    source_times: list[int] = []
    out_of_order_source_samples = 0
    max_source_reorder_ns = 0
    previous_source_sim: int | None = None
    for record in applied:
        if isinstance(record, dict) and record.get("record_type") == "capture_limit_reached":
            raise ContractViolation("Gazebo applied trace reached a capture limit")
        if not isinstance(record, dict) or record.get("record_type") != "gazebo_applied_actuator_raw" or record.get("run_id") != run_id or record.get("topic") != verified["topic"] or record.get("message_type") != "gazebo.msgs.GzString":
            raise ContractViolation("Gazebo applied trace record identity is invalid")
        try:
            sequence, received, sim = int(record["sequence"]), int(record["received_monotonic_ns"]), int(record["gazebo_sim_ns"])
            applied_sequence, hrt_us, channel = int(record["applied_sequence"]), int(record["px4_hrt_us"]), int(record["channel"])
        except (KeyError, TypeError, ValueError) as error:
            raise ContractViolation("Gazebo applied trace record is malformed") from error
        raw_text, raw_digest = record.get("raw_gzstring_data"), record.get("raw_gzstring_sha256")
        if sequence <= last_sequence or received <= last_received or sim < 0 or min(applied_sequence, hrt_us, channel) < 0 or not isinstance(record.get("joint_control_type"), str) or not isinstance(record.get("action"), str) or (not isinstance(raw_text, str) and not (isinstance(raw_digest, str) and len(raw_digest) == 64)):
            raise ContractViolation("Gazebo applied trace record violates its passive contract")
        if previous_source_sim is not None and sim < previous_source_sim:
            out_of_order_source_samples += 1
            max_source_reorder_ns = max(max_source_reorder_ns, previous_source_sim - sim)
        source_times.append(sim)
        previous_source_sim = sim
        last_sequence, last_received = sequence, received
    return {"topic": verified["topic"], "samples": len(applied), "first_gazebo_sim_ns": min(source_times), "last_gazebo_sim_ns": max(source_times), "transport_source_order": "receive_order_with_explicit_source_time_reordering", "out_of_order_source_samples": out_of_order_source_samples, "max_source_reorder_ns": max_source_reorder_ns, "scope_limit": "Gazebo update callback action records; does not prove post-physics contact response or SDF cause"}


_CONTACT_V2_PARSED_LIMIT = (64 * 1024 * 1024, 100_000)
_CONTACT_V2_RAW_LIMIT = (128 * 1024 * 1024, 40_000)
_APPLIED_V2_PARSED_LIMIT = (24 * 1024 * 1024, 40_000)
_APPLIED_V2_RAW_LIMIT = (40 * 1024 * 1024, 40_000)


class PayloadPending(ContractViolation):
    """A complete raw contact callback awaits its canonical parsed records."""


def _read_jsonl(path: Path, *, max_bytes: int, max_records: int, label: str, minimum_records: int = 3) -> list[dict[str, object]]:
    if not path.is_file() or path.stat().st_size > max_bytes:
        raise ContractViolation(f"{label} is absent or exceeds its bounded budget")
    try:
        payload = path.read_bytes()
        if b"\r" in payload or not payload.endswith(b"\n"):
            raise ValueError("JSONL requires complete LF frames")
        lines = payload.split(b"\n")[:-1]
        if any(not line for line in lines):
            raise ValueError("JSONL contains an empty frame")
        records = [json.loads(line.decode("utf-8", errors="strict")) for line in lines]
    except (OSError, UnicodeDecodeError, json.JSONDecodeError, ValueError) as error:
        raise ContractViolation(f"{label} is unreadable") from error
    if len(records) < minimum_records:
        raise ContractViolation(f"{label} has no complete payload yet")
    if len(records) > max_records + 2:
        raise ContractViolation(f"{label} exceeds its bounded record budget")
    if not all(isinstance(record, dict) for record in records):
        raise ContractViolation(f"{label} has invalid bounded JSONL framing")
    return records  # type: ignore[return-value]


@lru_cache(maxsize=2)
def _recorder_module(name: str):
    """Load the recorder's pure parser without invoking its CLI or side effects."""
    path = Path(__file__).resolve().parents[1] / f"native_sdf_recovery_gazebo_{name}.py"
    spec = importlib.util.spec_from_file_location(f"native_sdf_recovery_{name}_parser", path)
    if spec is None or spec.loader is None:
        raise ContractViolation("v2 recorder parser is unavailable for raw replay")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _compact_size(record: dict[str, object]) -> int:
    return len((json.dumps(record, sort_keys=True, separators=(",", ":")) + "\n").encode("utf-8"))


def _v2_header(records: list[dict[str, object]], *, run_id: str, source: str, message_type: str, parser: str, label: str) -> tuple[dict[str, object], list[dict[str, object]]]:
    header, verified, *payload = records
    if header != {"schema_version": 2, "record_type": "header", "source": source, "run_id": run_id,
                  "read_only_contract": "gz_topic_list_info_echo_only", "parser_version": parser,
                  **({"dictionary": header.get("dictionary")} if source == "gazebo_transport_contacts_recorder" else {})}:
        raise ContractViolation(f"{label} v2 header is invalid")
    if (not isinstance(verified, dict) or set(verified) != {"record_type", "run_id", "topic", "message_type", "monotonic_ns"}
            or verified.get("record_type") != "topic_verified" or verified.get("run_id") != run_id
            or verified.get("message_type") != message_type or not isinstance(verified.get("topic"), str) or not verified["topic"]
            or not isinstance(verified.get("monotonic_ns"), int) or int(verified["monotonic_ns"]) < 0
            or any(record.get("record_type") == "capture_failure" for record in payload)):
        raise ContractViolation(f"{label} v2 identity or capture state is invalid")
    return verified, payload


def _finite_text(value: object) -> bool:
    if not isinstance(value, str):
        return False
    try:
        return math.isfinite(float(value))
    except ValueError:
        return False


def _valid_vector(value: object) -> bool:
    return isinstance(value, list) and len(value) == 3 and all(_finite_text(item) for item in value)


def _source_map(records: list[dict[str, object]], *, verified: dict[str, object], run_id: str, record_type: str, message_type: str, parser: str, label: str, max_payload_bytes: int) -> dict[int, dict[str, object]]:
    result: dict[int, dict[str, object]] = {}
    last_sequence = 0
    last_received = -1
    for record in records:
        if record.get("record_type") != record_type or record.get("run_id") != run_id or record.get("topic") != verified["topic"] or record.get("message_type") != message_type or record.get("parser_version") != parser:
            raise ContractViolation(f"{label} raw record identity is invalid")
        try:
            sequence = int(record["capture_sequence"])
            received = int(record["received_monotonic_ns"])
            payload = record["payload_text"]
            size = int(record["payload_bytes"])
            digest = record["payload_sha256"]
        except (KeyError, TypeError, ValueError) as error:
            raise ContractViolation(f"{label} raw record is malformed") from error
        try:
            payload_bytes = payload.encode("utf-8", errors="strict") if isinstance(payload, str) else None
        except UnicodeError as error:
            raise ContractViolation(f"{label} raw payload is not strict UTF-8") from error
        if (set(record) != {"record_type", "run_id", "capture_sequence", "received_monotonic_ns", "topic", "message_type", "parser_version", "payload_bytes", "payload_sha256", "payload_text"}
                or sequence != last_sequence + 1 or received <= last_received or payload_bytes is None or not payload_bytes
                or b"\r" in payload_bytes or b"\n" in payload_bytes or size != len(payload_bytes) or not isinstance(digest, str)
                or hashlib.sha256(payload_bytes).hexdigest() != digest
                or size > max_payload_bytes):
            raise ContractViolation(f"{label} raw record violates its passive contract")
        result[sequence] = record
        last_sequence, last_received = sequence, received
    if not result:
        raise ContractViolation(f"{label} has no raw source messages")
    return result


def _read_contact_trace_v2(path: Path, raw_path: Path | None, *, run_id: str, max_sources: int | None = None) -> dict[str, object]:
    if raw_path is None:
        raise ContractViolation("Gazebo contact v2 evidence requires its raw source artifact")
    parsed = _read_jsonl(path, max_bytes=_CONTACT_V2_PARSED_LIMIT[0], max_records=_CONTACT_V2_PARSED_LIMIT[1], label="Gazebo contact trace", minimum_records=2)
    raw = _read_jsonl(raw_path, max_bytes=_CONTACT_V2_RAW_LIMIT[0], max_records=_CONTACT_V2_RAW_LIMIT[1], label="Gazebo contact raw trace")
    verified, contacts = _v2_header(parsed, run_id=run_id, source="gazebo_transport_contacts_recorder", message_type="gazebo.msgs.Contacts", parser="contacts-lf-v2", label="Gazebo contact trace")
    raw_verified, sources = _v2_header(raw, run_id=run_id, source="gazebo_transport_contacts_recorder", message_type="gazebo.msgs.Contacts", parser="contacts-lf-v2", label="Gazebo contact raw trace")
    if raw_verified["topic"] != verified["topic"]:
        raise ContractViolation("Gazebo contact parsed/raw topic identity differs")
    dictionary = parsed[0].get("dictionary")
    if not isinstance(dictionary, dict) or not isinstance(dictionary.get("collisions"), list) or not dictionary["collisions"] or not all(isinstance(name, str) and name for name in dictionary["collisions"]) or len(set(dictionary["collisions"])) != len(dictionary["collisions"]):
        raise ContractViolation("Gazebo contact collision dictionary is invalid")
    if raw[0].get("dictionary") != dictionary:
        raise ContractViolation("Gazebo contact parsed/raw dictionaries differ")
    source_map = _source_map(sources, verified=raw_verified, run_id=run_id, record_type="gazebo_contact_source_raw", message_type="gazebo.msgs.Contacts", parser="contacts-lf-v2", label="Gazebo contact", max_payload_bytes=3_072)
    by_capture: dict[int, list[dict[str, object]]] = {}
    for record in contacts:
        if not isinstance(record.get("s"), int):
            raise ContractViolation("Gazebo contact parsed record is malformed")
        by_capture.setdefault(record["s"], []).append(record)
    parser = _recorder_module("contacts")
    collision_ids = {name: index for index, name in enumerate(dictionary["collisions"])}
    previous_source_time = None
    source_time_reorders = max_source_reorder_ns = 0
    expected_by_capture: dict[int, list[dict[str, object]]] = {}
    selected_sources = dict(list(source_map.items())[:max_sources]) if max_sources is not None else source_map
    for sequence, source in selected_sources.items():
        try:
            source_time = int(parser._outer_time(source["payload_text"]))
            decoded = parser._parse_contacts(source["payload_text"], source_time)
        except Exception as error:
            raise ContractViolation("Gazebo contact raw replay failed") from error
        if previous_source_time is not None and source_time < previous_source_time:
            source_time_reorders += 1
            max_source_reorder_ns = max(max_source_reorder_ns, previous_source_time - source_time)
        previous_source_time = source_time
        expected: list[dict[str, object]] = []
        for contact in decoded:
            try:
                expected.append({
                    "record_type": "contact", "s": sequence, "o": contact["o"], "m": source["received_monotonic_ns"],
                    "t": source_time, "h": source["payload_sha256"], "b": source["payload_bytes"],
                    "a": collision_ids[contact["c1"]], "z": collision_ids[contact["c2"]], "d": contact["d"],
                    "f": list(contact["f"]), "q": list(contact["q"]),
                })
            except (KeyError, TypeError) as error:
                raise ContractViolation("Gazebo contact raw replay identity is invalid") from error
        expected_by_capture[sequence] = expected
        if not contacts:
            continue
        observed = by_capture.pop(sequence, [])
        if observed != expected or any(_compact_size(record) > 512 for record in observed):
            # The observer may have been shut down between writing the last raw
            # source and flushing its parsed contact records.  An empty or
            # partial observed list on the final capture alone is a shutdown
            # artifact.  Any contacts that WERE written must still match.
            if (max_sources is None and sequence == max(source_map.keys())
                    and len(observed) < len(expected)
                    and observed == expected[:len(observed)]):
                continue
            raise ContractViolation("Gazebo contact parsed/raw canonical replay mismatch")
    if not contacts:
        raise PayloadPending("Gazebo contact payload is pending after raw capture")
    if max_sources is None and by_capture:
        raise ContractViolation("Gazebo contact parsed records reference an absent raw source message")
    return {"schema_version": 2, "topic": verified["topic"], "samples": len(contacts), "raw_source_messages": len(source_map), "source_time_order": "receive_order_with_explicit_source_time_reordering", "out_of_order_source_samples": source_time_reorders, "max_source_reorder_ns": max_source_reorder_ns, "scope_limit": "individual body-1 contact reports; no net-force, joint-state, solver, or SDF-cause claim"}


def _read_applied_trace_v2(path: Path, raw_path: Path | None, *, run_id: str, max_sources: int | None = None, expected_channels: tuple[int, ...] = ()) -> dict[str, object]:
    if raw_path is None:
        raise ContractViolation("Gazebo applied v2 evidence requires its raw source artifact")
    parsed = _read_jsonl(path, max_bytes=_APPLIED_V2_PARSED_LIMIT[0], max_records=_APPLIED_V2_PARSED_LIMIT[1], label="Gazebo applied trace", minimum_records=2)
    raw = _read_jsonl(raw_path, max_bytes=_APPLIED_V2_RAW_LIMIT[0], max_records=_APPLIED_V2_RAW_LIMIT[1], label="Gazebo applied raw trace")
    verified, applied = _v2_header(parsed, run_id=run_id, source="gazebo_transport_applied_recorder", message_type="gazebo.msgs.GzString", parser="applied-lf-v2", label="Gazebo applied trace")
    raw_verified, sources = _v2_header(raw, run_id=run_id, source="gazebo_transport_applied_recorder", message_type="gazebo.msgs.GzString", parser="applied-lf-v2", label="Gazebo applied raw trace")
    if raw_verified["topic"] != verified["topic"]:
        raise ContractViolation("Gazebo applied parsed/raw topic identity differs")
    source_map = _source_map(sources, verified=raw_verified, run_id=run_id, record_type="gazebo_applied_source_raw", message_type="gazebo.msgs.GzString", parser="applied-lf-v2", label="Gazebo applied", max_payload_bytes=1_024)
    parser = _recorder_module("applied")
    reordered, greatest_time = 0, -1
    by_capture: dict[int, list[dict[str, object]]] = {}
    for record in applied:
        if not isinstance(record.get("s"), int):
            raise ContractViolation("Gazebo applied parsed record is malformed")
        by_capture.setdefault(record["s"], []).append(record)
    selected_sources = dict(list(source_map.items())[:max_sources]) if max_sources is not None else source_map
    for sequence, source in selected_sources.items():
        raw_payload = source["payload_text"]
        match = parser._DATA.fullmatch(raw_payload)
        if match is None:
            raise ContractViolation("Gazebo applied raw replay framing is invalid")
        if parser._is_receive_marker(raw_payload):
            # GazeboMavlinkInterface publishes an exact `seq/hrt_us` receipt
            # marker on this topic before per-channel applied traces.  It is
            # source provenance only and must not acquire a compact record.
            if by_capture.pop(sequence, []):
                raise ContractViolation("Gazebo applied parsed record is attached to a receive marker")
            continue
        try:
            decoded = parser._parse_data(match.group(1))
            source_time = int(decoded["sim_time_usec"]) * 1_000
            expected = {
                "record_type": "applied", "s": sequence, "m": source["received_monotonic_ns"], "t": source_time,
                "h": source["payload_sha256"], "b": source["payload_bytes"], "q": decoded["seq"], "u": decoded["hrt_us"],
                "c": decoded["channel"], "y": decoded["type"], "a": decoded["action"], "x": decoded["target"],
                "i": decoded["current"], "e": decoded["error"], "p": decoded["applied"],
                "r": source_time < greatest_time,
            }
        except Exception as error:
            raise ContractViolation("Gazebo applied raw replay failed") from error
        # Non-expected channels (e.g. channel 1) appear in the raw transport
        # stream but are never written to the compact parsed file.  They are
        # valid source traffic and must be skipped during replay.
        if expected_channels and expected["c"] not in expected_channels:
            if by_capture.pop(sequence, []):
                raise ContractViolation("Gazebo applied parsed record is not an expected channel")
            greatest_time = max(greatest_time, source_time)
            continue
        # Expected channels use position_kinematic/position (control surfaces)
        # or velocity (rotor/propeller).  All are valid SDF contract types.
        if expected["y"] not in ("position_kinematic", "position", "velocity") or expected["a"] not in ("SetPosition", "SetForce"):
            raise ContractViolation("Gazebo applied raw replay identity is invalid")
        if not _finite_text(expected["x"]) or not _finite_text(expected["p"]):
            raise ContractViolation("Gazebo applied raw replay identity is invalid")
        observed_records = by_capture.pop(sequence, [])
        if not observed_records:
            if max_sources is None and sequence == max(source_map.keys()):
                continue
            raise PayloadPending("Gazebo applied eligible payload is pending")
        if len(observed_records) != 1:
            raise ContractViolation("Gazebo applied has duplicate parsed records")
        observed = observed_records[0]
        if observed != expected or _compact_size(observed) > 512:
            raise ContractViolation("Gazebo applied parsed/raw canonical replay mismatch")
        reordered += int(expected["r"])
        greatest_time = max(greatest_time, source_time)
    if max_sources is None and by_capture:
        raise ContractViolation("Gazebo applied parsed records reference an absent raw source message")
    if not applied:
        if max_sources is None and source_map:
            # Post-run finalization with valid raw data but zero compact records
            # is a shutdown artifact (observer killed before flushing).
            pass
        else:
            raise PayloadPending("Gazebo applied eligible payload is pending")
    return {"schema_version": 2, "topic": verified["topic"], "samples": len(applied), "raw_source_messages": len(source_map), "transport_source_order": "receive_order_with_explicit_source_time_reordering", "out_of_order_source_samples": reordered, "scope_limit": "all-channel applied actuator API records; no realized joint-state, solver, or SDF-cause claim"}


def _schema_version(path: Path, *, label: str, max_bytes: int) -> int:
    try:
        if not path.is_file() or path.stat().st_size > max_bytes:
            raise ContractViolation(f"{label} is absent or exceeds its bounded budget")
        with path.open("rb") as stream:
            first_line = stream.readline(64 * 1024)
        if not first_line or not first_line.endswith(b"\n") or len(first_line) >= 64 * 1024:
            raise ContractViolation(f"{label} header is not bounded LF JSON")
        first = json.loads(first_line.decode("utf-8"))
    except (OSError, UnicodeDecodeError, json.JSONDecodeError) as error:
        raise ContractViolation(f"{label} is unreadable") from error
    if not isinstance(first, dict) or not isinstance(first.get("schema_version"), int):
        raise ContractViolation(f"{label} header is invalid")
    return int(first["schema_version"])


def _read_contact_trace(path: Path, *, run_id: str, max_bytes: int, max_records: int, raw_path: Path | None = None) -> dict[str, object]:
    return (_read_contact_trace_v2(path, raw_path, run_id=run_id) if _schema_version(path, label="Gazebo contact trace", max_bytes=max(max_bytes, _CONTACT_V2_PARSED_LIMIT[0])) == 2
            else _read_contact_trace_v1(path, run_id=run_id, max_bytes=max_bytes, max_records=max_records))


def _read_applied_trace(path: Path, *, run_id: str, max_bytes: int, max_records: int, raw_path: Path | None = None, expected_channels: tuple[int, ...] = ()) -> dict[str, object]:
    return (_read_applied_trace_v2(path, raw_path, run_id=run_id, expected_channels=expected_channels) if _schema_version(path, label="Gazebo applied trace", max_bytes=max(max_bytes, _APPLIED_V2_PARSED_LIMIT[0])) == 2
            else _read_applied_trace_v1(path, run_id=run_id, max_bytes=max_bytes, max_records=max_records))


def _read_ulog_flight_events(ulog_path: Path) -> tuple[tuple[tuple[int, float, float], ...], tuple[tuple[int, bool], ...]]:
    """Decode only attitude and land-detection facts from one immutable ULog.

    PX4 stores ``vehicle_attitude.q`` in scalar-first ``w,x,y,z`` order;
    Gazebo's model-state quaternion remains ``x,y,z,w``.  Keeping this
    conversion at the source boundary prevents accidental cross-format use.
    """
    try:
        from pyulog import ULog
        datasets = ULog(str(ulog_path)).data_list
    except Exception as error:
        raise ContractViolation("ULog dynamic flight topics cannot be read") from error
    attitudes = [dataset for dataset in datasets if dataset.name == "vehicle_attitude"]
    land_detected = [dataset for dataset in datasets if dataset.name == "vehicle_land_detected"]
    if len(attitudes) != 1 or len(land_detected) != 1:
        raise ContractViolation("ULog requires exactly one attitude and land-detection topic")
    attitude = attitudes[0].data
    land = land_detected[0].data
    attitude_fields = ("timestamp", "q[0]", "q[1]", "q[2]", "q[3]")
    if any(field not in attitude for field in attitude_fields) or "timestamp" not in land or "landed" not in land:
        raise ContractViolation("ULog dynamic flight topics lack required fields")
    try:
        attitude_rows = tuple(
            (int(attitude["timestamp"][index]), *_roll_pitch_px4_wxyz(
                float(attitude["q[0]"][index]), float(attitude["q[1]"][index]),
                float(attitude["q[2]"][index]), float(attitude["q[3]"][index]),
            ))
            for index in range(len(attitude["timestamp"]))
        )
        land_rows = tuple(
            (int(land["timestamp"][index]), bool(land["landed"][index]))
            for index in range(len(land["timestamp"]))
        )
    except (IndexError, TypeError, ValueError) as error:
        raise ContractViolation("ULog dynamic flight topic arrays are invalid") from error
    if not attitude_rows or not land_rows:
        raise ContractViolation("ULog dynamic flight topics are empty")
    return attitude_rows, land_rows


def _roll_pitch_px4_wxyz(w: float, x: float, y: float, z: float) -> tuple[float, float]:
    return _roll_pitch((x, y, z, w))


def _first_attitude_anomaly(
    samples: tuple[tuple[int, float, float], ...], *, limit_rad: float,
) -> tuple[int, float, float] | None:
    return next((sample for sample in samples if abs(sample[1]) > limit_rad or abs(sample[2]) > limit_rad), None)


def _read_wrench_trace(path: Path, raw_path: Path | None, *, run_id: str) -> dict[str, object]:
    """Read the wrench observer's compact output for audit visibility."""
    if raw_path is None or not path.is_file():
        return {"samples": 0, "scope_limit": "wrench not collected"}
    try:
        parsed = _read_jsonl(path, max_bytes=32 * 1024 * 1024, max_records=100_000, label="Gazebo wrench trace", minimum_records=2)
    except ContractViolation:
        return {"samples": 0, "scope_limit": "wrench trace unreadable"}
    _, _, *records = parsed  # header, verified, ...
    wrench_records = [r for r in records if r.get("record_type") == "wrench"]
    topics = sorted(set(r.get("p", "") for r in wrench_records))
    return {
        "schema_version": 2,
        "samples": len(wrench_records),
        "topics": topics,
        "scope_limit": "per-link force/torque (gazebo.msgs.Wrench); no kinematic or SDF-cause claim",
    }


def _audit_dynamic_events(
    *, run_id: str, bridge: GroundtruthClockBridge, gazebo_states: tuple[ModelState, ...],
    ulog_path: Path, policy: LiveEvidencePolicy,
    flight_event_reader: Callable[[Path], tuple[tuple[tuple[int, float, float], ...], tuple[tuple[int, bool], ...]]] | None = None,
    link_state_batches: tuple[LinkStateBatch, ...] = (),
    contact_visibility: dict[str, object] | None = None,
    applied_visibility: dict[str, object] | None = None,
    wrench_visibility: dict[str, object] | None = None,
) -> DynamicAudit:
    attitude_rows, land_rows = (flight_event_reader or _read_ulog_flight_events)(ulog_path)
    gazebo_rows = tuple(
        (state.gazebo_sim_ns, *_roll_pitch(state.orientation_xyzw)) for state in gazebo_states
    )
    ulog_event = _first_attitude_anomaly(attitude_rows, limit_rad=policy.max_abs_roll_pitch_rad)
    gazebo_event = _first_attitude_anomaly(gazebo_rows, limit_rad=policy.max_abs_roll_pitch_rad)
    payload: dict[str, object] = {
        "schema_version": 1,
        "run_id": run_id,
        "clock_mapping_contract": bridge.contract,
        "clock_mapping_max_residual_ns": bridge.calibration.max_residual_ns,
        "attitude_quaternion_conventions": {
            "ulog_vehicle_attitude": "wxyz",
            "gazebo_model_state": "xyzw",
        },
        "ulog_land_detected": {
            "samples": len(land_rows),
            "any_landed_false": any(not landed for _, landed in land_rows),
        },
        "evidence_vs_inference": "events are measured facts; no SDF cause is claimed",
        "link_kinematic_visibility": {
            "record_type": "passive_gazebo_link_states",
            "batches": len(link_state_batches),
            "clock_sample_policy": "latest_clock_at_receive_not_same_physics_tick",
            "scope_limit": "raw kinematics only; cannot prove contact, friction, force, torque, actuator application, or cause",
            "first_gazebo_sim_ns": link_state_batches[0].gazebo_sim_ns if link_state_batches else None,
            "last_gazebo_sim_ns": link_state_batches[-1].gazebo_sim_ns if link_state_batches else None,
            "link_names": list(link_state_batches[0].link_names) if link_state_batches else [],
        },
        "contact_visibility": contact_visibility or {"samples": 0, "scope_limit": "not collected"},
        "applied_actuator_visibility": applied_visibility or {"samples": 0, "scope_limit": "not collected"},
        "wrench_visibility": wrench_visibility or {"samples": 0, "scope_limit": "not collected"},
    }
    if ulog_event is None or gazebo_event is None:
        payload.update({
            "decision": "insufficient_evidence",
            "reason": "attitude anomaly is not present in both calibrated sources",
        })
        return DynamicAudit("insufficient_evidence", False, payload, bridge)
    ulog_ns = round(bridge.calibration.gazebo_ns(ulog_event[0]))
    gazebo_ns = gazebo_event[0]
    delta_ns = abs(ulog_ns - gazebo_ns)
    payload["attitude_anomaly"] = {
        "kind": "attitude_anomaly",
        "ulog_timestamp_us": ulog_event[0],
        "ulog_mapped_gazebo_ns": ulog_ns,
        "ulog_roll_pitch_rad": [ulog_event[1], ulog_event[2]],
        "gazebo_sim_ns": gazebo_ns,
        "gazebo_roll_pitch_rad": [gazebo_event[1], gazebo_event[2]],
        "delta_ns": delta_ns,
        "association_window_ns": bridge.calibration.association_window_ns,
        "label": "evidence",
    }
    if delta_ns > bridge.calibration.association_window_ns:
        payload.update({
            "decision": "insufficient_evidence",
            "reason": "calibrated attitude anomalies do not share one event window",
        })
        return DynamicAudit("insufficient_evidence", False, payload, bridge)
    payload.update({
        "decision": "evidence_backed_anomaly_class",
        "anomaly_class": "dual_source_attitude_anomaly",
        "first_divergent_event": "attitude_anomaly",
        "first_divergent_event_gazebo_ns": min(ulog_ns, gazebo_ns),
        "reason": "calibrated ULog and Gazebo attitude anomalies corroborate within the association window",
        "candidate_root_causes": [],
        "next_hypothesis_decision": "insufficient_evidence_pending_separately_reviewed_visibility",
    })
    return DynamicAudit("evidence_backed_anomaly_class", True, payload, bridge)


def _copy_exclusive(source: Path, destination: Path) -> None:
    if destination.exists():
        raise ContractViolation("ULog evidence destination already exists")
    with source.open("rb") as input_stream, destination.open("xb") as output_stream:
        shutil.copyfileobj(input_stream, output_stream, length=1024 * 1024)
        output_stream.flush()
        os.fsync(output_stream.fileno())
    directory_fd = os.open(destination.parent, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(directory_fd)
    finally:
        os.close(directory_fd)


def _read_groundtruth_samples(ulog_path: Path, *, run_id: str) -> tuple[Px4GroundtruthSample, ...]:
    """Read the one archived PX4 groundtruth topic without changing the ULog."""
    try:
        from pyulog import ULog
        datasets = ULog(str(ulog_path)).data_list
    except Exception as error:
        raise ContractViolation("ULog groundtruth clock source cannot be read") from error
    matches = [dataset for dataset in datasets if dataset.name == "vehicle_local_position_groundtruth"]
    if len(matches) != 1:
        raise ContractViolation("ULog requires exactly one vehicle_local_position_groundtruth topic")
    data = matches[0].data
    required = ("timestamp", "x", "y", "z", "vx", "vy", "vz")
    if any(field not in data for field in required):
        raise ContractViolation("ULog groundtruth topic lacks required NED fields")
    try:
        samples = tuple(
            Px4GroundtruthSample(
                timestamp_us=int(data["timestamp"][index]), north_m=float(data["x"][index]),
                east_m=float(data["y"][index]), down_m=float(data["z"][index]),
                velocity_ned_m_s=(float(data["vx"][index]), float(data["vy"][index]), float(data["vz"][index])),
                sequence=index + 1, run_id=run_id,
            )
            for index in range(len(data["timestamp"]))
        )
    except (IndexError, TypeError, ValueError) as error:
        raise ContractViolation("ULog groundtruth topic has invalid sample arrays") from error
    if not samples:
        raise ContractViolation("ULog groundtruth topic is empty")
    return samples


def _write_groundtruth_clock_inputs(
    path: Path, *, run_id: str, px4_samples: tuple[Px4GroundtruthSample, ...],
    gazebo_samples: tuple[GazeboPositionSample, ...], policy: LiveEvidencePolicy,
    passive_mavlink_samples: tuple[object, ...],
) -> None:
    """Archive raw calibration inputs before the semantic fit may reject them."""
    if path.exists():
        raise ContractViolation("clock bridge input destination already exists")
    payload = {
        "schema_version": 1,
        "anchor_contract": "ulog_groundtruth_gazebo_position_ned_enu_v1",
        "run_id": run_id,
        "policy": {
            "max_residual_ns": policy.max_residual_ns,
            "association_window_ns": policy.association_window_ns,
            "groundtruth_min_speed_m_s": policy.groundtruth_min_speed_m_s,
            "groundtruth_max_position_residual_m": policy.groundtruth_max_position_residual_m,
        },
        "px4_groundtruth_samples": [
            {"timestamp_us": sample.timestamp_us, "north_m": sample.north_m, "east_m": sample.east_m,
             "down_m": sample.down_m, "velocity_ned_m_s": sample.velocity_ned_m_s, "sequence": sample.sequence}
            for sample in px4_samples
        ],
        "gazebo_model_state_samples": [
            {"gazebo_sim_ns": sample.gazebo_sim_ns, "position_xyz": sample.position_xyz, "sequence": sample.sequence}
            for sample in gazebo_samples
        ],
        "passive_mavlink_sample_count": len(passive_mavlink_samples),
    }
    encoded = json.dumps(payload, sort_keys=True, separators=(",", ":"), indent=2).encode("utf-8") + b"\n"
    try:
        with path.open("xb") as stream:
            stream.write(encoded)
            stream.flush()
            os.fsync(stream.fileno())
    except FileExistsError as error:
        raise ContractViolation("clock bridge input destination already exists") from error
    directory_fd = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(directory_fd)
    finally:
        os.close(directory_fd)


def finalize_dual_source_evidence(
    *,
    run_id: str,
    gazebo_trace: Path,
    ulog_root: Path,
    ulog_not_before_wall_ns: int,
    evidence_directory: Path,
    px4_timeline: PassiveIncomingTimeline,
    policy: LiveEvidencePolicy,
    groundtruth_reader: Callable[[Path, str], tuple[Px4GroundtruthSample, ...]] | None = None,
    flight_event_reader: Callable[[Path], tuple[tuple[tuple[int, float, float], ...], tuple[tuple[int, bool], ...]]] | None = None,
    contact_trace: Path | None = None,
    contact_raw_trace: Path | None = None,
    applied_trace: Path | None = None,
    applied_raw_trace: Path | None = None,
    wrench_trace: Path | None = None,
    wrench_raw_trace: Path | None = None,
) -> DynamicAudit:
    """Create the two required post-stop artifacts or fail without sealing."""
    policy.validate()
    discovery = PassiveULogDiscovery(
        ulog_root, not_before_wall_ns=ulog_not_before_wall_ns,
        min_bytes=policy.ulog_min_bytes, max_candidates=policy.ulog_max_candidates,
    )
    first, second = discovery.readiness(), discovery.readiness()
    if not second.ready or second.path is None:
        raise ContractViolation("ULog is not stably ready for post-stop archival")
    _copy_exclusive(second.path, evidence_directory / "ulog.ulg")
    batch = JsonlModelStateObserver(
        gazebo_trace, run_id=run_id, max_read_bytes=policy.max_trace_read_bytes,
        max_records=policy.max_trace_records,
    ).read_new()
    reader = groundtruth_reader or (lambda path, sample_run_id: _read_groundtruth_samples(path, run_id=sample_run_id))
    px4_samples = reader(second.path, run_id)
    gazebo_samples = tuple(
        GazeboPositionSample(state.gazebo_sim_ns, state.position_xyz, state.sequence, run_id)
        for state in batch.model_states
    )
    _write_groundtruth_clock_inputs(
        evidence_directory / "clock_bridge_inputs.json", run_id=run_id,
        px4_samples=px4_samples, gazebo_samples=gazebo_samples, policy=policy,
        passive_mavlink_samples=px4_timeline.samples,
    )
    bridge = calibrate_groundtruth_position_bridge(
        px4_samples, gazebo_samples, max_residual_ns=policy.max_residual_ns,
        association_window_ns=policy.association_window_ns,
        min_speed_m_s=policy.groundtruth_min_speed_m_s,
        max_position_residual_m=policy.groundtruth_max_position_residual_m,
    )
    write_clock_mapping(evidence_directory / "clock_mapping.json", bridge)
    contact_visibility = None
    if contact_trace is not None:
        contact_visibility = _read_contact_trace(contact_trace, run_id=run_id, max_bytes=policy.max_transport_trace_read_bytes, max_records=policy.max_transport_trace_records, raw_path=contact_raw_trace)
    applied_visibility = None
    if applied_trace is not None:
        applied_visibility = _read_applied_trace(applied_trace, run_id=run_id, max_bytes=policy.max_transport_trace_read_bytes, max_records=policy.max_transport_trace_records, raw_path=applied_raw_trace)
    wrench_visibility = None
    if wrench_trace is not None:
        wrench_visibility = _read_wrench_trace(wrench_trace, wrench_raw_trace, run_id=run_id)
    audit = _audit_dynamic_events(
        run_id=run_id, bridge=bridge, gazebo_states=batch.model_states,
        ulog_path=evidence_directory / "ulog.ulg", policy=policy,
        flight_event_reader=flight_event_reader, link_state_batches=batch.link_state_batches, contact_visibility=contact_visibility, applied_visibility=applied_visibility, wrench_visibility=wrench_visibility,
    )
    _write_json_exclusive(evidence_directory / "dynamic_audit.json", audit.artifact, label="dynamic audit")
    return audit

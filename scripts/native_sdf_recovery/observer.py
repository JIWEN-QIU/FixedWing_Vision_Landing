"""Pure readers for artifacts written by an externally supervised observer.

This module intentionally cannot subscribe to ROS, talk to Gazebo or MAVLink,
start processes, or make control decisions.  It validates bounded, append-only
files created by the separately authorized recorder before their contents can
be handed to the run monitor or reducer.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path

from .contracts import ContractViolation
from .reducer import ClockAnchor


@dataclass(frozen=True)
class ModelState:
    sequence: int
    gazebo_sim_ns: int
    monotonic_ns: int
    position_xyz: tuple[float, float, float]
    orientation_xyzw: tuple[float, float, float, float]


@dataclass(frozen=True)
class LinkStateBatch:
    sequence: int
    gazebo_sim_ns: int
    monotonic_ns: int
    link_names: tuple[str, ...]


@dataclass(frozen=True)
class ObserverBatch:
    ready: bool
    model_states: tuple[ModelState, ...]
    clock_anchors: tuple[ClockAnchor, ...]
    link_state_batches: tuple[LinkStateBatch, ...] = ()


class JsonlModelStateObserver:
    """Read a bounded append-only recorder file without accepting rotation.

    A partial last line is deliberately retained for the next call.  All
    accepted entries bind one run ID and strictly increasing sequence/time.
    """

    def __init__(self, path: Path, *, run_id: str, max_read_bytes: int, max_records: int) -> None:
        if not run_id or max_read_bytes <= 0 or max_records <= 0:
            raise ValueError("run_id and bounded read limits are required")
        self._path, self._run_id = path, run_id
        self._max_read_bytes, self._max_records = max_read_bytes, max_records
        self._offset = 0
        self._last_sequence = 0
        self._last_monotonic_ns = -1
        self._last_anchor_receive = 0
        self._header_seen = False

    def read_new(self) -> ObserverBatch:
        if not self._path.exists():
            return ObserverBatch(False, (), ())
        size = self._path.stat().st_size
        if size < self._offset:
            raise ContractViolation("observer trace was truncated or rotated")
        unread = size - self._offset
        if unread > self._max_read_bytes:
            raise ContractViolation("observer trace exceeds bounded read window")
        if unread == 0:
            return ObserverBatch(self._header_seen, (), ())
        with self._path.open("rb") as stream:
            stream.seek(self._offset)
            raw = stream.read(unread)
        completed, remainder = self._completed_lines(raw)
        self._offset += len(raw) - len(remainder)
        states: list[ModelState] = []
        anchors: list[ClockAnchor] = []
        links: list[LinkStateBatch] = []
        for line in completed:
            if len(states) + len(anchors) + len(links) >= self._max_records:
                raise ContractViolation("observer trace exceeds bounded record window")
            record = self._record(line)
            record_type = record.get("record_type")
            if record_type == "header":
                self._header(record)
            elif record_type == "model_state":
                states.append(self._model_state(record))
            elif record_type == "clock_anchor":
                anchors.append(self._anchor(record))
            elif record_type == "link_state_batch":
                links.append(self._link_state_batch(record))
            else:
                raise ContractViolation("observer trace has an unrecognized record type")
        return ObserverBatch(self._header_seen and bool(states or anchors), tuple(states), tuple(anchors), tuple(links))

    @staticmethod
    def _completed_lines(raw: bytes) -> tuple[tuple[bytes, ...], bytes]:
        if not raw.endswith(b"\n"):
            head, separator, tail = raw.rpartition(b"\n")
            if not separator:
                return (), raw
            return tuple(head.splitlines()), tail
        return tuple(raw.splitlines()), b""

    @staticmethod
    def _record(line: bytes) -> dict[str, object]:
        try:
            record = json.loads(line.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError) as error:
            raise ContractViolation("observer trace contains invalid JSONL") from error
        if not isinstance(record, dict):
            raise ContractViolation("observer trace records must be objects")
        return record

    def _identity(self, record: dict[str, object]) -> None:
        if record.get("run_id") != self._run_id:
            raise ContractViolation("observer trace run_id does not match the active run")

    def _header(self, record: dict[str, object]) -> None:
        self._identity(record)
        if self._header_seen or record.get("schema_version") != 1 or record.get("source") not in {"ros_model_states_recorder", "ros_gazebo_state_recorder"}:
            raise ContractViolation("observer trace header is invalid or duplicated")
        self._header_seen = True

    def _sequence(self, record: dict[str, object]) -> tuple[int, int]:
        self._identity(record)
        if not self._header_seen:
            raise ContractViolation("observer trace has records before its header")
        try:
            sequence, monotonic_ns = int(record["sequence"]), int(record["monotonic_ns"])
        except (KeyError, TypeError, ValueError) as error:
            raise ContractViolation("observer trace record has invalid sequence metadata") from error
        if sequence <= self._last_sequence or monotonic_ns <= self._last_monotonic_ns:
            raise ContractViolation("observer trace sequence or monotonic metadata is not increasing")
        self._last_sequence, self._last_monotonic_ns = sequence, monotonic_ns
        return sequence, monotonic_ns

    def _model_state(self, record: dict[str, object]) -> ModelState:
        sequence, monotonic_ns = self._sequence(record)
        try:
            position = tuple(float(value) for value in record["position_xyz"])
            orientation = tuple(float(value) for value in record["orientation_xyzw"])
            gazebo_sim_ns = int(record["gazebo_sim_ns"])
        except (KeyError, TypeError, ValueError) as error:
            raise ContractViolation("observer model-state record is invalid") from error
        if len(position) != 3 or len(orientation) != 4 or gazebo_sim_ns < 0:
            raise ContractViolation("observer model-state geometry is invalid")
        if not all(math.isfinite(value) for value in (*position, *orientation)):
            raise ContractViolation("observer model-state geometry is non-finite")
        return ModelState(sequence, gazebo_sim_ns, monotonic_ns, position, orientation)

    def _link_state_batch(self, record: dict[str, object]) -> LinkStateBatch:
        sequence, monotonic_ns = self._sequence(record)
        try:
            gazebo_sim_ns = int(record["gazebo_sim_ns"])
            links = record["links"]
        except (KeyError, TypeError, ValueError) as error:
            raise ContractViolation("observer link-state batch is invalid") from error
        if record.get("clock_sample_policy") != "latest_clock_at_receive_not_same_physics_tick" or gazebo_sim_ns < 0 or not isinstance(links, list) or len(links) != 5:
            raise ContractViolation("observer link-state batch lacks its bounded passive contract")
        names: list[str] = []
        for link in links:
            if not isinstance(link, dict) or not isinstance(link.get("link_name"), str):
                raise ContractViolation("observer link-state entry is invalid")
            try:
                values = tuple(float(value) for field in ("position_xyz", "orientation_xyzw", "linear_velocity_xyz", "angular_velocity_xyz") for value in link[field])
            except (KeyError, TypeError, ValueError) as error:
                raise ContractViolation("observer link-state geometry is invalid") from error
            if len(values) != 13 or not all(math.isfinite(value) for value in values):
                raise ContractViolation("observer link-state geometry is invalid")
            names.append(link["link_name"])
        if len(set(names)) != 5:
            raise ContractViolation("observer link-state names are not unique")
        return LinkStateBatch(sequence, gazebo_sim_ns, monotonic_ns, tuple(names))

    def _anchor(self, record: dict[str, object]) -> ClockAnchor:
        self._identity(record)
        if not self._header_seen:
            raise ContractViolation("observer trace has records before its header")
        if record.get("anchor_contract") != "px4_hrt_gazebo_same_message_v1" or not record.get("message_id"):
            raise ContractViolation("clock anchor lacks the required same-message contract")
        try:
            receive_sequence = int(record["receive_sequence"])
            monotonic_ns = int(record["monotonic_ns"])
            if receive_sequence <= self._last_anchor_receive or monotonic_ns < 0:
                raise ValueError("non-increasing anchor metadata")
            self._last_anchor_receive = receive_sequence
            return ClockAnchor(int(record["px4_hrt_us"]), int(record["gazebo_sim_ns"]), receive_sequence, self._run_id)
        except (KeyError, TypeError, ValueError) as error:
            raise ContractViolation("clock anchor is invalid") from error


@dataclass(frozen=True)
class ULogReadiness:
    ready: bool
    path: Path | None = None


class PassiveULogDiscovery:
    """Bounded, stable discovery of precisely one ULog under one run root."""

    def __init__(self, root: Path, *, not_before_wall_ns: int, min_bytes: int, max_candidates: int) -> None:
        if min_bytes <= 0 or max_candidates <= 0:
            raise ValueError("ULog bounds must be positive")
        self._root, self._not_before, self._min_bytes, self._max_candidates = root, not_before_wall_ns, min_bytes, max_candidates
        self._last: tuple[Path, int] | None = None

    def readiness(self) -> ULogReadiness:
        if not self._root.is_dir():
            return ULogReadiness(False)
        candidates = tuple(path for path in self._root.rglob("*.ulg") if path.is_file() and path.stat().st_mtime_ns >= self._not_before)
        if len(candidates) > self._max_candidates:
            raise ContractViolation("ULog discovery exceeds bounded candidate window")
        if not candidates:
            return ULogReadiness(False)
        if len(candidates) != 1:
            raise ContractViolation("ULog discovery requires exactly one current ULog")
        path = candidates[0]
        size = path.stat().st_size
        if size < self._min_bytes:
            return ULogReadiness(False, path)
        current = (path, size)
        if self._last != current:
            self._last = current
            return ULogReadiness(False, path)
        return ULogReadiness(True, path)

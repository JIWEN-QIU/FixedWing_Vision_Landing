"""Append-only, hash-addressed local evidence writer."""

from __future__ import annotations

import hashlib
import json
import os
import time
from pathlib import Path
from typing import Any

from .contracts import ContractViolation, EvidenceCompleteness


def _hash(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


_REQUIRED_MANIFEST_FIELDS = frozenset({"schema_version", "run_id", "terminal_verdict", "mission_identity", "artifacts", "sealed_at"})
_TERMINAL_VERDICTS = frozenset({"pass", "mission_identity_mismatch", "mission_geometry_invalid", "foreign_gcs_detected", "insufficient_evidence", "failed"})


def _fsync_directory(path: Path) -> None:
    fd = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def _validate_manifest(manifest: dict[str, Any]) -> None:
    missing = _REQUIRED_MANIFEST_FIELDS - manifest.keys()
    if missing:
        raise ContractViolation(f"evidence manifest missing required fields: {', '.join(sorted(missing))}")
    identity = manifest["mission_identity"]
    if manifest["schema_version"] != 1 or not isinstance(manifest["run_id"], str) or not manifest["run_id"]:
        raise ContractViolation("evidence manifest has invalid required identity fields")
    if manifest["terminal_verdict"] not in _TERMINAL_VERDICTS:
        raise ContractViolation("evidence manifest has invalid terminal verdict")
    if not isinstance(identity, dict) or {"source_sha256", "expanded_commands", "upload_wire_sha256", "readback_sha256"} - identity.keys():
        raise ContractViolation("evidence manifest has incomplete mission identity")
    if identity["expanded_commands"] != [22, 16, 189, 31, 21]:
        raise ContractViolation("evidence manifest has invalid mission identity")
    if not isinstance(manifest["artifacts"], dict) or not manifest["artifacts"] or not isinstance(manifest["sealed_at"], str) or not manifest["sealed_at"]:
        raise ContractViolation("evidence manifest has invalid required artifact fields")


class EvidenceBundle:
    def __init__(self, directory: Path) -> None:
        self.directory = directory
        self.timeline = directory / "timeline.jsonl"
        self.manifest = directory / "manifest.json"
        self.seal = directory / "SEALED"

    def create(self) -> None:
        self.directory.mkdir(mode=0o700, parents=True, exist_ok=False)

    def append(self, event: dict[str, Any]) -> None:
        if self.seal.exists():
            raise ContractViolation("sealed evidence cannot be modified")
        record = {"monotonic_ns": time.monotonic_ns(), "wall_time": time.time(), **event}
        with self.timeline.open("a", encoding="utf-8") as stream:
            stream.write(json.dumps(record, sort_keys=True, separators=(",", ":")) + "\n")
            stream.flush()
            os.fsync(stream.fileno())

    def write_json_exclusive(self, name: str, value: dict[str, Any]) -> Path:
        """Persist a small immutable pre-launch identity artifact."""
        destination = self.directory / name
        if destination.parent != self.directory or not name.endswith(".json"):
            raise ContractViolation("evidence identity artifact name is invalid")
        encoded = json.dumps(value, sort_keys=True, separators=(",", ":"), indent=2).encode("utf-8") + b"\n"
        with destination.open("xb") as stream:
            stream.write(encoded)
            stream.flush()
            os.fsync(stream.fileno())
        _fsync_directory(self.directory)
        return destination

    def copy_file_exclusive(self, source: Path, name: str) -> Path:
        destination = self.directory / name
        if destination.parent != self.directory or destination.exists():
            raise ContractViolation("evidence source archive destination is invalid")
        with source.open("rb") as input_stream, destination.open("xb") as output_stream:
            while True:
                block = input_stream.read(1024 * 1024)
                if not block:
                    break
                output_stream.write(block)
            output_stream.flush()
            os.fsync(output_stream.fileno())
        _fsync_directory(self.directory)
        return destination

    def completeness(self, required: tuple[str, ...]) -> EvidenceCompleteness:
        return EvidenceCompleteness.COMPLETE if all((self.directory / name).is_file() for name in required) else EvidenceCompleteness.INCOMPLETE

    def require_dual_source(self, *, ulog: str = "ulog.ulg", gazebo_trace: str = "gazebo_trace.jsonl", clock_mapping: str = "clock_mapping.json", additional: tuple[str, ...] = ()) -> None:
        missing = [name for name in (ulog, gazebo_trace, clock_mapping, *additional) if not (self.directory / name).is_file()]
        if missing:
            raise ContractViolation("dual-source evidence is incomplete: " + ", ".join(missing))

    def seal_bundle(self, manifest: dict[str, Any], required: tuple[str, ...]) -> str:
        if self.seal.exists() or self.manifest.exists():
            raise ContractViolation("evidence bundle is already sealed")
        _validate_manifest(manifest)
        status = self.completeness(required)
        artifact_sha256 = {
            path.name: _hash(path)
            for path in sorted(self.directory.iterdir())
            if path.is_file() and path.name not in {self.manifest.name, self.seal.name}
        }
        payload = {
            **manifest,
            "completeness": status.value,
            "timeline_sha256": _hash(self.timeline) if self.timeline.exists() else None,
            "artifact_sha256": artifact_sha256,
        }
        encoded = json.dumps(payload, sort_keys=True, separators=(",", ":"), indent=2).encode("utf-8") + b"\n"
        with self.manifest.open("xb") as stream:
            stream.write(encoded)
            stream.flush()
            os.fsync(stream.fileno())
        digest = _hash(self.manifest)
        with self.seal.open("x", encoding="ascii") as stream:
            stream.write(digest + "\n")
            stream.flush()
            os.fsync(stream.fileno())
        _fsync_directory(self.directory)
        return digest


class StockEntitlement:
    """Crash-consistent, one-time stock pre-Arm marker.  It never sends MAVLink."""

    def __init__(self, shared_index: Path, run_marker: Path) -> None:
        self.shared_index = shared_index
        self.run_marker = run_marker

    @staticmethod
    def default_shared_index(repository_id: str, mission_hash: str) -> Path:
        state_home = Path(os.environ.get("XDG_STATE_HOME", Path.home() / ".local" / "state"))
        safe_repository = hashlib.sha256(repository_id.encode("utf-8")).hexdigest()
        return state_home / "fixedwing-native-sdf-recovery" / "stock-entitlements" / f"{safe_repository}-{mission_hash}.json"

    def is_consumed(self) -> bool:
        return self.shared_index.exists() or self.run_marker.exists()

    def consume(self, record: dict[str, Any]) -> str:
        required = {"run_id", "source_sha256", "expanded_sha256", "upload_wire_sha256", "triad_sha256", "wall_time", "monotonic_ns", "endpoint", "state"}
        if required - record.keys() or record.get("state") != "ARM_REQUESTED":
            raise ContractViolation("stock entitlement record is incomplete")
        if self.is_consumed():
            raise ContractViolation("stock entitlement was already consumed")
        encoded = json.dumps(record, sort_keys=True, separators=(",", ":")).encode("utf-8") + b"\n"
        digest = hashlib.sha256(encoded).hexdigest()
        for path in (self.shared_index, self.run_marker):
            path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
            try:
                with path.open("xb") as stream:
                    stream.write(encoded)
                    stream.flush()
                    os.fsync(stream.fileno())
            except FileExistsError as error:
                raise ContractViolation("stock entitlement was already consumed") from error
            _fsync_directory(path.parent)
            if _hash(path) != digest:
                raise ContractViolation("stock entitlement read-back hash mismatch")
        return digest

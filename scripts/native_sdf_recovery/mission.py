"""Immutable mission identities and exact, side-effect-free validation."""

from __future__ import annotations

import hashlib
import json
import math
import struct
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Iterable

from .contracts import ContractViolation

REQUIRED_COMMANDS = (22, 16, 189, 31, 21)


@dataclass(frozen=True)
class MissionItem:
    mission_type: int
    seq: int
    frame: int
    command: int
    current: int
    autocontinue: int
    param1_bits: int
    param2_bits: int
    param3_bits: int
    param4_bits: int
    x: int
    y: int
    z_bits: int

    @classmethod
    def from_mapping(cls, value: dict[str, Any]) -> "MissionItem":
        fields = tuple(cls.__dataclass_fields__)
        try:
            return cls(**{field: int(value[field]) for field in fields})
        except (KeyError, TypeError, ValueError) as error:
            raise ContractViolation("mission item is not a complete integer tuple") from error

    def canonical_tuple(self) -> tuple[int, ...]:
        return tuple(getattr(self, field) for field in self.__dataclass_fields__)


def sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def validate_source_fixture(path: Path, expected_sha256: str) -> str:
    data = path.read_bytes()
    actual = sha256_bytes(data)
    if actual != expected_sha256:
        raise ContractViolation(f"source fixture hash mismatch: expected {expected_sha256}, got {actual}")
    return actual


def canonicalize_items(items: Iterable[MissionItem]) -> bytes:
    tuples = [item.canonical_tuple() for item in items]
    return json.dumps(tuples, separators=(",", ":"), ensure_ascii=True).encode("ascii")


def canonical_hash(items: Iterable[MissionItem]) -> str:
    return sha256_bytes(canonicalize_items(items))


def validate_expanded_items(items: Iterable[MissionItem]) -> tuple[MissionItem, ...]:
    frozen = tuple(items)
    if tuple(item.command for item in frozen) != REQUIRED_COMMANDS:
        raise ContractViolation("expanded fixture must contain exactly TAKEOFF, WAYPOINT, DO_LAND_START, LOITER_TO_ALT, LAND")
    if tuple(item.seq for item in frozen) != tuple(range(len(REQUIRED_COMMANDS))):
        raise ContractViolation("expanded fixture sequence must be contiguous and immutable")
    return frozen


def read_items_json(path: Path) -> tuple[MissionItem, ...]:
    try:
        raw = json.loads(path.read_text(encoding="utf-8"))
        values = raw["items"] if isinstance(raw, dict) else raw
    except (OSError, json.JSONDecodeError, TypeError) as error:
        raise ContractViolation("cannot parse offline mission fixture") from error
    return validate_expanded_items(MissionItem.from_mapping(value) for value in values)


def load_fixture(fixture_path: Path | str) -> dict[str, Any]:
    """Load the reviewed expansion only; it does not read or derive live state."""
    try:
        value = json.loads(Path(fixture_path).read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as error:
        raise ContractViolation("fixture_invalid") from error
    if not isinstance(value, dict) or not isinstance(value.get("items"), list):
        raise ContractViolation("fixture_invalid")
    return value


def load_manifest(manifest_path: Path | str) -> dict[str, Any]:
    try:
        value = json.loads(Path(manifest_path).read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as error:
        raise ContractViolation("fixture_invalid") from error
    required = ("source_sha256", "expanded_commands", "upload_tuples", "expected_readback_tuples", "geometry")
    if not isinstance(value, dict) or any(field not in value for field in required):
        raise ContractViolation("fixture_invalid")
    return value


def verify_source_identity(plan_path: Path | str, manifest: dict[str, Any]) -> str:
    expected = manifest.get("source_sha256")
    if not isinstance(expected, str):
        raise ContractViolation("fixture_invalid")
    try:
        return validate_source_fixture(Path(plan_path), expected)
    except ContractViolation as error:
        raise ContractViolation("mission_identity_mismatch") from error


def _fixture_commands(fixture: dict[str, Any]) -> tuple[int, ...]:
    try:
        return tuple(int(item["command"]) for item in fixture["items"])
    except (KeyError, TypeError, ValueError) as error:
        raise ContractViolation("fixture_invalid") from error


def expand_qgc_plan(plan: object, fixture: dict[str, Any]) -> list[dict[str, Any]]:
    """Validate the offline reviewed expansion; never ask PX4/QGC to expand it."""
    del plan  # The immutable source identity is checked separately and byte-for-byte.
    if _fixture_commands(fixture) != REQUIRED_COMMANDS:
        raise ContractViolation("mission_identity_mismatch")
    items = fixture.get("items")
    if not isinstance(items, list) or [item.get("seq") for item in items] != list(range(5)):
        raise ContractViolation("mission_identity_mismatch")
    return [dict(item) for item in items]


def _int_value(value: Any) -> int:
    if isinstance(value, str):
        return int(value, 16) if all(char in "0123456789abcdefABCDEF" for char in value) else int(value)
    return int(value)


def _tuple_values(item: Any) -> tuple[int, ...]:
    names = ("mission_type", "seq", "frame", "command", "current", "autocontinue", "param1_bits", "param2_bits", "param3_bits", "param4_bits", "x", "y", "z_bits")
    if isinstance(item, MissionItem):
        return item.canonical_tuple()
    if isinstance(item, dict):
        try:
            return tuple(_int_value(item[name]) for name in names)
        except (KeyError, TypeError, ValueError) as error:
            raise ContractViolation("mission_identity_mismatch") from error
    if isinstance(item, (tuple, list)) and len(item) == len(names):
        try:
            return tuple(_int_value(value) for value in item)
        except (TypeError, ValueError) as error:
            raise ContractViolation("mission_identity_mismatch") from error
    raise ContractViolation("mission_identity_mismatch")


def _canonical_mission_bytes(tuples: Iterable[Any], manifest: dict[str, Any]) -> bytes:
    """Network-order, bit-exact MISSION_ITEM_INT serialization from frozen tuples."""
    serialization = manifest.get("serialization", {})
    if serialization.get("byte_order") != "big" or serialization.get("tuple_format") != "BHBHBBIIIIiiI":
        raise ContractViolation("fixture_invalid")
    try:
        return b"".join(struct.pack("!BHBHBBIIIIiiI", *_tuple_values(item)) for item in tuples)
    except struct.error as error:
        raise ContractViolation("mission_identity_mismatch") from error


def canonicalize_mission_items(tuples: Iterable[Any], manifest: dict[str, Any]) -> str:
    """Return the reviewed wire identity, never a lossy float comparison."""
    return sha256_bytes(_canonical_mission_bytes(tuples, manifest))


def verify_readback(readback_tuples: Iterable[Any], manifest: dict[str, Any]) -> str:
    expected = _canonical_mission_bytes(manifest["expected_readback_tuples"], manifest)
    observed = _canonical_mission_bytes(readback_tuples, manifest)
    if observed != expected:
        raise ContractViolation("mission_identity_mismatch")
    digest = sha256_bytes(observed)
    if digest != manifest.get("expected_readback_sha256"):
        raise ContractViolation("mission_identity_mismatch")
    return digest


def _distance_m(a: tuple[int, int], b: tuple[int, int]) -> float:
    latitude_a, longitude_a = (value / 1e7 for value in a)
    latitude_b, longitude_b = (value / 1e7 for value in b)
    radius = 6_371_000.0
    d_lat = math.radians(latitude_b - latitude_a)
    d_lon = math.radians(longitude_b - longitude_a)
    h = math.sin(d_lat / 2) ** 2 + math.cos(math.radians(latitude_a)) * math.cos(math.radians(latitude_b)) * math.sin(d_lon / 2) ** 2
    return 2 * radius * math.asin(math.sqrt(h))


def validate_geometry(items: Iterable[MissionItem], launch_xy: tuple[int, int], minimum_m: float = 1.0) -> None:
    frozen = validate_expanded_items(items)
    takeoff, waypoint = frozen[0], frozen[1]
    for label, candidate in (("launch", launch_xy), ("first_waypoint", (waypoint.x, waypoint.y))):
        if _distance_m((takeoff.x, takeoff.y), candidate) < minimum_m:
            raise ContractViolation(f"mission geometry invalid: TAKEOFF is too close to {label}")
    if _distance_m(launch_xy, (waypoint.x, waypoint.y)) < minimum_m:
        raise ContractViolation("mission geometry invalid: WAYPOINT is too close to launch")


def validate_mission_geometry(fixture: dict[str, Any], manifest: dict[str, Any]) -> bool:
    """Enforce the pre-Arm immutable coordinate separation gate."""
    try:
        geometry = manifest["geometry"]
        launch = geometry["launch"]
        minimum = float(geometry["minimum_horizontal_separation_m"])
        launch_xy = (round(float(launch["latitude_deg"]) * 1e7), round(float(launch["longitude_deg"]) * 1e7))
        coordinates = [
            (round(float(item["latitude_deg"]) * 1e7), round(float(item["longitude_deg"]) * 1e7))
            for item in fixture["items"]
        ]
        takeoff, waypoint = coordinates[0], coordinates[1]
    except (KeyError, IndexError, TypeError, ValueError) as error:
        raise ContractViolation("mission_geometry_invalid") from error
    if _distance_m(takeoff, launch_xy) < minimum or _distance_m(takeoff, waypoint) < minimum or _distance_m(launch_xy, waypoint) < minimum:
        raise ContractViolation("mission_geometry_invalid")
    return True

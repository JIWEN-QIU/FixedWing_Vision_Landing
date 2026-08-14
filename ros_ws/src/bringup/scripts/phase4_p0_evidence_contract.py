#!/usr/bin/env python3
"""Read-only P4-0 fixture and evidence-manifest contract.

This module deliberately contains no ROS, MAVLink, Gazebo control, service, or
parameter API.  P4-0B supplies the diagnostic producers; P4-0C may use this
contract to reject an incomplete capture before attempting a classification.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
from typing import Any, Mapping


SCHEMA_VERSION = 1
REQUIRED_SAMPLE_HZ = 50
MAX_SAMPLE_GAP_MS = 40
MIN_CALIBRATION_ANCHORS = 3

FIXTURE_LAUNCH = {
    "launch": "bringup/phase3_ground_alignment_sitl.launch",
    "gui": True,
    "calibrated_yaw_sign": -1,
    "spawn_x": 0.0,
    "spawn_y": 1.0,
    "spawn_z": 0.2,
    "spawn_yaw_rad": 0.35,
}

FROZEN_BOUNCE_SIGNATURE = {
    "coordinate_frame": "gazebo_world_x",
    "observation_window_s": 5.0,
    "min_forward_displacement_m": 0.5,
    "material_altitude_increase_m": 0.15,
}

REQUIRED_MANIFEST_FIELDS = frozenset({
    "run_id", "px4_sha", "ros_sha", "airframe", "model", "sdf_digest",
    "parameter_dump", "mission_digest", "phase3_oracle_digest",
    "bridge_status_trace", "ulog", "gazebo_trace", "time_calibration",
    "classification_version", "fixture", "bounce_signature",
})


@dataclass(frozen=True)
class BounceSignature:
    """Pre-run, coordinate-versioned criteria for the anomalous bounce."""

    coordinate_frame: str
    observation_window_s: float
    min_forward_displacement_m: float
    material_altitude_increase_m: float

    def validate(self) -> None:
        if self.coordinate_frame != "gazebo_world_x":
            raise ValueError("bounce signature must declare gazebo_world_x forward axis")
        for name, value in asdict(self).items():
            if name != "coordinate_frame" and (not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0):
                raise ValueError(f"{name} must be a finite positive number")


def evidence_contract() -> dict[str, Any]:
    """Return the immutable P4-0A capture requirements for manifest creation."""
    return {
        "schema_version": SCHEMA_VERSION,
        "fixture": dict(FIXTURE_LAUNCH),
        "bounce_signature": dict(FROZEN_BOUNCE_SIGNATURE),
        "sampling": {
            "required_hz": REQUIRED_SAMPLE_HZ,
            "max_gap_ms": MAX_SAMPLE_GAP_MS,
            "min_same_message_calibration_anchors": MIN_CALIBRATION_ANCHORS,
        },
        "required_manifest_fields": sorted(REQUIRED_MANIFEST_FIELDS),
        "read_only": True,
        "classification_stop_value": "insufficient_evidence",
    }


def validate_manifest(manifest: Mapping[str, Any]) -> None:
    """Fail closed when a P4-0 run lacks immutable fixture or evidence identity."""
    missing = REQUIRED_MANIFEST_FIELDS - set(manifest)
    if missing:
        raise ValueError("missing manifest fields: " + ", ".join(sorted(missing)))
    if manifest["fixture"] != FIXTURE_LAUNCH:
        raise ValueError("P4-0 requires the exact non-zero-yaw SIMULATION_RUNBOOK fixture")
    signature = manifest["bounce_signature"]
    if not isinstance(signature, Mapping):
        raise ValueError("bounce_signature must be an object")
    BounceSignature(**signature).validate()
    if dict(signature) != FROZEN_BOUNCE_SIGNATURE:
        raise ValueError("P4-0 manifest must use the frozen bounce signature")
    calibration = manifest["time_calibration"]
    if not isinstance(calibration, Mapping) or calibration.get("anchor_count", 0) < MIN_CALIBRATION_ANCHORS:
        raise ValueError("P4-0 requires at least three same-message calibration anchors")


def write_contract(path: Path) -> None:
    """Write the deterministic contract; this does not start or observe SITL."""
    path.write_text(json.dumps(evidence_contract(), indent=2, sort_keys=True) + "\n")

"""Fail-closed calibration through two passive host-receive timelines.

Gazebo Classic's ROS model-state message and PX4's incoming MAVLink telemetry
are not the same message.  This module therefore never represents their
association as a ``same-message`` anchor.  It fits a mapping only when both
independently recorded receive timelines are monotonic, belong to one run, and
can be paired inside an explicit host-receive skew budget.

The resulting :class:`ClockCalibration` remains usable by the pure reducer,
while the caller must archive this module's ``two_stage_host_receive_bridge_v1``
provenance beside the mapping.  Missing or weak pairing is a hard failure, not
an invitation to interpolate an unrecorded clock relationship.
"""

from __future__ import annotations

import json
import math
import os
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable

from .contracts import ContractViolation
from .reducer import ClockAnchor, ClockCalibration, calibrate_clocks


HOST_RECEIVE_BRIDGE_CONTRACT = "two_stage_host_receive_bridge_v1"
GROUNDTRUTH_POSITION_BRIDGE_CONTRACT = "ulog_groundtruth_gazebo_position_ned_enu_v1"


@dataclass(frozen=True)
class Px4GroundtruthSample:
    """A PX4 ULog ``vehicle_local_position_groundtruth`` sample in NED."""

    timestamp_us: int
    north_m: float
    east_m: float
    down_m: float
    velocity_ned_m_s: tuple[float, float, float]
    sequence: int
    run_id: str

    @property
    def speed_m_s(self) -> float:
        return math.sqrt(sum(component * component for component in self.velocity_ned_m_s))


@dataclass(frozen=True)
class GazeboPositionSample:
    """One read-only Gazebo model state in the Gazebo world frame."""

    gazebo_sim_ns: int
    position_xyz: tuple[float, float, float]
    sequence: int
    run_id: str


@dataclass(frozen=True)
class GroundtruthClockBridge:
    """Direct ULog-groundtruth to Gazebo trajectory calibration provenance."""

    calibration: ClockCalibration
    paired_samples: int
    max_position_residual_m: float
    min_speed_m_s: float
    max_position_residual_allowed_m: float

    @property
    def contract(self) -> str:
        return GROUNDTRUTH_POSITION_BRIDGE_CONTRACT

    def artifact(self) -> dict[str, object]:
        return {
            "schema_version": 1,
            "anchor_contract": self.contract,
            "run_id": self.calibration.run_id,
            "paired_samples": self.paired_samples,
            "mapping_kind": "affine",
            "slope_ns_per_us": self.calibration.slope_ns_per_us,
            "intercept_ns": self.calibration.intercept_ns,
            "fit_max_residual_ns": self.calibration.max_residual_ns,
            "association_window_ns": self.calibration.association_window_ns,
            "px4_timestamp_source": "ULog.vehicle_local_position_groundtruth.timestamp",
            "coordinate_transform": "gazebo_enu_relative_to_first_state_to_px4_ned",
            "gazebo_time_association": "interior_trajectory_segment_projection",
            "min_speed_m_s": self.min_speed_m_s,
            "max_position_residual_m": self.max_position_residual_m,
            "max_position_residual_allowed_m": self.max_position_residual_allowed_m,
        }


@dataclass(frozen=True)
class Px4ReceiveSample:
    """One passively received PX4 ``ATTITUDE`` boot timestamp."""

    px4_boot_ms: int
    host_monotonic_ns: int
    receive_sequence: int
    run_id: str


@dataclass(frozen=True)
class GazeboReceiveSample:
    """One passively received ROS ``/gazebo/model_states`` sample."""

    gazebo_sim_ns: int
    host_monotonic_ns: int
    receive_sequence: int
    run_id: str


@dataclass(frozen=True)
class HostReceiveBridge:
    """The calibration plus the transparent, non-same-message provenance."""

    calibration: ClockCalibration
    contract: str
    paired_samples: int
    max_host_receive_skew_ns: int

    def artifact(self) -> dict[str, object]:
        """Return the auditable mapping without recasting its provenance."""
        return {
            "schema_version": 1,
            "anchor_contract": self.contract,
            "run_id": self.calibration.run_id,
            "paired_samples": self.paired_samples,
            "max_host_receive_skew_ns": self.max_host_receive_skew_ns,
            "slope_ns_per_us": self.calibration.slope_ns_per_us,
            "intercept_ns": self.calibration.intercept_ns,
            "fit_max_residual_ns": self.calibration.max_residual_ns,
            "association_window_ns": self.calibration.association_window_ns,
            "px4_timestamp_source": "ATTITUDE.time_boot_ms",
            "px4_source_quantization_ns": 1_000_000,
        }


def write_clock_mapping(path: Path, bridge: HostReceiveBridge | GroundtruthClockBridge) -> None:
    """Exclusively create a durable mapping artifact; never overwrite evidence."""
    if path.exists():
        raise ContractViolation("clock mapping destination already exists")
    path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    encoded = json.dumps(bridge.artifact(), sort_keys=True, separators=(",", ":"), indent=2).encode("utf-8") + b"\n"
    try:
        with path.open("xb") as stream:
            stream.write(encoded)
            stream.flush()
            os.fsync(stream.fileno())
    except FileExistsError as error:
        raise ContractViolation("clock mapping destination already exists") from error
    directory_fd = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(directory_fd)
    finally:
        os.close(directory_fd)


def write_clock_bridge_inputs(
    path: Path,
    *,
    run_id: str,
    px4_samples: Iterable[Px4ReceiveSample],
    gazebo_samples: Iterable[GazeboReceiveSample],
    max_host_receive_skew_ns: int,
    max_residual_ns: int,
    association_window_ns: int,
) -> None:
    """Exclusively preserve the raw, passive inputs before a fit can reject.

    The mapping remains fail-closed: this artifact is diagnostic input, never
    a substitute for ``clock_mapping.json``.  It lets a sealed incomplete run
    be reproduced without inventing an unrecorded cross-clock association.
    """
    left, right = tuple(px4_samples), tuple(gazebo_samples)
    if not run_id or any(sample.run_id != run_id for sample in (*left, *right)):
        raise ContractViolation("clock bridge inputs must belong to the run")
    if path.exists():
        raise ContractViolation("clock bridge input destination already exists")
    path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    paired = _pair_by_receive_order(left, right, max_host_receive_skew_ns)
    payload = {
        "schema_version": 1,
        "anchor_contract": HOST_RECEIVE_BRIDGE_CONTRACT,
        "run_id": run_id,
        "policy": {
            "max_host_receive_skew_ns": max_host_receive_skew_ns,
            "max_residual_ns": max_residual_ns,
            "association_window_ns": association_window_ns,
        },
        "px4_samples": [
            {"px4_boot_ms": sample.px4_boot_ms, "host_monotonic_ns": sample.host_monotonic_ns,
             "receive_sequence": sample.receive_sequence}
            for sample in left
        ],
        "gazebo_samples": [
            {"gazebo_sim_ns": sample.gazebo_sim_ns, "host_monotonic_ns": sample.host_monotonic_ns,
             "receive_sequence": sample.receive_sequence}
            for sample in right
        ],
        "host_receive_pairs": [
            {
                "px4_receive_sequence": px4.receive_sequence,
                "px4_boot_ms": px4.px4_boot_ms,
                "gazebo_receive_sequence": gazebo.receive_sequence,
                "host_receive_skew_ns": abs(px4.host_monotonic_ns - gazebo.host_monotonic_ns),
            }
            for px4, gazebo in paired
        ],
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


def calibrate_host_receive_bridge(
    px4_samples: Iterable[Px4ReceiveSample],
    gazebo_samples: Iterable[GazeboReceiveSample],
    *,
    max_host_receive_skew_ns: int,
    max_residual_ns: int,
    association_window_ns: int,
) -> HostReceiveBridge:
    """Calibrate via adjacent receive-order pairs, or reject the evidence.

    PX4's MAVLink field is boot milliseconds, so its conversion to microseconds
    carries at most one millisecond of source quantization.  That uncertainty is
    deliberately added to the residual guard rather than hidden by rounding.
    """
    if max_host_receive_skew_ns <= 0:
        raise ContractViolation("host-receive skew threshold must be positive")
    left, right = tuple(px4_samples), tuple(gazebo_samples)
    _validate_samples(left, "PX4")
    _validate_samples(right, "Gazebo")
    run_ids = {sample.run_id for sample in (*left, *right)}
    if len(run_ids) != 1:
        raise ContractViolation("host-receive samples must belong to one nonempty run")

    paired = _pair_by_receive_order(left, right, max_host_receive_skew_ns)
    if len(paired) < 3:
        raise ContractViolation("clock bridge requires at least three host-paired samples")
    anchors = tuple(
        ClockAnchor(px4.px4_boot_ms * 1_000, gazebo.gazebo_sim_ns, index, px4.run_id)
        for index, (px4, gazebo) in enumerate(paired, start=1)
    )
    calibration = calibrate_clocks(
        anchors, max_residual_ns=max_residual_ns + 1_000_000,
        association_window_ns=association_window_ns,
    )
    return HostReceiveBridge(
        calibration=calibration,
        contract=HOST_RECEIVE_BRIDGE_CONTRACT,
        paired_samples=len(paired),
        max_host_receive_skew_ns=max(abs(px4.host_monotonic_ns - gazebo.host_monotonic_ns) for px4, gazebo in paired),
    )


def calibrate_groundtruth_position_bridge(
    px4_samples: Iterable[Px4GroundtruthSample], gazebo_samples: Iterable[GazeboPositionSample], *,
    max_residual_ns: int, association_window_ns: int, min_speed_m_s: float,
    max_position_residual_m: float,
) -> GroundtruthClockBridge:
    """Fit a clock map from matching PX4-groundtruth and Gazebo positions.

    PX4's groundtruth local position is an archived ULog topic, while the
    Gazebo model-state recorder is an independent read-only trajectory.  The
    NED/ENU transform is explicit and the pairing is monotonic.  Stationary
    samples are excluded because their identical positions cannot establish a
    unique time correspondence.
    """
    left, right = tuple(px4_samples), tuple(gazebo_samples)
    if min_speed_m_s <= 0 or max_position_residual_m <= 0:
        raise ContractViolation("groundtruth clock pairing bounds must be positive")
    if len(left) < 3 or len(right) < 3:
        raise ContractViolation("groundtruth clock pairing requires at least three samples per source")
    run_ids = {sample.run_id for sample in (*left, *right)}
    if len(run_ids) != 1 or not next(iter(run_ids)):
        raise ContractViolation("groundtruth clock samples must belong to one nonempty run")
    if any(current.timestamp_us <= previous.timestamp_us or current.sequence <= previous.sequence
           for previous, current in zip(left, left[1:])):
        raise ContractViolation("PX4 groundtruth timeline is not strictly increasing")
    if any(current.gazebo_sim_ns <= previous.gazebo_sim_ns or current.sequence <= previous.sequence
           for previous, current in zip(right, right[1:])):
        raise ContractViolation("Gazebo groundtruth timeline is not strictly increasing")
    origin = right[0].position_xyz
    paired: list[tuple[Px4GroundtruthSample, GazeboPositionSample, float]] = []
    cursor = 0
    for px4 in left:
        if px4.speed_m_s < min_speed_m_s:
            continue
        candidates = tuple(enumerate(right[cursor:-1], start=cursor))
        if not candidates:
            break
        index, fraction, residual = min(
            (_project_onto_gazebo_segment(px4, right[index], right[index + 1], origin, index)
             for index, _ in candidates),
            key=lambda item: item[2],
        )
        # A clamped endpoint would silently extrapolate after the recorder has
        # stopped.  Reject it instead of weakening the clock residual budget.
        if residual <= max_position_residual_m and 0.01 < fraction < 0.99:
            start, end = right[index], right[index + 1]
            interpolated_ns = round(start.gazebo_sim_ns + fraction * (end.gazebo_sim_ns - start.gazebo_sim_ns))
            interpolated_position = tuple(
                start.position_xyz[axis] + fraction * (end.position_xyz[axis] - start.position_xyz[axis])
                for axis in range(3)
            )
            paired.append((px4, GazeboPositionSample(interpolated_ns, interpolated_position, index + 1, px4.run_id), residual))
            cursor = index
    if len(paired) < 3:
        raise ContractViolation("groundtruth clock pairing produced fewer than three motion-correlated anchors")
    first_gazebo = paired[0][1].position_xyz
    if max(math.dist(gazebo.position_xyz, first_gazebo) for _, gazebo, _ in paired) <= max_position_residual_m:
        raise ContractViolation("groundtruth clock pairing is stationary and cannot establish a unique time correspondence")
    anchors = tuple(
        ClockAnchor(px4.timestamp_us, gazebo.gazebo_sim_ns, index, px4.run_id)
        for index, (px4, gazebo, _) in enumerate(paired, start=1)
    )
    calibration = calibrate_clocks(
        anchors, max_residual_ns=max_residual_ns + 1_000_000,
        association_window_ns=association_window_ns,
    )
    return GroundtruthClockBridge(
        calibration=calibration, paired_samples=len(paired),
        max_position_residual_m=max(residual for _, _, residual in paired),
        min_speed_m_s=min_speed_m_s, max_position_residual_allowed_m=max_position_residual_m,
    )


def _project_onto_gazebo_segment(
    px4: Px4GroundtruthSample, start: GazeboPositionSample, end: GazeboPositionSample,
    origin_xyz: tuple[float, float, float], index: int,
) -> tuple[int, float, float]:
    """Project a moving PX4 groundtruth point onto one Gazebo trace segment."""
    start_ned = _gazebo_to_ned(start.position_xyz, origin_xyz)
    end_ned = _gazebo_to_ned(end.position_xyz, origin_xyz)
    direction = tuple(end_ned[axis] - start_ned[axis] for axis in range(3))
    squared_length = sum(component * component for component in direction)
    target = (px4.north_m, px4.east_m, px4.down_m)
    fraction = 0.0 if squared_length == 0 else max(0.0, min(1.0, sum(
        (target[axis] - start_ned[axis]) * direction[axis] for axis in range(3)
    ) / squared_length))
    residual = math.dist(target, tuple(start_ned[axis] + fraction * direction[axis] for axis in range(3)))
    return index, fraction, residual


def _gazebo_to_ned(
    position_xyz: tuple[float, float, float], origin_xyz: tuple[float, float, float],
) -> tuple[float, float, float]:
    gazebo_x, gazebo_y, gazebo_z = position_xyz
    origin_x, origin_y, origin_z = origin_xyz
    return gazebo_y - origin_y, gazebo_x - origin_x, -(gazebo_z - origin_z)


def _validate_samples(samples: tuple[Px4ReceiveSample, ...] | tuple[GazeboReceiveSample, ...], label: str) -> None:
    if len(samples) < 3:
        raise ContractViolation(f"{label} receive timeline requires at least three samples")
    if any(not sample.run_id or sample.host_monotonic_ns < 0 or sample.receive_sequence < 1 for sample in samples):
        raise ContractViolation(f"{label} receive timeline has invalid metadata")
    if any(
        current.host_monotonic_ns <= previous.host_monotonic_ns
        or current.receive_sequence <= previous.receive_sequence
        for previous, current in zip(samples, samples[1:])
    ):
        raise ContractViolation(f"{label} receive timeline is not strictly increasing")
    if label == "PX4" and any(sample.px4_boot_ms < 0 for sample in samples):
        raise ContractViolation("PX4 receive timeline has invalid boot time")
    if label == "Gazebo" and any(sample.gazebo_sim_ns < 0 for sample in samples):
        raise ContractViolation("Gazebo receive timeline has invalid simulation time")


def _pair_by_receive_order(
    px4: tuple[Px4ReceiveSample, ...], gazebo: tuple[GazeboReceiveSample, ...], max_skew_ns: int
) -> tuple[tuple[Px4ReceiveSample, GazeboReceiveSample], ...]:
    """Pair each PX4 receipt with its closest unused Gazebo receipt in order."""
    result: list[tuple[Px4ReceiveSample, GazeboReceiveSample]] = []
    cursor = 0
    for sample in px4:
        candidates = [
            (index, item)
            for index, item in enumerate(gazebo[cursor:], start=cursor)
            if abs(sample.host_monotonic_ns - item.host_monotonic_ns) <= max_skew_ns
        ]
        if not candidates:
            continue
        index, match = min(candidates, key=lambda item: abs(sample.host_monotonic_ns - item[1].host_monotonic_ns))
        result.append((sample, match))
        cursor = index + 1
    return tuple(result)

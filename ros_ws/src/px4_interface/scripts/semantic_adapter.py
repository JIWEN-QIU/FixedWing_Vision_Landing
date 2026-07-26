#!/usr/bin/env python3
"""Fail-closed Phase 3 conversion from visual guidance to PX4 heading intent.

This module is deliberately ROS- and transport-free.  The only executable
value it creates is a calibrated PX4-NED ground-heading target.  Image-relative
angles remain on this side of the boundary and are never serialized by the
custom MAVLink/uORB request schema.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any, Mapping, Optional


PROTOCOL_VERSION = 1
SEMANTIC_REFERENCE_PX4_NED_GROUND_HEADING = 1
SIGN_DECLARATION_CALIBRATED = 1
RISK_VALUES = {"none": 0, "caution": 1, "high": 2, "unknown": 3}


def _finite(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def wrap_pi(angle_rad: float) -> float:
    """Normalize an angle to the PX4 contract interval ``(-pi, pi]``."""

    wrapped = (angle_rad + math.pi) % (2.0 * math.pi) - math.pi
    return math.pi if wrapped == -math.pi else wrapped


@dataclass(frozen=True)
class AdapterConfig:
    # Zero deliberately means uncalibrated: deployment must explicitly select
    # the verified camera/body-to-PX4-NED yaw sign.
    calibrated_yaw_sign: int = 0
    max_visual_correction_deg: float = 12.0
    heading_status_max_age_sec: float = 0.25
    cached_advice_timeout_sec: float = 0.20
    relative_ttl_us: int = 150_000
    aligned_correction_tolerance_deg: float = 1.0


@dataclass(frozen=True)
class Px4HeadingStatus:
    px4_boot_nonce: int
    vehicle_heading_rad_ned: float
    vehicle_heading_timestamp: int
    protocol_version: int = PROTOCOL_VERSION
    received_monotonic_sec: float = 0.0
    handoff_eligible: bool = False
    # Read-only state-machine diagnostics carried by GROUND_ALIGNMENT_STATUS.
    # They never participate in target construction or authorization.
    acknowledgment: int = 0
    state: int = 0
    reason: int = 0
    accepted_sender_session_id: int = 0
    accepted_sequence: int = 0


@dataclass(frozen=True)
class GroundAlignmentRequest:
    """Exact semantic payload sent to custom MAVLink; no visual-angle fields."""

    px4_boot_nonce: int
    sender_session_id: int
    sequence: int
    vehicle_heading_timestamp: int
    target_ground_heading_rad_ned: float
    relative_ttl_us: int
    protocol_version: int
    semantic_reference: int
    sign_declaration: int
    lateral_edge_risk: int
    edge_recovery_authorized: bool
    requested_authorization: bool
    visual_aligned_candidate: bool
    diagnostic_reason: int


@dataclass(frozen=True)
class AdapterResult:
    request: Optional[GroundAlignmentRequest]
    reason: str
    used_cached_advice: bool = False


@dataclass(frozen=True)
class _CachedAdvice:
    """An immutable request that was already constructed from valid guidance."""

    request: GroundAlignmentRequest
    stored_monotonic_sec: float


class SemanticAdapter:
    """Converts only valid Phase 2 guidance under a fresh PX4 handshake."""

    def __init__(self, config: AdapterConfig) -> None:
        self._config = config
        self._cached_advice: Optional[_CachedAdvice] = None

    def adapt(
        self,
        command: Any,
        status: Optional[Px4HeadingStatus],
        sender_session_id: int,
        sequence: int,
        now_monotonic_sec: float,
    ) -> AdapterResult:
        status_reason = self._validate_status(status, now_monotonic_sec)
        if status_reason:
            return AdapterResult(None, status_reason)
        if not _valid_positive_uint64(sender_session_id) or not _valid_positive_uint64(sequence):
            return AdapterResult(None, "sender_session_or_sequence_invalid")

        command_reason, correction_deg, risk, edge_recovery_authorized = self._validate_command(command)
        if command_reason == "lateral_edge_risk_high":
            cached = self._usable_cached_advice(now_monotonic_sec)
            if cached is None:
                return AdapterResult(None, "lateral_edge_risk_high_no_cached_advice")
            return AdapterResult(
                cached.request,
                "lateral_edge_risk_high_retained_request",
                used_cached_advice=True,
            )
        if command_reason:
            return AdapterResult(None, command_reason)

        assert correction_deg is not None and risk is not None and edge_recovery_authorized is not None
        request = self._make_request(
            status, sender_session_id, sequence, correction_deg, risk,
            edge_recovery_authorized,
        )
        self._cached_advice = _CachedAdvice(request, now_monotonic_sec)
        return AdapterResult(request, "ok")

    def withdraw_cached_advice(self) -> None:
        self._cached_advice = None

    def _validate_status(self, status: Optional[Px4HeadingStatus], now: float) -> Optional[str]:
        if self._config.calibrated_yaw_sign not in (-1, 1):
            return "camera_to_px4_sign_uncalibrated"
        if not all(_finite(value) for value in (
            self._config.max_visual_correction_deg,
            self._config.heading_status_max_age_sec,
            self._config.cached_advice_timeout_sec,
            self._config.aligned_correction_tolerance_deg,
            now,
        )):
            return "adapter_time_configuration_invalid"
        cache_ttl_us = int(self._config.cached_advice_timeout_sec * 1_000_000)
        if (
            self._config.max_visual_correction_deg < 0.0
            or self._config.heading_status_max_age_sec < 0.0
            or self._config.cached_advice_timeout_sec <= 0.0
            or self._config.aligned_correction_tolerance_deg < 0.0
            or not _valid_ttl(self._config.relative_ttl_us)
            or self._config.relative_ttl_us > cache_ttl_us
        ):
            return "adapter_configuration_invalid"
        if status is None:
            return "px4_heading_status_missing"
        if status.protocol_version != PROTOCOL_VERSION:
            return "px4_heading_status_protocol_unsupported"
        if not _valid_uint64(status.px4_boot_nonce) or status.px4_boot_nonce == 0:
            return "px4_boot_nonce_invalid"
        if not _valid_uint64(status.vehicle_heading_timestamp) or status.vehicle_heading_timestamp == 0:
            return "px4_heading_timestamp_invalid"
        if not _finite(status.vehicle_heading_rad_ned):
            return "px4_heading_nonfinite"
        # ROS and PX4 monotonic clocks are not comparable.  Freshness is based
        # solely on local receipt age; PX4 validates its echoed hrt timestamp.
        if not _finite(status.received_monotonic_sec) or now - status.received_monotonic_sec > self._config.heading_status_max_age_sec:
            return "px4_heading_status_stale"
        if now < status.received_monotonic_sec:
            return "adapter_monotonic_time_invalid"
        return None

    def _validate_command(self, command: Any) -> tuple[Optional[str], Optional[float], Optional[int], Optional[bool]]:
        if not isinstance(command, Mapping):
            return "guidance_command_invalid", None, None, None
        if command.get("schema_version") != 2:
            return "guidance_schema_unsupported", None, None, None
        if command.get("available") is not True or command.get("availability_reason") != "ok":
            return "guidance_unavailable", None, None, None
        if command.get("correction_units") != "degrees":
            return "guidance_correction_units_invalid", None, None, None
        if command.get("positive_correction_convention") != "rightward_image_alignment_correction":
            return "guidance_sign_convention_invalid", None, None, None
        if command.get("target") != "reduce_runway_heading_error_to_zero":
            return "guidance_target_invalid", None, None, None
        if command.get("freshness") != "fresh" or command.get("stability") != "stable":
            return "guidance_not_fresh_or_stable", None, None, None
        correction = command.get("visual_correction_deg")
        if not _finite(correction):
            return "guidance_visual_correction_invalid", None, None, None
        if abs(float(correction)) > self._config.max_visual_correction_deg:
            return "guidance_visual_correction_out_of_bounds", None, None, None
        risk_name = command.get("lateral_edge_risk")
        if risk_name not in RISK_VALUES:
            return "guidance_lateral_edge_risk_invalid", None, None, None
        edge_recovery_authorized = command.get("edge_recovery_authorized", False)
        if not isinstance(edge_recovery_authorized, bool):
            return "guidance_edge_recovery_authorization_invalid", None, None, None
        if risk_name == "high" and not edge_recovery_authorized:
            return "lateral_edge_risk_high", None, None, None
        # A recovery authorization is meaningful only at high edge risk; never
        # propagate a spurious authorization from a lower-risk command.
        return None, float(correction), RISK_VALUES[risk_name], (
            risk_name == "high" and edge_recovery_authorized
        )

    def _usable_cached_advice(self, now: float) -> Optional[_CachedAdvice]:
        cached = self._cached_advice
        if cached is None or not _finite(now) or now < cached.stored_monotonic_sec:
            return None
        if not _finite(self._config.cached_advice_timeout_sec) or self._config.cached_advice_timeout_sec < 0.0:
            return None
        return cached if now - cached.stored_monotonic_sec <= self._config.cached_advice_timeout_sec else None

    def _make_request(self, status: Px4HeadingStatus, session_id: int, sequence: int,
                      correction_deg: float, risk: int,
                      edge_recovery_authorized: bool) -> GroundAlignmentRequest:
        target = wrap_pi(status.vehicle_heading_rad_ned + self._config.calibrated_yaw_sign * math.radians(correction_deg))
        return GroundAlignmentRequest(
            px4_boot_nonce=status.px4_boot_nonce,
            sender_session_id=session_id,
            sequence=sequence,
            vehicle_heading_timestamp=status.vehicle_heading_timestamp,
            target_ground_heading_rad_ned=target,
            relative_ttl_us=self._config.relative_ttl_us,
            protocol_version=PROTOCOL_VERSION,
            semantic_reference=SEMANTIC_REFERENCE_PX4_NED_GROUND_HEADING,
            sign_declaration=SIGN_DECLARATION_CALIBRATED,
            lateral_edge_risk=risk,
            edge_recovery_authorized=edge_recovery_authorized,
            requested_authorization=True,
            visual_aligned_candidate=abs(correction_deg) <= self._config.aligned_correction_tolerance_deg,
            diagnostic_reason=0,
        )


def _valid_uint64(value: Any) -> bool:
    return isinstance(value, int) and not isinstance(value, bool) and 0 <= value <= 0xFFFFFFFFFFFFFFFF


def _valid_positive_uint64(value: Any) -> bool:
    return _valid_uint64(value) and value != 0


def _valid_ttl(value: Any) -> bool:
    return isinstance(value, int) and not isinstance(value, bool) and 1 <= value <= 0xFFFFFFFF

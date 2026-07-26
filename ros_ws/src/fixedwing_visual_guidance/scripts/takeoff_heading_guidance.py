#!/usr/bin/env python3
"""Pure visual-heading guidance contract.

This module deliberately expresses only image/runway-relative semantics.  It
does not encode vehicle, world, actuator, or simulator meaning.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
import math
from typing import Any, Mapping, Optional


RUNWAY_STATE_SCHEMA_VERSION = 2
GUIDANCE_SCHEMA_VERSION = 2
HEADING_UNITS = "degrees"
POSITIVE_HEADING_CONVENTION = "runway_direction_right_of_image_center"
POSITIVE_CORRECTION_CONVENTION = "rightward_image_alignment_correction"
TARGET = "reduce_runway_heading_error_to_zero"
FRESHNESS_VALUES = frozenset(("fresh", "stale", "missing"))
STABILITY_VALUES = frozenset(("stable", "unstable", "unknown"))
LATERAL_EDGE_RISK_VALUES = frozenset(("none", "caution", "high", "unknown"))


@dataclass(frozen=True)
class GuidanceConfig:
    """Visual-semantic shaping parameters for a heading correction."""

    heading_to_correction_ratio: float = 1.0
    max_visual_correction_deg: float = 12.0
    smoothing_factor: float = 0.35
    # These values are consumed by the ROS adapter, but preserving them here
    # prevents a safe runtime fallback from concealing invalid launch config.
    state_timeout_sec: float = 0.75
    publish_hz: float = 10.0


@dataclass(frozen=True)
class GuidanceCommand:
    """Serializable visual guidance, intentionally not an actuator command."""

    schema_version: int
    available: bool
    availability_reason: str
    heading_error_deg: Optional[float]
    visual_correction_deg: Optional[float]
    correction_units: str
    positive_correction_convention: str
    target: str
    source: str
    quality: Optional[float]
    freshness: str
    stability: str
    lateral_stability: str
    lateral_edge_risk: str
    # A semantic safety authorization, not a lateral measurement.  It is true
    # only when a high-edge-risk image has enough signed evidence to show that
    # the proposed visual correction turns back toward the runway centre.
    edge_recovery_authorized: bool

    def as_dict(self) -> dict[str, object]:
        return asdict(self)


def _finite(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _enum_or_default(value: Any, allowed: frozenset[str], default: str) -> str:
    """Return a validated string enum without hashing arbitrary input."""

    return value if isinstance(value, str) and value in allowed else default


def _context(state: Mapping[str, Any]) -> dict[str, Any]:
    """Copy diagnostic context only after the correction has been determined."""

    quality = state.get("quality")
    lateral_error = state.get("lateral_error_runway_half_width")
    lateral_edge_risk = state.get("lateral_edge_risk")
    return {
        "source": state.get("source") if isinstance(state.get("source"), str) and state.get("source").strip() else "unknown",
        "quality": float(quality) if _finite(quality) else None,
        "freshness": _enum_or_default(
            state.get("freshness"), FRESHNESS_VALUES, "missing"
        ),
        "stability": _enum_or_default(
            state.get("stability"), STABILITY_VALUES, "unknown"
        ),
        "lateral_stability": _enum_or_default(
            state.get("lateral_stability"), STABILITY_VALUES, "unknown"
        ),
        # Risk is advisory lateral context.  Normalize malformed publisher
        # values instead of making them a hidden availability gate.
        "lateral_edge_risk": (
            lateral_edge_risk
            if _finite(lateral_error)
            and isinstance(lateral_edge_risk, str)
            and lateral_edge_risk in LATERAL_EDGE_RISK_VALUES
            else "unknown"
        ),
    }


def _edge_recovery_authorized(state: Mapping[str, Any], correction_deg: float,
                              lateral_edge_risk: str) -> bool:
    """Authorize only a high-risk correction that heads toward the centre.

    ``lateral_error_runway_half_width`` is positive when the runway centre is
    right of the image centre, and a positive correction is a rightward image
    alignment correction.  Equal signs therefore mean the proposed turn is
    toward the centre.  Missing, zero, malformed, or outward evidence is not
    authorization.
    """

    lateral_error = state.get("lateral_error_runway_half_width")
    return (
        lateral_edge_risk == "high"
        and state.get("lateral_stability") == "stable"
        and _finite(lateral_error)
        and _finite(correction_deg)
        and float(lateral_error) * float(correction_deg) > 0.0
    )


def _nullable_finite(value: Any) -> bool:
    return value is None or _finite(value)


def _state_schema_is_valid(state: Mapping[str, Any]) -> bool:
    """Validate every control-relevant RunwayState field before use.

    Lateral edge risk is intentionally excluded: it is normalized diagnostic
    context and cannot change heading guidance availability or correction.
    """

    required = (
        "schema_version", "heading_error_deg", "heading_units",
        "positive_heading_convention", "quality", "source", "freshness",
        "stability", "lateral_stability", "valid", "validity_reason",
    )
    if any(field not in state for field in required):
        return False
    if (
        not isinstance(state["schema_version"], int)
        or isinstance(state["schema_version"], bool)
        or state["heading_units"] != HEADING_UNITS
        or state["positive_heading_convention"] != POSITIVE_HEADING_CONVENTION
        or not _nullable_finite(state["heading_error_deg"])
        or not _nullable_finite(state["quality"])
        or not isinstance(state["source"], str)
        or not isinstance(state["valid"], bool)
        or not isinstance(state["validity_reason"], str)
        or not state["validity_reason"].strip()
        or not isinstance(state["freshness"], str)
        or state["freshness"] not in FRESHNESS_VALUES
        or not isinstance(state["stability"], str)
        or state["stability"] not in STABILITY_VALUES
        or not isinstance(state["lateral_stability"], str)
        or state["lateral_stability"] not in STABILITY_VALUES
    ):
        return False
    return (
        state["valid"] and state["validity_reason"] == "ok"
    ) or (
        not state["valid"] and state["validity_reason"] != "ok"
    )


def _config_is_valid(config: GuidanceConfig) -> bool:
    return all(
        _finite(value)
        for value in (
            config.heading_to_correction_ratio,
            config.max_visual_correction_deg,
            config.smoothing_factor,
            config.state_timeout_sec,
            config.publish_hz,
        )
    ) and (
        float(config.heading_to_correction_ratio) >= 0.0
        and float(config.max_visual_correction_deg) >= 0.0
        and 0.0 <= float(config.smoothing_factor) <= 1.0
        and float(config.state_timeout_sec) >= 0.0
        and float(config.publish_hz) > 0.0
    )


def _unavailable(reason: str, state: Optional[Mapping[str, Any]]) -> GuidanceCommand:
    context = _context(state) if state is not None else {
        "source": "unknown",
        "quality": None,
        "freshness": "missing",
        "stability": "unknown",
        "lateral_stability": "unknown",
        "lateral_edge_risk": "unknown",
        "edge_recovery_authorized": False,
    }
    context["edge_recovery_authorized"] = False
    return GuidanceCommand(
        schema_version=GUIDANCE_SCHEMA_VERSION,
        available=False,
        availability_reason=reason,
        heading_error_deg=None,
        visual_correction_deg=None,
        correction_units=HEADING_UNITS,
        positive_correction_convention=POSITIVE_CORRECTION_CONVENTION,
        target=TARGET,
        **context,
    )


def build_guidance(
    state: Optional[Mapping[str, Any]],
    previous_correction_deg: Optional[float] = None,
    config: GuidanceConfig = GuidanceConfig(),
) -> GuidanceCommand:
    """Map valid heading evidence to bounded, exponentially smoothed guidance.

    The correction is computed before lateral context is copied.  Consequently,
    ``lateral_error_runway_half_width`` and ``lateral_edge_risk`` cannot change
    its value, target, sign, or availability.  They can only produce the
    separate, fail-closed ``edge_recovery_authorized`` safety authorization.
    """

    if state is None:
        return _unavailable("runway_state_missing", None)
    if not isinstance(state, Mapping):
        return _unavailable("runway_state_invalid", None)
    if not _state_schema_is_valid(state):
        return _unavailable("runway_state_context_invalid", state)
    if state.get("schema_version") != RUNWAY_STATE_SCHEMA_VERSION:
        return _unavailable("runway_state_schema_unsupported", state)
    source = state.get("source")
    if not source.strip() or source == "unknown":
        return _unavailable("heading_source_unavailable", state)
    if state.get("valid") is not True:
        return _unavailable(str(state.get("validity_reason") or "runway_state_invalid"), state)
    if state.get("freshness") != "fresh":
        return _unavailable("runway_state_not_fresh", state)
    if state.get("stability") != "stable":
        return _unavailable("heading_evidence_unstable", state)

    heading_error_deg = state.get("heading_error_deg")
    quality = state.get("quality")
    if not _finite(heading_error_deg):
        return _unavailable("heading_error_unavailable", state)
    if not _finite(quality):
        return _unavailable("quality_unavailable", state)

    if not _config_is_valid(config):
        return _unavailable("guidance_configuration_invalid", state)

    ratio = float(config.heading_to_correction_ratio)
    maximum = float(config.max_visual_correction_deg)
    smoothing = float(config.smoothing_factor)
    raw = float(heading_error_deg) * ratio
    bounded = min(max(raw, -maximum), maximum)
    if _finite(previous_correction_deg):
        correction = float(previous_correction_deg) + smoothing * (
            bounded - float(previous_correction_deg)
        )
    else:
        correction = bounded
    correction = min(max(correction, -maximum), maximum)

    # Lateral values are copied only as post-mapping context.  At high edge
    # risk they may authorize a centre-seeking correction, but never reshape
    # the Phase 2 correction itself.
    context = _context(state)
    context["edge_recovery_authorized"] = _edge_recovery_authorized(
        state, correction, context["lateral_edge_risk"]
    )
    return GuidanceCommand(
        schema_version=GUIDANCE_SCHEMA_VERSION,
        available=True,
        availability_reason="ok",
        heading_error_deg=float(heading_error_deg),
        visual_correction_deg=correction,
        correction_units=HEADING_UNITS,
        positive_correction_convention=POSITIVE_CORRECTION_CONVENTION,
        target=TARGET,
        **context,
    )

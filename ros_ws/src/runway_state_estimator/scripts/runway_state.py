#!/usr/bin/env python3
"""Pure semantic contract for runway-vision observations.

This module intentionally has no ROS imports.  It describes the observation
state only; downstream consumers choose any control policy separately.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
import math
from typing import Optional


FRESH = "fresh"
STALE = "stale"
MISSING = "missing"
STABLE = "stable"
UNSTABLE = "unstable"
UNKNOWN = "unknown"

POSITIVE_HEADING_CONVENTION = "runway_direction_right_of_image_center"
POSITIVE_LATERAL_CONVENTION = "runway_center_right_of_image_center"


@dataclass(frozen=True)
class VisionObservation:
    """One coherent set of scalar observations emitted by ``runway_vision``."""

    interface_valid: Optional[bool]
    heading_error_deg: Optional[float]
    lateral_error_runway_half_width: Optional[float]
    confidence: Optional[float]
    heading_source: Optional[str]
    age_sec: Optional[float]


@dataclass(frozen=True)
class RunwayState:
    """Stable, serializable semantic state for a runway observation."""

    schema_version: int
    heading_error_deg: Optional[float]
    lateral_error_runway_half_width: Optional[float]
    heading_units: str
    positive_heading_convention: str
    positive_lateral_convention: str
    quality: Optional[float]
    source: str
    freshness: str
    stability: str
    lateral_stability: str
    valid: bool
    validity_reason: str
    lateral_edge_risk: str

    def as_dict(self) -> dict[str, object]:
        return asdict(self)


@dataclass(frozen=True)
class RunwayStateConfig:
    min_quality: float = 0.0
    max_age_sec: float = 0.5
    stable_heading_delta_deg: float = 2.0
    stable_lateral_delta_half_width: float = 0.10
    lateral_edge_caution_half_width: float = 0.60
    lateral_edge_high_half_width: float = 0.85
    # The adapter owns the timer, but its requested cadence remains semantic
    # configuration: a fallback timer must not turn an invalid launch value
    # into an apparently valid runway state.
    publish_hz: float = 10.0


def _finite(value: Optional[float]) -> bool:
    return (
        isinstance(value, (int, float))
        and not isinstance(value, bool)
        and math.isfinite(value)
    )


def _source(value: Optional[str]) -> str:
    normalized = value.strip() if isinstance(value, str) else ""
    return normalized if normalized else UNKNOWN


def freshness_for(age_sec: Optional[float], max_age_sec: float) -> str:
    if not _finite(age_sec) or age_sec < 0.0 or not _finite(max_age_sec) or max_age_sec < 0.0:
        return MISSING
    return FRESH if age_sec <= max_age_sec else STALE


def lateral_edge_risk_for(lateral_error: Optional[float], config: RunwayStateConfig) -> str:
    if not lateral_edge_thresholds_are_valid(config):
        return UNKNOWN
    if not _finite(lateral_error):
        return UNKNOWN
    magnitude = abs(float(lateral_error))
    if magnitude >= config.lateral_edge_high_half_width:
        return "high"
    if magnitude >= config.lateral_edge_caution_half_width:
        return "caution"
    return "none"


def heading_config_is_valid(config: RunwayStateConfig) -> bool:
    """Return whether configuration required for heading validity is coherent."""

    values = (
        config.min_quality,
        config.max_age_sec,
        config.stable_heading_delta_deg,
        config.publish_hz,
    )
    if not all(_finite(value) for value in values):
        return False
    return (
        0.0 <= float(config.min_quality) <= 1.0
        and float(config.max_age_sec) >= 0.0
        and float(config.stable_heading_delta_deg) >= 0.0
        and float(config.publish_hz) > 0.0
    )


def lateral_edge_thresholds_are_valid(config: RunwayStateConfig) -> bool:
    """Return whether advisory lateral edge-risk thresholds are usable."""

    caution = config.lateral_edge_caution_half_width
    high = config.lateral_edge_high_half_width
    return (
        _finite(caution)
        and _finite(high)
        and 0.0 <= float(caution) <= float(high)
    )


def config_is_valid(config: RunwayStateConfig) -> bool:
    """Backward-compatible heading-state configuration validation."""

    return heading_config_is_valid(config)


def stability_for(
    observation: VisionObservation,
    previous: Optional[VisionObservation],
    config: RunwayStateConfig,
) -> str:
    if previous is None:
        return UNKNOWN
    stable_delta = config.stable_heading_delta_deg
    if not all(
        (
            observation.interface_valid is True,
            previous.interface_valid is True,
            _finite(observation.heading_error_deg),
            _finite(previous.heading_error_deg),
            freshness_for(observation.age_sec, config.max_age_sec) == FRESH,
            freshness_for(previous.age_sec, config.max_age_sec) == FRESH,
            _source(observation.heading_source) != UNKNOWN,
            _source(previous.heading_source) != UNKNOWN,
            _finite(stable_delta),
            _finite(stable_delta) and float(stable_delta) >= 0.0,
        )
    ):
        return UNKNOWN
    if _source(observation.heading_source) != _source(previous.heading_source):
        return UNSTABLE
    heading_delta = abs(float(observation.heading_error_deg) - float(previous.heading_error_deg))
    if heading_delta <= float(stable_delta):
        return STABLE
    return UNSTABLE


def lateral_stability_for(
    observation: VisionObservation,
    previous: Optional[VisionObservation],
    config: RunwayStateConfig,
) -> str:
    """Require two fresh, same-sided lateral observations for edge recovery."""
    if previous is None:
        return UNKNOWN
    lateral_delta = config.stable_lateral_delta_half_width
    if not all(
        (
            observation.interface_valid is True,
            previous.interface_valid is True,
            _finite(observation.lateral_error_runway_half_width),
            _finite(previous.lateral_error_runway_half_width),
            freshness_for(observation.age_sec, config.max_age_sec) == FRESH,
            freshness_for(previous.age_sec, config.max_age_sec) == FRESH,
            _finite(lateral_delta),
            float(lateral_delta) >= 0.0,
        )
    ):
        return UNKNOWN
    current = float(observation.lateral_error_runway_half_width)
    prior = float(previous.lateral_error_runway_half_width)
    if current == 0.0 or prior == 0.0 or current * prior < 0.0:
        return UNSTABLE
    return STABLE if abs(current - prior) <= float(lateral_delta) else UNSTABLE


def build_runway_state(
    observation: VisionObservation,
    previous: Optional[VisionObservation] = None,
    config: RunwayStateConfig = RunwayStateConfig(),
) -> RunwayState:
    """Build a state and keep validity independent from edge-risk annotation."""

    configuration_valid = heading_config_is_valid(config)
    freshness = freshness_for(observation.age_sec, config.max_age_sec)
    source = _source(observation.heading_source)
    stability = stability_for(observation, previous, config)
    lateral_stability = lateral_stability_for(observation, previous, config)
    quality = float(observation.confidence) if _finite(observation.confidence) else None

    if not configuration_valid:
        valid, reason = False, "runway_state_configuration_invalid"
    elif observation.interface_valid is not True:
        valid, reason = False, "vision_interface_invalid"
    elif freshness != FRESH:
        valid, reason = False, "vision_observation_" + freshness
    elif not _finite(observation.heading_error_deg):
        valid, reason = False, "heading_error_unavailable"
    elif quality is None:
        valid, reason = False, "quality_unavailable"
    elif quality < config.min_quality:
        valid, reason = False, "quality_below_minimum"
    elif source == UNKNOWN:
        valid, reason = False, "heading_source_unavailable"
    elif stability == UNSTABLE:
        valid, reason = False, "heading_evidence_unstable"
    elif stability != STABLE:
        valid, reason = False, "heading_evidence_unavailable"
    else:
        valid, reason = True, "ok"

    return RunwayState(
        # v2 adds independently-evaluated lateral evidence.  It remains
        # non-gating for heading validity; it can only support the separate
        # Phase 3 edge-recovery authorization downstream.
        schema_version=2,
        heading_error_deg=(float(observation.heading_error_deg) if _finite(observation.heading_error_deg) else None),
        lateral_error_runway_half_width=(
            float(observation.lateral_error_runway_half_width)
            if _finite(observation.lateral_error_runway_half_width)
            else None
        ),
        heading_units="degrees",
        positive_heading_convention=POSITIVE_HEADING_CONVENTION,
        positive_lateral_convention=POSITIVE_LATERAL_CONVENTION,
        quality=quality,
        source=source,
        freshness=freshness,
        stability=stability,
        lateral_stability=lateral_stability,
        valid=valid,
        validity_reason=reason,
        lateral_edge_risk=lateral_edge_risk_for(
            observation.lateral_error_runway_half_width, config
        ),
    )

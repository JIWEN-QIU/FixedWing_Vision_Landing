"""Pure, fail-closed reduction of a calibrated ULog/Gazebo evidence pair.

The reducer deliberately has no file, clock, or process dependencies.  Callers
provide decoded events and the same-run calibration anchors, which makes all
decisions deterministic and straightforward to exercise with fake traces.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable, Sequence

from .contracts import ContractViolation, Decision


@dataclass(frozen=True)
class TimedEvent:
    """One decoded observation.

    ``monotonic_ns`` is Gazebo simulation time for Gazebo events and PX4 HRT
    expressed in nanoseconds for ULog events.  ``px4_hrt_us`` removes that
    representation ambiguity for callers that retain the original HRT field.
    """

    source: str
    monotonic_ns: int
    kind: str
    value: str
    px4_hrt_us: int | None = None
    run_id: str = ""


@dataclass(frozen=True)
class ClockAnchor:
    px4_hrt_us: int
    gazebo_sim_ns: int
    receive_sequence: int
    run_id: str = ""


@dataclass(frozen=True)
class ClockCalibration:
    slope_ns_per_us: float
    intercept_ns: float
    max_residual_ns: float
    association_window_ns: int
    run_id: str = ""

    def gazebo_ns(self, px4_hrt_us: int) -> float:
        return self.slope_ns_per_us * px4_hrt_us + self.intercept_ns


@dataclass(frozen=True)
class EvidenceItem:
    """A fact (not an explanation) corroborated in the calibrated window."""

    kind: str
    value: str
    ulog_ns: int
    gazebo_ns: int
    delta_ns: int
    label: str = "evidence"


@dataclass(frozen=True)
class CandidateRule:
    """A preregistered, falsifiable mechanism the reducer may rank.

    Ranking is derived only from corroborated evidence kinds; ``prediction``
    and ``falsifier`` must describe the next run rather than a causal claim
    about this one.
    """

    name: str
    evidence_kinds: frozenset[str]
    prediction: str
    falsifier: str


@dataclass(frozen=True)
class RankedCandidate:
    name: str
    score: int
    evidence_kinds: tuple[str, ...]
    prediction: str
    falsifier: str
    label: str = "inference"


@dataclass(frozen=True)
class Reduction:
    decision: Decision
    first_divergence_ns: int | None
    reason: str
    early_stop_source: str | None = None
    early_stop_ns: int | None = None
    evidence: tuple[EvidenceItem, ...] = ()
    ranked_candidates: tuple[RankedCandidate, ...] = ()
    highest_prediction: str | None = None
    causal_claim: str | None = None


_STOP_TOKENS = frozenset({"stop", "crash", "failsafe", "abort", "roll_limit", "attitude_anomaly"})
_CRASH_TOKENS = frozenset({"crash", "failsafe", "roll_limit", "attitude_anomaly"})


def calibrate_clocks(
    anchors: Iterable[ClockAnchor], *, max_residual_ns: int, association_window_ns: int
) -> ClockCalibration:
    """Fit the required same-message PX4-HRT-to-Gazebo mapping or fail closed."""
    points = tuple(anchors)
    if len(points) < 3:
        raise ContractViolation("clock calibration requires at least three same-message anchors")
    if max_residual_ns < 0 or association_window_ns <= 0:
        raise ContractViolation("clock calibration thresholds must be non-negative and non-zero")
    run_ids = {point.run_id for point in points if point.run_id}
    if len(run_ids) > 1:
        raise ContractViolation("clock anchors must belong to one run")
    if any(
        b.px4_hrt_us <= a.px4_hrt_us or b.receive_sequence <= a.receive_sequence
        for a, b in zip(points, points[1:])
    ):
        raise ContractViolation("clock anchors must have increasing PX4 time and receive sequence")
    mean_x = sum(point.px4_hrt_us for point in points) / len(points)
    mean_y = sum(point.gazebo_sim_ns for point in points) / len(points)
    variance = sum((point.px4_hrt_us - mean_x) ** 2 for point in points)
    if variance == 0:
        raise ContractViolation("clock anchors cannot have zero PX4 time variance")
    slope = sum((point.px4_hrt_us - mean_x) * (point.gazebo_sim_ns - mean_y) for point in points) / variance
    intercept = mean_y - slope * mean_x
    residual = max(abs((slope * point.px4_hrt_us + intercept) - point.gazebo_sim_ns) for point in points)
    if slope <= 0 or residual > max_residual_ns:
        raise ContractViolation("clock calibration residual exceeds the frozen threshold")
    return ClockCalibration(slope, intercept, residual, association_window_ns, next(iter(run_ids), ""))


def _is_source(event: TimedEvent, expected: str) -> bool:
    return event.source.strip().lower() in {expected, expected.replace("ulog", "px4")}


def _event_time_ns(event: TimedEvent, calibration: ClockCalibration, source: str) -> int:
    if source == "ulog":
        hrt_us = event.px4_hrt_us if event.px4_hrt_us is not None else event.monotonic_ns // 1_000
        return round(calibration.gazebo_ns(hrt_us))
    return event.monotonic_ns


def _is_stop(event: TimedEvent) -> bool:
    text = f"{event.kind} {event.value}".lower()
    return any(token in text for token in _STOP_TOKENS)


def _is_crash(event: EvidenceItem) -> bool:
    text = f"{event.kind} {event.value}".lower()
    return any(token in text for token in _CRASH_TOKENS)


def _pair_events(
    ulog: Sequence[TimedEvent], gazebo: Sequence[TimedEvent], calibration: ClockCalibration
) -> tuple[tuple[EvidenceItem, ...], str | None]:
    unmatched = list(gazebo)
    evidence: list[EvidenceItem] = []
    for event in sorted(ulog, key=lambda item: _event_time_ns(item, calibration, "ulog")):
        ulog_ns = _event_time_ns(event, calibration, "ulog")
        options = [
            candidate
            for candidate in unmatched
            if candidate.kind == event.kind
            and candidate.value == event.value
            and abs(candidate.monotonic_ns - ulog_ns) <= calibration.association_window_ns
        ]
        if not options:
            return (), f"unmatched ULog event {event.kind!r}/{event.value!r}"
        match = min(options, key=lambda item: abs(item.monotonic_ns - ulog_ns))
        unmatched.remove(match)
        evidence.append(
            EvidenceItem(event.kind, event.value, ulog_ns, match.monotonic_ns, abs(match.monotonic_ns - ulog_ns))
        )
    if unmatched:
        event = unmatched[0]
        return (), f"unmatched Gazebo event {event.kind!r}/{event.value!r}"
    return tuple(sorted(evidence, key=lambda item: min(item.ulog_ns, item.gazebo_ns))), None


def _rank_candidates(evidence: Sequence[EvidenceItem], rules: Iterable[CandidateRule]) -> tuple[RankedCandidate, ...]:
    ranked: list[RankedCandidate] = []
    for rule in rules:
        if not rule.name or not rule.evidence_kinds or not rule.prediction or not rule.falsifier:
            raise ContractViolation("candidate rules require name, evidence kinds, prediction, and falsifier")
        matched_kinds = tuple(sorted({item.kind for item in evidence if item.kind in rule.evidence_kinds}))
        if matched_kinds:
            ranked.append(
                RankedCandidate(
                    rule.name,
                    sum(item.kind in rule.evidence_kinds for item in evidence),
                    matched_kinds,
                    rule.prediction,
                    rule.falsifier,
                )
            )
    return tuple(sorted(ranked, key=lambda item: (-item.score, item.name)))


def reduce_events(
    ulog: Iterable[TimedEvent],
    gazebo: Iterable[TimedEvent],
    *,
    calibration: ClockCalibration | None = None,
    candidate_rules: Iterable[CandidateRule] = (),
) -> Reduction:
    """Reduce one run only; missing, uncalibrated, or conflicting traces fail closed.

    A caller may use ``early_stop_source`` immediately even when the returned
    decision is insufficient evidence.  ``causal_claim`` is emitted only for a
    crash/failsafe observation paired by both sources inside the same calibrated
    association window.
    """
    left, right = tuple(ulog), tuple(gazebo)
    stop_events = [event for event in (*left, *right) if _is_stop(event)]
    def stop_time(event: TimedEvent) -> int:
        if calibration is not None and _is_source(event, "ulog"):
            return _event_time_ns(event, calibration, "ulog")
        return event.monotonic_ns

    stop = min(stop_events, key=stop_time, default=None)
    stop_source = stop.source if stop else None
    stop_ns = stop_time(stop) if stop else None
    if not left or not right:
        return Reduction(
            Decision.INSUFFICIENT_EVIDENCE,
            None,
            "both ULog and Gazebo evidence are mandatory",
            stop_source,
            stop_ns,
        )
    if calibration is None:
        return Reduction(
            Decision.INSUFFICIENT_EVIDENCE,
            None,
            "same-run calibrated clock mapping is mandatory",
            stop_source,
            stop_ns,
        )
    run_ids = {event.run_id for event in (*left, *right) if event.run_id}
    if len(run_ids) > 1 or (calibration.run_id and run_ids and run_ids != {calibration.run_id}):
        return Reduction(
            Decision.INSUFFICIENT_EVIDENCE,
            None,
            "events and calibration must belong to one run",
            stop_source,
            stop_ns,
        )
    if any(not _is_source(event, "ulog") for event in left) or any(not _is_source(event, "gazebo") for event in right):
        return Reduction(
            Decision.INSUFFICIENT_EVIDENCE,
            None,
            "events are assigned to the wrong evidence source",
            stop_source,
            stop_ns,
        )
    evidence, conflict = _pair_events(left, right, calibration)
    if conflict:
        return Reduction(Decision.INSUFFICIENT_EVIDENCE, None, conflict, stop_source, stop_ns)
    ranked = _rank_candidates(evidence, candidate_rules)
    if not ranked:
        return Reduction(
            Decision.INSUFFICIENT_EVIDENCE,
            evidence[0].ulog_ns,
            "no evidence-ranked falsifiable candidate",
            stop_source,
            stop_ns,
            evidence,
        )
    if len(ranked) > 1 and ranked[0].score == ranked[1].score:
        return Reduction(
            Decision.INSUFFICIENT_EVIDENCE,
            evidence[0].ulog_ns,
            "candidate ranking is tied without discrimination",
            stop_source,
            stop_ns,
            evidence,
            ranked,
        )
    crash = next((item for item in evidence if _is_crash(item)), None)
    claim = f"dual-source corroborated {crash.kind}" if crash else None
    first_divergence = next(
        item.ulog_ns for item in evidence if item.kind in ranked[0].evidence_kinds
    )
    return Reduction(Decision.PASS, first_divergence, "calibrated dual-source reduction complete", stop_source, stop_ns, evidence, ranked, ranked[0].prediction, claim)

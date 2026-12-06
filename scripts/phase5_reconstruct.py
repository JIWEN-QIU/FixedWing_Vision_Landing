#!/usr/bin/env python3
"""Phase 5 landing-heading: reconstruct a flight from its telemetry, or refuse to.

The Phase 5 topics are logged so that the transformed geometry, the changes of wheel authority, the
loss and recovery of visual evidence, and the disarm decision can be read back after the fact rather
than argued about. This tool does that reading, and it is written so that the interesting outcome is
a refusal rather than a guess.

Three things it will not do:

  * It will not reconstruct from a partial log. A log that is missing a topic the reconstruction
    depends on, or that carries a protocol version this tool does not know, is refused with the
    reason named. A reconstruction from a subset of the telemetry is a story about a flight nobody
    can check, and the failure mode it produces -- a rollout that looks like it never released the
    wheel, because the topic that would have said it released is simply absent -- is the one an
    operator is least able to notice.

  * It will not paper over a discontinuity. A timestamp that goes backwards, a `cycle_sequence`
    that repeats or regresses, or an armed session that changes underneath the rollout is refused
    rather than sorted into an order that makes it look continuous. Those are exactly the shapes a
    spliced or truncated log produces, and a reconstruction that silently reorders them is worse
    than no reconstruction.

  * It will not treat the operator status as authoritative. When an operator-side capture is given,
    it is used as a *second* witness: the two are held against each other and a disagreement is a
    refusal. The log is the record of what PX4 did; the operator stream is the record of what was
    shown, and the point of having both is that they can be caught disagreeing.

The reconstruction itself is a set of transitions rather than a set of samples, because every claim
the Phase 5 work has to support -- which target was flown, who owned the wheel, why the rollout fell
back, what the aircraft disarmed on -- is a claim about a change, and a change is not visible in a
level.

Usage:
    python3 scripts/phase5_reconstruct.py ULOG [--operator-jsonl FILE] [--json OUT]

Exit status is 0 when the reconstruction is complete, 1 when it was refused or the input could not
be read. A refusal is a result, not a crash: it is printed as JSON with `"reconstructed": false`
and the refusal codes, so a caller can tell "this log cannot answer the question" from "this tool
broke".
"""

from __future__ import annotations

import argparse
import json
import sys
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Dict, Iterable, List, Mapping, Optional, Sequence

# The protocol versions this tool knows how to read, per topic. A topic whose logged version is not
# the one named here is refused rather than read optimistically: the fields this tool indexes by name
# are the fields the version defines, and a version it has not been taught is a version whose field
# set it is guessing at. `phase5_landing_target` is version 2 because it has already been extended
# once; the others are still 1.
EXPECTED_PROTOCOL: Dict[str, int] = {
    "phase5_landing_target": 2,
    "phase5_landing_evidence_status": 1,
    "phase5_rollout_status": 1,
    "phase5_disarm_decision": 1,
}

# The topics without which there is no reconstruction to make. `phase5_rollout_status` carries the
# per-cycle arbitration and is the one topic this tool cannot do without; `phase5_disarm_decision`
# is required as well because the disarm is the end the whole rollout is judged by, and a log that
# stops before it cannot say whether the aircraft stopped or was still rolling.
REQUIRED_TOPICS = ("phase5_rollout_status", "phase5_disarm_decision", "phase5_landing_target")

# Geometry is required: without its targets no complete flight can be reconstructed.
# Optional topics. Their absence is recorded in `integrity.absent_optional` rather than refused,
# because each of them broadens the reconstruction rather than grounding it -- but the field is
# reported so a reader can see which parts of the answer are missing instead of assuming they were
# silent.
OPTIONAL_TOPICS = ("phase5_landing_fault", "phase5_landing_evidence_status")

REFUSAL_NO_LOG = "no_log"
REFUSAL_MISSING_TOPIC = "missing_topic"
REFUSAL_UNKNOWN_PROTOCOL = "unknown_protocol"
REFUSAL_NON_MONOTONE_TIMESTAMP = "non_monotone_timestamp"
REFUSAL_SEQUENCE_REGRESSION = "sequence_regression"
REFUSAL_SESSION_CHANGE = "session_change"
REFUSAL_DISARM_UNACCOUNTED = "disarm_unaccounted"
REFUSAL_OPERATOR_DISAGREEMENT = "operator_disagreement"

OWNER_TOKENS = {0: "native", 1: "vision", 2: "neutral_reset"}
VISION_QUALITY_TOKENS = {0: "none", 1: "live", 2: "expired", 3: "refused"}


class LogUnreadable(Exception):
    """The input could not be read at all. Not a refusal: there is nothing to refuse about."""


@dataclass
class Refusal:
    code: str
    detail: str

    def as_dict(self) -> Dict[str, str]:
        return {"code": self.code, "detail": self.detail}


@dataclass
class Transition:
    """One change, with the sample that shows it and the sample before it."""

    timestamp: int
    field: str
    before: Any
    after: Any
    sequence: Optional[int] = None

    def as_dict(self) -> Dict[str, Any]:
        return asdict(self)


# ------------------------------------------------------------------------------------------------
# Pure reconstruction. Takes topic -> list-of-record-dicts, so every rule below is exercised by the
# unit tests without a ULog, and so a caller holding telemetry from somewhere else can still use it.
# ------------------------------------------------------------------------------------------------


@dataclass
class Reconstruction:
    reconstructed: bool = False
    refusals: List[Refusal] = field(default_factory=list)
    absent_optional: List[str] = field(default_factory=list)
    protocol_versions: Dict[str, int] = field(default_factory=dict)
    identity: Dict[str, Any] = field(default_factory=dict)
    geometry: Dict[str, Any] = field(default_factory=dict)
    ownership: List[Dict[str, Any]] = field(default_factory=list)
    evidence: List[Dict[str, Any]] = field(default_factory=list)
    stop: Dict[str, Any] = field(default_factory=dict)
    disarm: Dict[str, Any] = field(default_factory=dict)
    counts: Dict[str, int] = field(default_factory=dict)

    def as_dict(self) -> Dict[str, Any]:
        out = asdict(self)
        out["refusals"] = [r.as_dict() for r in self.refusals]
        return out


def _records(datasets: Mapping[str, Sequence[Mapping[str, Any]]], topic: str) -> List[Dict[str, Any]]:
    return [dict(row) for row in datasets.get(topic, ())]


def _field(record: Mapping[str, Any], name: str, default: Any = None) -> Any:
    value = record.get(name, default)
    if value is None:
        return default
    # pyulog hands back numpy scalars and fixed-width byte strings; normalise both so the report is
    # plain JSON and so comparisons between a log record and a capture cannot fail on the wrapper.
    if isinstance(value, bytes):
        return value.split(b"\x00", 1)[0].decode("utf-8", "replace")
    if isinstance(value, str):
        return value.split("\x00", 1)[0]
    if hasattr(value, "item"):
        try:
            return value.item()
        except (ValueError, TypeError):
            return value
    return value


def _as_int(value: Any) -> Optional[int]:
    if value is None:
        return None
    try:
        return int(value)
    except (TypeError, ValueError):
        return None


def _as_float(value: Any) -> Optional[float]:
    if value is None:
        return None
    try:
        out = float(value)
    except (TypeError, ValueError):
        return None
    if out != out:  # NaN
        return None
    return out


def _tokens(record: Mapping[str, Any], value_field: str, token_field: str,
            table: Mapping[int, str]) -> Optional[str]:
    token = _field(record, token_field)
    if token:
        return str(token)
    code = _as_int(_field(record, value_field))
    return table.get(code) if code is not None else None


def _check_protocols(result: Reconstruction, datasets: Mapping[str, Sequence[Mapping[str, Any]]]) -> None:
    for topic, expected in EXPECTED_PROTOCOL.items():
        rows = _records(datasets, topic)
        if not rows:
            continue
        seen = sorted({_as_int(_field(row, "protocol_version")) for row in rows})
        seen = [v for v in seen if v is not None]
        if not seen:
            result.refusals.append(Refusal(
                REFUSAL_UNKNOWN_PROTOCOL,
                f"{topic} carries no readable protocol_version (saw {seen!r})"))
            continue
        result.protocol_versions[topic] = seen[0] if len(seen) == 1 else -1
        for version in seen:
            if version != expected:
                result.refusals.append(Refusal(
                    REFUSAL_UNKNOWN_PROTOCOL,
                    f"{topic} logged protocol_version {version}; this tool reads {expected}"))
        if len(seen) > 1:
            result.refusals.append(Refusal(
                REFUSAL_UNKNOWN_PROTOCOL,
                f"{topic} carries more than one protocol_version in one log: {seen}"))


def _check_required(result: Reconstruction, datasets: Mapping[str, Sequence[Mapping[str, Any]]]) -> None:
    for topic in REQUIRED_TOPICS:
        if not _records(datasets, topic):
            result.refusals.append(Refusal(
                REFUSAL_MISSING_TOPIC,
                f"{topic} is absent from the log, so the reconstruction would be a story about a "
                f"flight with no record of it"))
    result.absent_optional.extend(t for t in OPTIONAL_TOPICS if not _records(datasets, t))


def _check_monotone(result: Reconstruction, rows: Sequence[Mapping[str, Any]], topic: str) -> None:
    previous: Optional[int] = None
    for index, row in enumerate(rows):
        stamp = _as_int(_field(row, "timestamp"))
        if stamp is None:
            result.refusals.append(Refusal(
                REFUSAL_NON_MONOTONE_TIMESTAMP, f"{topic} sample {index} carries no usable timestamp"))
            return
        if previous is not None and stamp < previous:
            result.refusals.append(Refusal(
                REFUSAL_NON_MONOTONE_TIMESTAMP,
                f"{topic} timestamp went backwards at sample {index}: {previous} -> {stamp}"))
            return
        previous = stamp


def _check_cycle_sequence(result: Reconstruction, rows: Sequence[Mapping[str, Any]]) -> None:
    """`cycle_sequence` is what makes a repeated cycle distinguishable from a refreshed one.

    A latest-value topic hands back the previous sample when there is no new one, so a reader that
    counted samples would over-count a slow publisher and under-count a fast one. The sequence is
    published for exactly that reason, and a sequence that repeats or goes backwards means the log
    is not a single ordered run of one publisher -- which is a refusal, not something to sort out.
    """
    seen: Optional[int] = None
    previous_timestamp: Optional[int] = None
    for index, row in enumerate(rows):
        sequence = _as_int(_field(row, "cycle_sequence"))
        stamp = _as_int(_field(row, "timestamp"))
        if sequence is None:
            result.refusals.append(Refusal(
                REFUSAL_SEQUENCE_REGRESSION,
                f"phase5_rollout_status sample {index} carries no cycle_sequence"))
            return
        if seen is not None and sequence <= seen:
            result.refusals.append(Refusal(
                REFUSAL_SEQUENCE_REGRESSION,
                f"cycle_sequence did not advance at sample {index}: {seen} -> {sequence} "
                f"(timestamps {previous_timestamp} -> {stamp})"))
            return
        seen = sequence
        previous_timestamp = stamp


def _check_session(result: Reconstruction,
                   datasets: Mapping[str, Sequence[Mapping[str, Any]]]) -> Optional[int]:
    """Bind all telemetry streams to one flight and boot, never just the rollout.

    Empty identities before admission or after release are not another flight. Active claims must
    name a complete identity, however; a foreign nonzero identity is refused even on an inactive
    sample, rather than combined with the selected flight's geometry or disarm.
    """
    selected = None
    for topic in EXPECTED_PROTOCOL:
        for index, row in enumerate(_records(datasets, topic)):
            session = _as_int(_field(row, "armed_session_id"))
            boot = _as_int(_field(row, "px4_boot_nonce"))
            if topic == "phase5_landing_evidence_status":
                # This topic describes refused foreign evidence as well as accepted evidence;
                # it is diagnostic, not one of the reconstruction's authoritative witnesses.
                continue
            active = {
                "phase5_rollout_status": ("session_active", "authoritative", "disarm_ready"),
                "phase5_disarm_decision": ("accepted", "suppress_landing_disarm",
                                         "disarm_authorized"),
                "phase5_landing_target": ("locked",),
            }.get(topic, ())
            claims_flight = any(bool(row.get(name)) for name in active)
            if topic == "phase5_disarm_decision":
                claims_flight |= (bool(_field(row, "disarm_executed"))
                                  and _as_int(_field(row, "disarm_transition")) == 1)
            if session is None or boot is None or session < 0 or boot < 0:
                result.refusals.append(Refusal(
                    REFUSAL_SESSION_CHANGE,
                    f"{topic} sample {index} has no readable flight/boot identity"))
                continue
            if session == 0:
                if claims_flight:
                    result.refusals.append(Refusal(
                        REFUSAL_SESSION_CHANGE,
                        f"{topic} sample {index} claims an active flight with an empty session"))
                continue
            if boot == 0:
                result.refusals.append(Refusal(
                    REFUSAL_SESSION_CHANGE,
                    f"{topic} sample {index} names session {session} without a boot identity"))
                continue
            identity = (session, boot)
            if selected is None:
                selected = identity
            elif identity != selected:
                result.refusals.append(Refusal(
                    REFUSAL_SESSION_CHANGE,
                    f"{topic} sample {index} names flight/boot {identity}, expected {selected}"))
    if selected is None:
        result.refusals.append(Refusal(
            REFUSAL_SESSION_CHANGE, "no complete flight/boot identity is recorded"))
    return selected[0] if selected else None


def _transitions(rows: Sequence[Mapping[str, Any]],
                 fields: Sequence[str]) -> List[tuple]:
    """Every change of `fields`, each paired with the sample that shows it.

    The sample is carried rather than looked up again by timestamp: two samples in one log can
    legitimately share a stamp, and re-finding "the row for this transition" by that stamp is how a
    reconstruction ends up describing a cycle it never saw.
    """
    out: List[tuple] = []
    previous: Optional[Mapping[str, Any]] = None
    for row in rows:
        if previous is not None:
            for name in fields:
                before = _field(previous, name)
                after = _field(row, name)
                if before != after:
                    out.append((Transition(
                        timestamp=_as_int(_field(row, "timestamp")) or 0,
                        field=name,
                        before=before,
                        after=after,
                        sequence=_as_int(_field(row, "cycle_sequence")),
                    ), row))
        previous = row
    return out


def _reconstruct_geometry(targets: Sequence[Mapping[str, Any]]) -> Dict[str, Any]:
    """The uploaded targets and the effective ones, kept apart.

    The whole reason the effective targets are derived rather than read is that PX4 moves them; the
    whole reason an operator needs both is that "the aircraft is flying a target nobody uploaded" is
    only visible when the two are side by side. So they are reported side by side, per revision, and
    the `loiter_moved`/`land_moved` flags the navigator already computes are carried rather than
    recomputed here.
    """
    revisions: List[Dict[str, Any]] = []
    previous: Optional[Mapping[str, Any]] = None
    for row in targets:
        key = tuple(_as_float(_field(row, name)) for name in (
            "uploaded_loiter_latitude_deg", "uploaded_loiter_longitude_deg",
            "uploaded_land_latitude_deg", "uploaded_land_longitude_deg",
            "effective_loiter_latitude_deg", "effective_loiter_longitude_deg",
            "effective_tangent_latitude_deg", "effective_tangent_longitude_deg",
            "effective_land_latitude_deg", "effective_land_longitude_deg"))
        if previous is not None and key == previous:
            continue
        previous = key
        revisions.append({
            "timestamp": _as_int(_field(row, "timestamp")),
            "valid": bool(_field(row, "valid")),
            "reason": _as_int(_field(row, "reason")),
            "reason_token": _field(row, "reason_token") or None,
            "mission_id": _as_int(_field(row, "mission_id")),
            "loiter_index": _as_int(_field(row, "loiter_index")),
            "land_index": _as_int(_field(row, "land_index")),
            "uploaded": {
                "loiter": [_as_float(_field(row, "uploaded_loiter_latitude_deg")),
                           _as_float(_field(row, "uploaded_loiter_longitude_deg"))],
                "land": [_as_float(_field(row, "uploaded_land_latitude_deg")),
                         _as_float(_field(row, "uploaded_land_longitude_deg"))],
                "tangent": None,  # no uploaded counterpart exists; never filled from the effective one
            },
            "effective": {
                "loiter": [_as_float(_field(row, "effective_loiter_latitude_deg")),
                           _as_float(_field(row, "effective_loiter_longitude_deg"))],
                "tangent": [_as_float(_field(row, "effective_tangent_latitude_deg")),
                            _as_float(_field(row, "effective_tangent_longitude_deg"))],
                "land": [_as_float(_field(row, "effective_land_latitude_deg")),
                         _as_float(_field(row, "effective_land_longitude_deg"))],
            },
            "loiter_moved": bool(_field(row, "loiter_moved")),
            "land_moved": bool(_field(row, "land_moved")),
            "approach_bearing_deg": _as_float(_field(row, "approach_bearing_deg")),
            "runway_heading_error_deg": _as_float(_field(row, "runway_heading_error_deg")),
            "rollout_available_m": _as_float(_field(row, "rollout_available_m")),
        })
    return {"revisions": revisions, "revision_count": len(revisions)}


def _reconstruct_ownership(rollout: Sequence[Mapping[str, Any]]) -> List[Dict[str, Any]]:
    """Who owned the wheel, cycle by cycle, as changes rather than as a level.

    `authoritative` is carried next to `owner` because the two are not the same claim: the arbiter
    owns the *content* of the wheel only while PX4 reports landed, so a cycle can name a vision
    owner and still not have put a vision frame on the topic.
    """
    out: List[Dict[str, Any]] = []
    for change, row in _transitions(rollout, ("owner", "authoritative", "reason", "frame_purpose")):
        out.append({
            "timestamp": change.timestamp,
            "cycle_sequence": change.sequence,
            "field": change.field,
            "before": (OWNER_TOKENS.get(change.before, change.before)
                       if change.field == "owner" else change.before),
            "after": (OWNER_TOKENS.get(change.after, change.after)
                      if change.field == "owner" else change.after),
            "reason_token": _field(row, "reason_token") or None,
            "wheel_neutral": bool(_field(row, "wheel_neutral")),
            "neutral_reset_issued": bool(_field(row, "neutral_reset_issued")),
        })
    return out


def _reconstruct_evidence(rollout: Sequence[Mapping[str, Any]]) -> List[Dict[str, Any]]:
    """The visual sample's admission quality, and the size of the gap once it is gone.

    The age is reported with each change because "the evidence was refused" and "the evidence was
    accepted eight seconds ago and the rollout is still holding the wheel" are different things to
    go and look at, and only the age tells them apart.
    """
    out: List[Dict[str, Any]] = []
    for change, row in _transitions(rollout, ("vision_quality",)):
        out.append({
            "timestamp": change.timestamp,
            "cycle_sequence": change.sequence,
            "before": VISION_QUALITY_TOKENS.get(change.before, change.before),
            "after": VISION_QUALITY_TOKENS.get(change.after, change.after),
            "vision_sample_us": _as_int(_field(row, "vision_sample_us")),
            "vision_sample_age_us": _as_int(_field(row, "vision_sample_age_us")),
            "reason_token": _field(row, "reason_token") or None,
            "evidence_fresh": bool(_field(row, "evidence_fresh")),
            "evidence_valid": bool(_field(row, "evidence_valid")),
            "evidence_session_matches": bool(_field(row, "evidence_session_matches")),
        })
    return out


def _reconstruct_stop(rollout: Sequence[Mapping[str, Any]]) -> Dict[str, Any]:
    """The stop criterion: the dwell, the speed it was measured on, and the landing edges."""
    def edges(name: str) -> List[int]:
        out: List[int] = []
        previous = False
        for row in rollout:
            value = bool(_field(row, name))
            if value and not previous:
                out.append(_as_int(_field(row, "timestamp")) or 0)
            previous = value
        return out

    last = rollout[-1] if rollout else {}
    dwell_bound = max((_as_int(_field(row, "stop_dwell_bound_us")) or 0) for row in rollout) if rollout else 0
    return {
        "dwell_bound_us": dwell_bound,
        "dwell_elapsed_max_us": max((_as_int(_field(row, "stop_dwell_elapsed_us")) or 0)
                                    for row in rollout) if rollout else 0,
        "disarm_ready_edges": edges("disarm_ready"),
        "defer_disarm_edges": edges("defer_disarm"),
        "stop_evidence_alarm_edges": edges("stop_evidence_alarm"),
        "landed_edges": edges("landed"),
        "landed_transitions_counted": _as_int(_field(last, "landed_transitions")),
        "landed_transition_us": _as_int(_field(last, "landed_transition_us")),
        "speed_invalid_cycles": sum(1 for row in rollout if not bool(_field(row, "speed_valid"))),
        "final": {
            "landed": bool(_field(last, "landed")),
            "speed_valid": bool(_field(last, "speed_valid")),
            "ground_speed_m_s": _as_float(_field(last, "ground_speed_m_s")),
            "speed_age_us": _as_int(_field(last, "speed_age_us")),
            "stop_dwell_elapsed_us": _as_int(_field(last, "stop_dwell_elapsed_us")),
            "disarm_ready": bool(_field(last, "disarm_ready")),
            "defer_disarm": bool(_field(last, "defer_disarm")),
            "cleanup_fault": bool(_field(last, "cleanup_fault")),
            "cleanup_suspended": bool(_field(last, "cleanup_suspended")),
        },
    }


def _reconstruct_disarm(result: Reconstruction,
                        rollout: Sequence[Mapping[str, Any]],
                        decisions: Sequence[Mapping[str, Any]]) -> Dict[str, Any]:
    """What Commander held, what it approved, and what the aircraft actually disarmed on.

    The three are reported separately because they are three different claims, and the one that must
    never be inferred from another is the last: `disarm_ready` is a request, `disarm_authorized` is
    Commander's re-validation of it, and `disarm_executed` is the act. A log where the third never
    became true while the first did is a rollout that asked to stop and an aircraft that did not,
    which is precisely the state this tool exists to name rather than to average away.
    """
    authorized_edges = [t for t, _ in _transitions(decisions, ("disarm_authorized",)) if t.after]
    # `any`, not an edge: the authorization and the disarm it authorizes can land on the same cycle,
    # and a log that begins mid-session has no earlier sample for an edge to be detected against.
    authorized_ever = any(bool(_field(row, "disarm_authorized")) for row in decisions)
    executed = [row for row in decisions if bool(_field(row, "disarm_executed"))]
    rollout_asked = any(bool(_field(row, "disarm_ready")) for row in rollout)

    # A disarm attributed to the Phase 5 stop, in a log that never authorized one. Either the
    # authorization is missing from the telemetry or the attribution is wrong, and the whole point of
    # `disarm_transition` is to keep a Phase 5 stop-verified disarm apart from an ordinary landing
    # disarm -- so a log that claims the first without the second is refused rather than reported as
    # a Phase 5 stop.
    if not authorized_ever and any(_as_int(_field(row, "disarm_transition")) == 1 for row in executed):
        result.refusals.append(Refusal(
            REFUSAL_DISARM_UNACCOUNTED,
            "a Phase 5 stop-verified disarm is recorded but no decision in the log ever authorized "
            "one, so the transition attribution cannot be checked against its own approval"))

    executed_rows = []
    for row in executed[:1]:  # the latch is set once per session; later copies repeat it
        executed_rows.append({
            "timestamp": _as_int(_field(row, "disarm_timestamp")),
            "reported_at": _as_int(_field(row, "timestamp")),
            "reason": _as_int(_field(row, "disarm_reason")),
            "reason_token": _field(row, "disarm_reason_token") or None,
            "transition": _as_int(_field(row, "disarm_transition")),
            "is_phase5_stop": _as_int(_field(row, "disarm_transition")) == 1,
        })

    last = decisions[-1] if decisions else {}
    return {
        "authorized_edges": [{"timestamp": t.timestamp} for t in authorized_edges],
        "executed": executed_rows,
        "executed_ever": bool(executed),
        "requested_by_rollout": rollout_asked,
        "suppression_cycles": sum(1 for row in decisions
                                  if bool(_field(row, "suppress_landing_disarm"))),
        "refused_cycles": sum(1 for row in decisions if bool(_field(row, "transaction_refused"))),
        "final": {
            "state": _as_int(_field(last, "state")),
            "state_token": _field(last, "state_token") or None,
            "clear_reason": _as_int(_field(last, "clear_reason")),
            "clear_reason_token": _field(last, "clear_reason_token") or None,
            "accepted": bool(_field(last, "accepted")),
            "alarm": bool(_field(last, "alarm")),
            "transaction_id": _as_int(_field(last, "transaction_id")),
            "armed_generation": _as_int(_field(last, "armed_generation")),
        },
    }


def _cross_check_operator(result: Reconstruction,
                          operator: Mapping[str, Any],
                          datasets: Mapping[str, Sequence[Mapping[str, Any]]]) -> None:
    """Hold the operator capture against the log, and refuse if they disagree.

    The operator stream is what was shown during the flight and the log is what PX4 did. Checking
    one against the other is the only way either can be caught lying, and the check is deliberately
    narrow: it compares the *last* sample of each operator message with the last log sample of the
    topic it projects, on the fields both carry. A disagreement means the wire and the log are not
    the same story, which is a refusal rather than a preference for one of them.
    """
    if not operator:
        return
    origin = operator.get("PHASE5_OPERATOR_ORIGIN")
    if origin is not None:
        for name in ("armed_session_id", "px4_boot_nonce"):
            expected = result.identity.get(name)
            shown = _as_int(origin.get(name)) if isinstance(origin, Mapping) else None
            if shown is None or shown != expected:
                result.refusals.append(Refusal(
                    REFUSAL_OPERATOR_DISAGREEMENT,
                    f"PHASE5_OPERATOR_ORIGIN.{name} shows {shown!r}, expected {expected!r}"))
    for message, topic, fields in (
        ("PHASE5_OPERATOR_ROLLOUT", "phase5_rollout_status",
         ("armed_session_id", "px4_boot_nonce", "owner", "reason", "authoritative", "landed", "speed_valid", "disarm_ready",
          "defer_disarm", "reset_pending", "neutral_reset_issued")),
        ("PHASE5_OPERATOR_DISARM", "phase5_disarm_decision",
         ("armed_session_id", "px4_boot_nonce", "state", "clear_reason", "accepted", "disarm_executed", "disarm_reason",
          "disarm_transition")),
        ("PHASE5_OPERATOR_GEOMETRY", "phase5_landing_target",
         ("armed_session_id", "px4_boot_nonce", "mission_id")),
    ):
        capture = operator.get(message)
        rows = _records(datasets, topic)
        if not capture or not rows:
            continue
        last = rows[-1]
        for name in fields:
            if name not in capture:
                continue
            logged = _field(last, name)
            if isinstance(logged, bool):
                logged = int(logged)
            elif logged is not None:
                try:
                    logged = int(logged)
                except (TypeError, ValueError):
                    pass
            shown = capture[name]
            if isinstance(shown, bool):
                shown = int(shown)
            if logged != shown:
                result.refusals.append(Refusal(
                    REFUSAL_OPERATOR_DISAGREEMENT,
                    f"{message}.{name} shows {shown!r} while the log's last {topic} sample says "
                    f"{logged!r}; the operator stream and the record are not the same flight"))


def reconstruct(datasets: Mapping[str, Sequence[Mapping[str, Any]]],
                operator: Optional[Mapping[str, Any]] = None) -> Reconstruction:
    """Reconstruct one flight from its telemetry, refusing anything it cannot vouch for."""
    result = Reconstruction()

    _check_protocols(result, datasets)
    _check_required(result, datasets)

    rollout = _records(datasets, "phase5_rollout_status")
    decisions = _records(datasets, "phase5_disarm_decision")
    targets = _records(datasets, "phase5_landing_target")
    faults = _records(datasets, "phase5_landing_fault")

    if rollout:
        _check_monotone(result, rollout, "phase5_rollout_status")
        _check_cycle_sequence(result, rollout)
    if decisions:
        _check_monotone(result, decisions, "phase5_disarm_decision")
    if targets:
        _check_monotone(result, targets, "phase5_landing_target")

    session = _check_session(result, datasets)

    result.counts = {
        "phase5_rollout_status": len(rollout),
        "phase5_disarm_decision": len(decisions),
        "phase5_landing_target": len(targets),
        "phase5_landing_fault": len(faults),
        "phase5_landing_evidence_status": len(_records(datasets, "phase5_landing_evidence_status")),
    }

    if result.refusals:
        # Nothing below is reported on a refused log. Half a reconstruction is more dangerous than
        # none: a reader who is handed the ownership transitions of a log whose sequence regressed
        # has no way to know which of them were counted twice.
        result.reconstructed = False
        return result

    result.reconstructed = True
    result.identity = {
        "armed_session_id": session,
        "px4_boot_nonce": _as_int(_field(rollout[0], "px4_boot_nonce")) if rollout else None,
        "first_timestamp": _as_int(_field(rollout[0], "timestamp")) if rollout else None,
        "last_timestamp": _as_int(_field(rollout[-1], "timestamp")) if rollout else None,
        "cycles": len(rollout),
    }
    result.geometry = _reconstruct_geometry(targets)
    result.ownership = _reconstruct_ownership(rollout)
    result.evidence = _reconstruct_evidence(rollout)
    result.stop = _reconstruct_stop(rollout)
    result.disarm = _reconstruct_disarm(result, rollout, decisions)

    if operator:
        _cross_check_operator(result, operator, datasets)

    # The two checks after the first pass -- the disarm attribution and the operator cross-check --
    # can refuse too, and they run late because they need the reconstruction to compare against. A
    # refusal is a refusal wherever it is raised, so the same rule applies: the derived sections are
    # withdrawn rather than published alongside it, because a reader handed half a reconstruction
    # has no way to know which half survived the check that failed.
    if result.refusals:
        result.reconstructed = False
        result.geometry = {}
        result.ownership = []
        result.evidence = []
        result.stop = {}
        result.disarm = {}

    return result


# ------------------------------------------------------------------------------------------------
# Loading
# ------------------------------------------------------------------------------------------------


def load_ulog(path: Path) -> Dict[str, List[Dict[str, Any]]]:
    """Read a ULog into topic -> records. Raises `LogUnreadable` when there is nothing to read."""
    if not path.is_file():
        raise LogUnreadable(f"{path} is not a file")
    try:
        from pyulog import ULog
    except ImportError as error:  # pragma: no cover - environment dependent
        raise LogUnreadable(f"pyulog is not available: {error}") from error

    try:
        ulog = ULog(str(path))
    except Exception as error:  # pyulog raises a variety of things on a malformed log
        raise LogUnreadable(f"{path} could not be parsed as a ULog: {error}") from error

    datasets: Dict[str, List[Dict[str, Any]]] = {}
    for dataset in getattr(ulog, "data_list", ()):
        datasets.setdefault(dataset.name, []).extend(
            {name: row[name] for name in row.dtype.names} for row in dataset.data)
    return datasets


def load_operator_capture(path: Path) -> Dict[str, Any]:
    """Read an operator-side capture: a JSON object of message name -> last sample.

    Deliberately a flat, last-sample-per-message shape. The check this feeds is "did the wire show
    what the log says", and the last sample is the one both sides are guaranteed to have.
    """
    if not path.is_file():
        raise LogUnreadable(f"{path} is not a file")
    try:
        payload = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as error:
        raise LogUnreadable(f"{path} could not be read as JSON: {error}") from error
    if not isinstance(payload, dict):
        raise LogUnreadable(f"{path} is not a JSON object of message name -> sample")
    return payload


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("ulog", type=Path, help="the ULog to reconstruct")
    parser.add_argument("--operator-jsonl", type=Path, default=None,
                        help="operator-side capture to cross-check the log against")
    parser.add_argument("--json", type=Path, default=None, help="write the report here as well")
    args = parser.parse_args(argv)

    try:
        datasets = load_ulog(args.ulog)
        operator = load_operator_capture(args.operator_jsonl) if args.operator_jsonl else None
    except LogUnreadable as error:
        report = {"reconstructed": False, "ulog": str(args.ulog),
                  "refusals": [{"code": REFUSAL_NO_LOG, "detail": str(error)}]}
        print(json.dumps(report, indent=2, sort_keys=True))
        return 1

    result = reconstruct(datasets, operator)
    report = result.as_dict()
    report["ulog"] = str(args.ulog)
    if args.operator_jsonl:
        report["operator_jsonl"] = str(args.operator_jsonl)

    if args.json:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(json.dumps(report, indent=2, sort_keys=True) + "\n", encoding="utf-8")

    print(json.dumps(report, indent=2, sort_keys=True))
    return 0 if result.reconstructed else 1


if __name__ == "__main__":
    sys.exit(main())

"""Small, explicit contracts shared by the recovery conductor modules."""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import Mapping


class ContractViolation(ValueError):
    """Raised before an unsafe or unsupported operation can happen."""


class RunState(str, Enum):
    PREFLIGHT = "preflight"
    LEASED = "leased"
    ENDPOINTS_EXCLUSIVE = "endpoints_exclusive"
    STARTING_NATIVE_SITL = "starting_native_sitl"
    EFFECTIVE_CONFIG_VERIFIED = "effective_config_verified"
    CONNECTED = "connected"
    FOREIGN_GCS_CLEAR = "foreign_gcs_clear"
    FIXTURE_UPLOADED = "fixture_uploaded"
    READBACK_VERIFIED = "readback_verified"
    ARM_REQUESTED = "arm_requested"
    ARMED = "armed"
    AUTO_MISSION = "auto_mission"
    OBSERVING = "observing"
    STOP_REQUESTED = "stop_requested"
    HOLD_CONFIRMED = "hold_confirmed"
    HOLD_FAILED = "hold_failed"
    DISARMED = "disarmed"
    DISARM_FAILED = "disarm_failed"
    DISARM_SKIPPED_AIRBORNE = "disarm_skipped_airborne"
    PROCESS_STOPPED = "process_stopped"
    STORAGE_RESTORED = "storage_restored"
    ARCHIVED = "archived"
    ARCHIVED_INCOMPLETE = "archived_incomplete"
    ANALYZED = "analyzed"
    DECISION_RECORDED = "decision_recorded"


class StopReason(str, Enum):
    CONTRACT_VIOLATION = "contract_violation"
    LEASE_UNAVAILABLE = "lease_unavailable"
    EXECUTION_DISABLED = "execution_disabled"
    FIXTURE_INVALID = "fixture_invalid"
    MISSION_IDENTITY_MISMATCH = "mission_identity_mismatch"
    MISSION_GEOMETRY_INVALID = "mission_geometry_invalid"
    FOREIGN_GCS_DETECTED = "foreign_gcs_detected"
    SAFETY_STOP_TIMEOUT = "safety_stop_timeout"
    OBSERVATION_COMPLETE = "observation_complete"
    INSUFFICIENT_EVIDENCE = "insufficient_evidence"


class EvidenceCompleteness(str, Enum):
    COMPLETE = "complete"
    INCOMPLETE = "incomplete"


class Decision(str, Enum):
    PASS = "pass"
    INSUFFICIENT_EVIDENCE = "insufficient_evidence"
    REVERT = "revert"
    RETAIN = "retain"
    ADVANCE = "advance"


@dataclass(frozen=True)
class RunIdentity:
    run_id: str
    run_kind: str
    mission_hash: str
    endpoint_key: str


@dataclass(frozen=True)
class Transition:
    previous: RunState
    current: RunState
    detail: str = ""


_NEXT: Mapping[RunState, frozenset[RunState]] = {
    RunState.PREFLIGHT: frozenset({RunState.LEASED, RunState.ARCHIVED_INCOMPLETE}),
    RunState.LEASED: frozenset({RunState.ENDPOINTS_EXCLUSIVE, RunState.ARCHIVED_INCOMPLETE}),
    RunState.ENDPOINTS_EXCLUSIVE: frozenset({RunState.STARTING_NATIVE_SITL, RunState.ARCHIVED_INCOMPLETE}),
    RunState.STARTING_NATIVE_SITL: frozenset({RunState.EFFECTIVE_CONFIG_VERIFIED, RunState.PROCESS_STOPPED}),
    RunState.EFFECTIVE_CONFIG_VERIFIED: frozenset({RunState.CONNECTED, RunState.STOP_REQUESTED}),
    RunState.CONNECTED: frozenset({RunState.FOREIGN_GCS_CLEAR, RunState.STOP_REQUESTED}),
    RunState.FOREIGN_GCS_CLEAR: frozenset({RunState.FIXTURE_UPLOADED, RunState.STOP_REQUESTED}),
    RunState.FIXTURE_UPLOADED: frozenset({RunState.READBACK_VERIFIED, RunState.STOP_REQUESTED}),
    RunState.READBACK_VERIFIED: frozenset({RunState.ARM_REQUESTED, RunState.STOP_REQUESTED}),
    RunState.ARM_REQUESTED: frozenset({RunState.ARMED, RunState.STOP_REQUESTED}),
    RunState.ARMED: frozenset({RunState.AUTO_MISSION, RunState.STOP_REQUESTED}),
    RunState.AUTO_MISSION: frozenset({RunState.OBSERVING, RunState.STOP_REQUESTED}),
    RunState.OBSERVING: frozenset({RunState.STOP_REQUESTED}),
    RunState.STOP_REQUESTED: frozenset({RunState.HOLD_CONFIRMED, RunState.HOLD_FAILED, RunState.PROCESS_STOPPED}),
    RunState.HOLD_CONFIRMED: frozenset({RunState.DISARMED, RunState.DISARM_FAILED, RunState.DISARM_SKIPPED_AIRBORNE, RunState.PROCESS_STOPPED}),
    RunState.HOLD_FAILED: frozenset({RunState.PROCESS_STOPPED}),
    RunState.DISARMED: frozenset({RunState.PROCESS_STOPPED}),
    RunState.DISARM_FAILED: frozenset({RunState.PROCESS_STOPPED}),
    RunState.DISARM_SKIPPED_AIRBORNE: frozenset({RunState.PROCESS_STOPPED}),
    RunState.PROCESS_STOPPED: frozenset({RunState.STORAGE_RESTORED}),
    RunState.STORAGE_RESTORED: frozenset({RunState.ARCHIVED, RunState.ARCHIVED_INCOMPLETE}),
    RunState.ARCHIVED: frozenset({RunState.ANALYZED}),
    RunState.ARCHIVED_INCOMPLETE: frozenset({RunState.ANALYZED}),
    RunState.ANALYZED: frozenset({RunState.DECISION_RECORDED}),
    RunState.DECISION_RECORDED: frozenset(),
}


@dataclass
class StateMachine:
    state: RunState = RunState.PREFLIGHT
    transitions: list[Transition] = field(default_factory=list)

    def transition(self, target: RunState, detail: str = "") -> Transition:
        if target not in _NEXT[self.state]:
            raise ContractViolation(f"invalid state transition: {self.state.value} -> {target.value}")
        event = Transition(self.state, target, detail)
        self.state = target
        self.transitions.append(event)
        return event

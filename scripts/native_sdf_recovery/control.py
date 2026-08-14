"""The finite semantic MAVLink surface and read-only endpoint safety probes."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from typing import Protocol

from .contracts import ContractViolation


class Operation(str, Enum):
    HEARTBEAT = "heartbeat"
    MISSION_UPLOAD = "mission_upload"
    MISSION_READBACK = "mission_readback"
    ARM = "arm"
    DISARM = "disarm"
    AUTO_MISSION = "auto_mission"
    HOLD = "hold"


class SemanticTransport(Protocol):
    def dispatch(self, operation: Operation, payload: object) -> object: ...


@dataclass(frozen=True)
class Heartbeat:
    system_id: int
    component_id: int
    mav_type: int | str
    monotonic_ns: int


class EndpointObserver(Protocol):
    def port_owners(self) -> tuple[str, ...]: ...
    def heartbeats(self, minimum_periods: int) -> tuple[Heartbeat, ...]: ...


def verify_endpoint_exclusive(
    observer: EndpointObserver, *, target_system: int, target_component: int,
    minimum_periods: int = 3, check_port_owners: bool = True,
) -> tuple[Heartbeat, ...]:
    """Verify the expected vehicle and no foreign GCS.

    Port ownership is a pre-launch exclusivity test.  Once the run-owned PX4
    process is up, checking that same port again would falsely classify the
    conductor's own launch as an external conflict, so callers must explicitly
    disable that first-layer check after they have established ownership.
    """
    if check_port_owners and observer.port_owners():
        raise ContractViolation("MAVLink or simulator endpoint is already owned")
    beats = observer.heartbeats(minimum_periods)
    vehicles = {(beat.system_id, beat.component_id) for beat in beats if str(beat.mav_type).lower() not in {"gcs", "6"}}
    if vehicles != {(target_system, target_component)}:
        raise ContractViolation("endpoint does not expose exactly the expected PX4 vehicle")
    if any(str(beat.mav_type).lower() in {"gcs", "6"} for beat in beats):
        raise ContractViolation("foreign GCS heartbeat detected")
    return beats


class ControlSurface:
    """Rejects every operation outside the reviewed, finite semantic API."""

    def __init__(self, transport: SemanticTransport | None = None, *, enabled: bool = False) -> None:
        self._transport, self._enabled, self._hold_sent = transport, enabled, False
        self._mission_payload: object | None = None

    def perform(self, operation: Operation, payload: object = None) -> object:
        if not isinstance(operation, Operation):
            raise ContractViolation("unrecognized control operation")
        if operation is Operation.HOLD and self._hold_sent:
            raise ContractViolation("HOLD may be sent at most once")
        if not self._enabled or self._transport is None:
            raise ContractViolation("control is disabled outside an explicitly authorized live run")
        if operation is Operation.HOLD:
            self._hold_sent = True
        return self._transport.dispatch(operation, payload)

    def heartbeat(self) -> object: return self.perform(Operation.HEARTBEAT)

    def upload_fixture(self, payload: object) -> object:
        # The read-back operation can only refer to the exact fixture just uploaded.
        result = self.perform(Operation.MISSION_UPLOAD, payload)
        self._mission_payload = payload
        return result

    def readback_fixture(self) -> object:
        if self._mission_payload is None:
            raise ContractViolation("mission read-back is forbidden before an immutable fixture upload")
        return self.perform(Operation.MISSION_READBACK, self._mission_payload)
    def arm(self) -> object: return self.perform(Operation.ARM)
    def disarm(self) -> object: return self.perform(Operation.DISARM)
    def auto_mission(self) -> object: return self.perform(Operation.AUTO_MISSION)
    def hold(self) -> object: return self.perform(Operation.HOLD)

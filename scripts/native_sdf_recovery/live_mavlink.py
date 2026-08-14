"""Bounded receive-side adapters around the conductor's one MAVLink connection.

This module opens no endpoint itself.  The caller supplies the already-created
pymavlink connection after the owned PX4 process has started.  It has no send
method: all allowed sends remain confined to ``PymavlinkSemanticTransport``.
"""

from __future__ import annotations

from time import monotonic_ns
from typing import Any, Callable

from .contracts import ContractViolation
from .control import Heartbeat
from .mavlink_adapter import MavlinkTimeouts, PassiveIncomingTimeline, PymavlinkSemanticTransport


class LazyPymavlinkTransport:
    """Create the one GCS connection only after the conductor has launched PX4."""

    def __init__(self, endpoint: str, *, target_system: int, target_component: int,
                 timeouts: MavlinkTimeouts, timeline: PassiveIncomingTimeline,
                 connection_factory: Any | None = None) -> None:
        if endpoint != "udpin:127.0.0.1:14550":
            raise ContractViolation("conductor MAVLink endpoint must be exactly udpin:127.0.0.1:14550")
        self._endpoint = endpoint
        self._target_system, self._target_component = target_system, target_component
        self._timeouts, self._timeline = timeouts, timeline
        self._connection_factory = connection_factory
        self._connection: Any | None = None
        self._transport: PymavlinkSemanticTransport | None = None

    @property
    def connection(self) -> Any:
        if self._connection is None:
            if self._connection_factory is None:
                from pymavlink import mavutil
                self._connection = mavutil.mavlink_connection(
                    self._endpoint, source_system=255, source_component=190,
                )
            else:
                self._connection = self._connection_factory(self._endpoint)
        return self._connection

    @property
    def transport(self) -> PymavlinkSemanticTransport:
        if self._transport is None:
            self._transport = PymavlinkSemanticTransport(
                self.connection, target_system=self._target_system, target_component=self._target_component,
                timeouts=self._timeouts, incoming_timeline=self._timeline,
            )
        return self._transport

    def dispatch(self, operation: object, payload: object) -> object:
        return self.transport.dispatch(operation, payload)

    def drain_passive_telemetry(self, *, max_messages: int, max_wait_seconds: float | None = None) -> int:
        return self.transport.drain_passive_telemetry(max_messages=max_messages, max_wait_seconds=max_wait_seconds)

    def verify_hold_heartbeat(self) -> bool:
        return self.transport.verify_hold_heartbeat()

    def verify_prearm_ready(self) -> bool:
        return self.transport.verify_prearm_ready()


class PymavlinkEndpointObserver:
    """Read target/foreign heartbeats from the conductor-owned connection."""

    def __init__(self, connection: Any | Callable[[], Any], *, udp_port: int, receive_seconds: float) -> None:
        if not 1 <= udp_port <= 65535 or receive_seconds <= 0:
            raise ValueError("endpoint observer requires a UDP port and positive receive timeout")
        self._connection, self._udp_port, self._receive_seconds = connection, udp_port, receive_seconds

    def _resolve_connection(self) -> Any:
        return self._connection() if callable(self._connection) else self._connection

    def port_owners(self) -> tuple[str, ...]:
        """Read Linux UDP tables; this is used only before launching PX4."""
        needle = f":{self._udp_port:04X}"
        owners: list[str] = []
        for path in ("/proc/net/udp", "/proc/net/udp6"):
            try:
                lines = open(path, encoding="ascii").read().splitlines()[1:]
            except OSError:
                continue
            for line in lines:
                fields = line.split()
                if len(fields) > 1 and fields[1].upper().endswith(needle):
                    owners.append(f"{path}:{fields[1]}")
        return tuple(owners)

    def heartbeats(self, minimum_periods: int) -> tuple[Heartbeat, ...]:
        if minimum_periods < 1:
            raise ValueError("heartbeat observation requires a positive period count")
        observed: list[Heartbeat] = []
        # Bound extra messages so a noisy peer cannot spin this gate forever.
        for _ in range(minimum_periods * 8):
            message = self._resolve_connection().recv_match(type="HEARTBEAT", blocking=True, timeout=self._receive_seconds)
            if message is None:
                continue
            try:
                observed.append(Heartbeat(
                    system_id=int(message.get_srcSystem()), component_id=int(message.get_srcComponent()),
                    mav_type=int(message.type), monotonic_ns=monotonic_ns(),
                ))
            except (AttributeError, TypeError, ValueError) as error:
                raise ContractViolation("incoming heartbeat has invalid identity fields") from error
            if len(observed) >= minimum_periods:
                return tuple(observed)
        raise ContractViolation("bounded foreign-GCS heartbeat observation timed out")

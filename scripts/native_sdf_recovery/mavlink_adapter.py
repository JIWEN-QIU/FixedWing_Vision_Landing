"""Finite pymavlink transport for the native-SDF recovery control surface.

The connection is injected so this module neither discovers nor opens an
endpoint.  It deliberately exposes no raw MAVLink send or command method.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass
from time import monotonic_ns
from typing import Any, Callable, Protocol

from .clock_bridge import Px4ReceiveSample
from .contracts import ContractViolation
from .control import Operation
from .mission import canonicalize_mission_items


class _MessageConnection(Protocol):
    mav: Any

    def recv_match(self, *, type: str | None, blocking: bool, timeout: float) -> Any: ...


@dataclass(frozen=True)
class MavlinkTimeouts:
    """Finite receive budget for one semantic operation."""

    receive_seconds: float = 1.0
    attempts: int = 3
    heartbeat_period_seconds: float = 1.0
    prearm_healthy_samples: int = 3

    def __post_init__(self) -> None:
        if (self.receive_seconds <= 0 or self.attempts < 1 or self.heartbeat_period_seconds <= 0
                or self.prearm_healthy_samples < 1):
            raise ValueError("MAVLink receive budget must be positive and bounded")


class PassiveIncomingTimeline:
    """Receive-only collector for PX4 ATTITUDE boot-time samples.

    This object has no transport reference and no send method.  The conductor
    may archive these samples with the ROS recorder's host-receive timeline;
    their later association remains explicitly two-stage, never same-message.
    """

    def __init__(self, *, run_id: str) -> None:
        if not run_id:
            raise ValueError("passive MAVLink timeline requires a run ID")
        self._run_id = run_id
        self._sequence = 0
        self._samples: list[Px4ReceiveSample] = []
        self._safety_reason: str | None = None

    @property
    def samples(self) -> tuple[Px4ReceiveSample, ...]:
        return tuple(self._samples)

    @property
    def safety_reason(self) -> str | None:
        return self._safety_reason

    def observe(self, message: Any, *, received_monotonic_ns: int) -> None:
        message_type = getattr(message, "get_type", lambda: "")()
        if message_type == "STATUSTEXT":
            text = str(getattr(message, "text", "")).strip()
            lowered = text.lower()
            if text and any(token in lowered for token in ("failsafe", "crash", "critical failure", "termination")):
                self._safety_reason = f"PX4 status: {text}"
            return
        # The normal PX4 MAVLink profile emits ATTITUDE at a substantially
        # higher rate than SYSTEM_TIME.  Its ``time_boot_ms`` is the PX4
        # attitude sample timestamp, unlike LOCAL_POSITION_NED's estimator
        # timestamp, and is therefore suitable for this receive-side bridge.
        if message_type != "ATTITUDE":
            return
        try:
            boot_ms = int(message.time_boot_ms)
        except (AttributeError, TypeError, ValueError) as error:
            raise ContractViolation("ATTITUDE lacks a valid PX4 boot timestamp") from error
        if boot_ms < 0 or received_monotonic_ns < 0:
            raise ContractViolation("passive PX4 timeline has invalid timestamp metadata")
        if self._samples and (boot_ms <= self._samples[-1].px4_boot_ms or received_monotonic_ns <= self._samples[-1].host_monotonic_ns):
            raise ContractViolation("passive PX4 timeline is not strictly increasing")
        self._sequence += 1
        self._samples.append(Px4ReceiveSample(boot_ms, received_monotonic_ns, self._sequence, self._run_id))


@dataclass(frozen=True)
class FrozenMission:
    """Reviewed wire tuples, never coordinates or floats derived at runtime."""

    upload_tuples: tuple[tuple[int, ...], ...]
    expected_readback_tuples: tuple[tuple[int, ...], ...]

    @classmethod
    def from_manifest(cls, manifest: dict[str, Any]) -> "FrozenMission":
        try:
            upload = tuple(cls._tuple_from_manifest_item(item) for item in manifest["upload_tuples"])
            expected = tuple(cls._tuple_from_manifest_item(item) for item in manifest["expected_readback_tuples"])
        except (KeyError, TypeError, ValueError) as error:
            raise ContractViolation("mission_identity_mismatch") from error
        if not upload or any(len(item) != 13 for item in upload) or any(len(item) != 13 for item in expected):
            raise ContractViolation("mission_identity_mismatch")
        if canonicalize_mission_items(upload, manifest) != manifest.get("upload_wire_sha256"):
            raise ContractViolation("mission_identity_mismatch")
        # This also validates the manifest serialization contract and expected hash.
        if canonicalize_mission_items(expected, manifest) != manifest.get("expected_readback_sha256"):
            raise ContractViolation("mission_identity_mismatch")
        return cls(upload, expected)

    @staticmethod
    def _tuple_from_manifest_item(item: object) -> tuple[int, ...]:
        names = (
            "mission_type", "seq", "frame", "command", "current", "autocontinue",
            "param1_bits", "param2_bits", "param3_bits", "param4_bits", "x", "y", "z_bits",
        )
        if not isinstance(item, dict):
            raise TypeError("mission tuple must be a mapping")

        def integer(value: object) -> int:
            if isinstance(value, str):
                return int(value, 16) if all(character in "0123456789abcdefABCDEF" for character in value) else int(value)
            return int(value)

        return tuple(integer(item[name]) for name in names)


class PymavlinkSemanticTransport:
    """Only the six reviewed recovery operations over an injected connection."""

    _COMMAND_ARM_DISARM = 400
    _COMMAND_SET_MODE = 176
    _MISSION_ACCEPTED = 0
    _MAV_TYPE_GCS = 6
    _MAV_AUTOPILOT_INVALID = 8
    _MAV_STATE_ACTIVE = 4
    _MAV_MODE_FLAG_CUSTOM_MODE_ENABLED = 1
    _PX4_CUSTOM_MAIN_MODE_AUTO = 4
    _PX4_CUSTOM_SUB_MODE_AUTO_LOITER = 3
    _PX4_CUSTOM_SUB_MODE_AUTO_MISSION = 4

    def __init__(self, connection: _MessageConnection, *, target_system: int, target_component: int,
                 timeouts: MavlinkTimeouts | None = None, incoming_timeline: PassiveIncomingTimeline | None = None) -> None:
        if target_system < 1 or target_component < 1:
            raise ValueError("MAVLink targets must be positive")
        self._connection = connection
        self._target_system = target_system
        self._target_component = target_component
        self._timeouts = timeouts or MavlinkTimeouts()
        self._incoming_timeline = incoming_timeline
        self._last_gcs_heartbeat_ns: int | None = None

    def dispatch(self, operation: Operation, payload: object) -> object:
        """Semantic protocol entry point used solely by :class:`ControlSurface`."""
        if operation is Operation.HEARTBEAT:
            self._send_gcs_heartbeat()
            return self._wait_heartbeat()
        if operation is Operation.MISSION_UPLOAD:
            mission = self._require_mission(payload)
            self._clear_mission(mission.upload_tuples[0][0])
            self._upload_mission(mission.upload_tuples)
            return len(mission.upload_tuples)
        if operation is Operation.MISSION_READBACK:
            return self._readback_mission(self._require_mission(payload))
        if operation is Operation.ARM:
            self._command(self._COMMAND_ARM_DISARM, 1.0)
            return True
        if operation is Operation.DISARM:
            self._command(self._COMMAND_ARM_DISARM, 0.0)
            return True
        if operation is Operation.AUTO_MISSION:
            self._set_mode(self._PX4_CUSTOM_MAIN_MODE_AUTO, self._PX4_CUSTOM_SUB_MODE_AUTO_MISSION)
            return True
        if operation is Operation.HOLD:
            self._set_mode(self._PX4_CUSTOM_MAIN_MODE_AUTO, self._PX4_CUSTOM_SUB_MODE_AUTO_LOITER)
            return True
        raise ContractViolation("unrecognized control operation")

    def _require_mission(self, payload: object) -> FrozenMission:
        if not isinstance(payload, FrozenMission):
            raise ContractViolation("mission payload must be a reviewed FrozenMission")
        return payload

    def _send_gcs_heartbeat(self) -> None:
        self._connection.mav.heartbeat_send(
            self._MAV_TYPE_GCS, self._MAV_AUTOPILOT_INVALID, 0, 0, self._MAV_STATE_ACTIVE,
        )
        self._last_gcs_heartbeat_ns = monotonic_ns()

    def verify_prearm_ready(self) -> bool:
        """Require consecutive received healthy SYS_STATUS frames within a bounded wait."""
        healthy_samples = 0
        polls = empty_polls = healthy_frames = unhealthy_frames = 0
        observed: list[str] = []
        for _ in range(self._timeouts.attempts):
            polls += 1
            message = self._receive("SYS_STATUS")
            if message is None:
                # A receive timeout is not a SYS_STATUS assertion.  It must
                # not break a sequence of received healthy status frames.
                empty_polls += 1
                continue
            ready = self._sys_status_prearm_ready(message)
            if len(observed) < 8:
                observed.append(
                    "sys=%s,comp=%s,health=0x%08x,prearm_ready=%s" % (
                        getattr(message, "get_srcSystem", lambda: None)(),
                        getattr(message, "get_srcComponent", lambda: None)(),
                        int(getattr(message, "onboard_control_sensors_health", 0)),
                        ready,
                    )
                )
            if not ready:
                unhealthy_frames += 1
                healthy_samples = 0
                continue
            healthy_frames += 1
            healthy_samples += 1
            if healthy_samples >= self._timeouts.prearm_healthy_samples:
                return True
        raise ContractViolation(
            "PX4 pre-Arm health did not remain ready within the bounded receive budget; "
            f"polls={polls}, empty_polls={empty_polls}, healthy_frames={healthy_frames}, "
            f"unhealthy_frames={unhealthy_frames}, SYS_STATUS=[{'; '.join(observed) or 'none'}]"
        )

    def _clear_mission(self, mission_type: int) -> None:
        self._connection.mav.mission_clear_all_send(self._target_system, self._target_component, mission_type)
        self._wait_mission_ack()

    def _upload_mission(self, items: tuple[tuple[int, ...], ...]) -> None:
        mission_type = items[0][0]
        self._connection.mav.mission_count_send(self._target_system, self._target_component, len(items), mission_type)
        sent: set[int] = set()
        while len(sent) != len(items):
            request = self._wait_message("MISSION_REQUEST_INT")
            sequence = int(getattr(request, "seq", -1))
            if sequence < 0 or sequence >= len(items):
                raise ContractViolation("PX4 requested an invalid frozen mission sequence")
            self._send_mission_item(items[sequence])
            sent.add(sequence)
        self._wait_mission_ack()

    def _readback_mission(self, mission: FrozenMission) -> tuple[tuple[int, ...], ...]:
        mission_type = mission.expected_readback_tuples[0][0]
        self._connection.mav.mission_request_list_send(self._target_system, self._target_component, mission_type)
        count = self._wait_message("MISSION_COUNT")
        if int(getattr(count, "count", -1)) != len(mission.expected_readback_tuples):
            raise ContractViolation("mission read-back count differs from frozen fixture")
        observed: list[tuple[int, ...]] = []
        for sequence in range(len(mission.expected_readback_tuples)):
            self._connection.mav.mission_request_int_send(self._target_system, self._target_component, sequence, mission_type)
            observed.append(self._decode_item(self._wait_message("MISSION_ITEM_INT")))
        return tuple(observed)

    def _send_mission_item(self, item: tuple[int, ...]) -> None:
        mission_type, sequence, frame, command, current, autocontinue, p1, p2, p3, p4, x, y, z = item
        self._connection.mav.mission_item_int_send(
            self._target_system, self._target_component, sequence, frame, command, current, autocontinue,
            self._bits_to_float(p1), self._bits_to_float(p2), self._bits_to_float(p3), self._bits_to_float(p4),
            x, y, self._bits_to_float(z), mission_type,
        )

    def _command(self, command: int, param1: float) -> None:
        self._connection.mav.command_long_send(
            self._target_system, self._target_component, command, 0, param1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
        )
        self._wait_command_ack(command)

    def _set_mode(self, custom_main_mode: int, custom_sub_mode: int) -> None:
        """Issue MAV_CMD_DO_SET_MODE using PX4's unpacked main/sub parameters.

        ``MAV_CMD_DO_SET_MODE`` consumes base mode, PX4 custom main mode, then
        custom sub mode in params 1-3.  The packed custom_mode word belongs to
        the MAVLink ``SET_MODE`` message and is invalid in this command.
        """
        self._connection.mav.command_long_send(
            self._target_system, self._target_component, self._COMMAND_SET_MODE, 0,
            float(self._MAV_MODE_FLAG_CUSTOM_MODE_ENABLED), float(custom_main_mode), float(custom_sub_mode), 0.0, 0.0, 0.0, 0.0,
        )
        self._wait_command_ack(self._COMMAND_SET_MODE)

    def _wait_heartbeat(self) -> Any:
        for _ in range(self._timeouts.attempts):
            message = self._receive("HEARTBEAT", maintain_gcs=False)
            if message is not None and self._matches_target(message):
                return message
        raise ContractViolation("PX4 heartbeat did not arrive within the bounded receive budget")

    def _wait_mission_ack(self) -> Any:
        message = self._wait_message("MISSION_ACK")
        if int(getattr(message, "type", -1)) != self._MISSION_ACCEPTED:
            raise ContractViolation("PX4 rejected the frozen mission operation")
        return message

    def _wait_command_ack(self, command: int) -> Any:
        for _ in range(self._timeouts.attempts):
            message = self._receive("COMMAND_ACK")
            if message is None or int(getattr(message, "command", -1)) != command:
                continue
            result = int(getattr(message, "result", -1))
            if result == 0:
                return message
            result_param2 = int(getattr(message, "result_param2", 0))
            raise ContractViolation(
                f"PX4 rejected command {command}: result={result}, result_param2={result_param2}"
            )
        raise ContractViolation("PX4 command acknowledgement did not arrive within the bounded receive budget")

    def _wait_message(self, message_type: str) -> Any:
        for _ in range(self._timeouts.attempts):
            message = self._receive(message_type)
            if message is not None:
                return message
        raise ContractViolation(f"timed out waiting for {message_type}")

    def _receive(self, message_type: str, *, maintain_gcs: bool = True) -> Any:
        if maintain_gcs:
            self._maintain_gcs_heartbeat()
        message = self._connection.recv_match(type=message_type, blocking=True, timeout=self._timeouts.receive_seconds)
        self._observe_incoming(message)
        return message

    def _maintain_gcs_heartbeat(self) -> None:
        now = monotonic_ns()
        if self._last_gcs_heartbeat_ns is None or now - self._last_gcs_heartbeat_ns >= int(self._timeouts.heartbeat_period_seconds * 1_000_000_000):
            self._send_gcs_heartbeat()

    def _sys_status_prearm_ready(self, message: Any) -> bool:
        try:
            health = int(message.onboard_control_sensors_health)
        except (AttributeError, TypeError, ValueError):
            return False
        # Endpoint identity is proven by the preceding three-heartbeat gate.
        # SYS_STATUS source identity is recorded on any failure; this gate only
        # evaluates PX4's authoritative current can-arm bit.
        return (health & (1 << 28)) != 0

    def drain_passive_telemetry(self, *, max_messages: int, max_wait_seconds: float | None = None) -> int:
        """Receive at most ``max_messages`` without sending or issuing commands.

        This is intentionally not routed through :class:`ControlSurface`: it is
        an evidence-only operation for the post-``AUTO.MISSION`` observation
        period.  A ``None`` receive filter is used solely to avoid dropping the
        PX4 stream before the passive collector sees it.
        """
        if max_messages < 1:
            raise ValueError("passive telemetry budget must be positive")
        if max_wait_seconds is not None and max_wait_seconds <= 0:
            return 0
        observed = 0
        deadline = monotonic_ns() + int(max_wait_seconds * 1_000_000_000) if max_wait_seconds is not None else None
        for _ in range(max_messages):
            timeout = self._timeouts.receive_seconds
            if deadline is not None:
                remaining = (deadline - monotonic_ns()) / 1_000_000_000
                if remaining <= 0:
                    break
                timeout = min(timeout, remaining)
            message = self._connection.recv_match(type=None, blocking=True, timeout=timeout)
            if message is None:
                break
            observed += 1
            self._observe_incoming(message)
        return observed

    def verify_hold_heartbeat(self) -> bool:
        """Read only target heartbeats; this method cannot request another mode."""
        for _ in range(self._timeouts.attempts):
            message = self._receive("HEARTBEAT", maintain_gcs=False)
            if message is not None and self._matches_target(message) and int(getattr(message, "custom_mode", -1)) == 0x03040000:
                return True
        return False

    def _observe_incoming(self, message: Any) -> None:
        if message is not None and self._incoming_timeline is not None:
            self._incoming_timeline.observe(message, received_monotonic_ns=monotonic_ns())

    def _matches_target(self, message: Any) -> bool:
        source_system = getattr(message, "get_srcSystem", lambda: None)()
        source_component = getattr(message, "get_srcComponent", lambda: None)()
        return source_system == self._target_system and source_component == self._target_component

    @staticmethod
    def _bits_to_float(bits: int) -> float:
        return struct.unpack("!f", struct.pack("!I", bits))[0]

    @staticmethod
    def _float_to_bits(value: float) -> int:
        return struct.unpack("!I", struct.pack("!f", float(value)))[0]

    def _decode_item(self, message: Any) -> tuple[int, ...]:
        if not self._matches_target(message):
            raise ContractViolation("mission item did not originate from the target PX4")
        try:
            return (
                int(message.mission_type), int(message.seq), int(message.frame), int(message.command),
                int(message.current), int(message.autocontinue), self._float_to_bits(message.param1),
                self._float_to_bits(message.param2), self._float_to_bits(message.param3), self._float_to_bits(message.param4),
                int(message.x), int(message.y), self._float_to_bits(message.z),
            )
        except (AttributeError, TypeError, ValueError, struct.error) as error:
            raise ContractViolation("invalid MISSION_ITEM_INT read-back") from error

#!/usr/bin/env python3
"""Dedicated MAVLink transport for Phase 3 Ground Alignment.

It carries the custom Ground Alignment request/status contract and can emit an
optional regular MAV_TYPE_GCS heartbeat when a deployment explicitly enables
it. Normal Phase 3 use leaves that heartbeat disabled and relies on QGC for
data-link health. It does not use MAVROS topics, setpoints, MANUAL_CONTROL, RC
override, PWM, or any simulator API. The local PX4 checkout dialect is
generated into the system temporary directory so wire CRCs always match the
project patch.
"""

from __future__ import annotations

import hashlib
import importlib.util
import socket
from pathlib import Path
import tempfile
from typing import Any, Optional

from semantic_adapter import GroundAlignmentRequest, PROTOCOL_VERSION, Px4HeadingStatus


REQUEST_MESSAGE_NAME = "GROUND_ALIGNMENT_REQUEST"
STATUS_MESSAGE_NAME = "GROUND_ALIGNMENT_STATUS"
HEARTBEAT_PERIOD_SEC = 1.0


class GroundAlignmentMavlinkTransport:
    def __init__(self, tx_endpoint: str, rx_endpoint: str, dialect_xml: str, source_system: int = 245,
                 source_component: int = 191, target_system: int = 1, target_component: int = 1,
                 timeout_sec: float = 0.0) -> None:
        tx_host, tx_port = _parse_udp_endpoint(tx_endpoint)
        rx_host, rx_port = _parse_udp_endpoint(rx_endpoint)
        self._dialect = _load_project_dialect(Path(dialect_xml))
        if not hasattr(self._dialect.MAVLink, "ground_alignment_request_send"):
            raise RuntimeError("custom Ground Alignment MAVLink dialect is unavailable")
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        # PX4's SITL onboard link sends status from local 14580 to companion
        # 14540.  Bind the latter and send requests back to PX4's listening
        # port; a single connected UDP endpoint cannot safely do both.
        # Retry with backoff: roslaunch starts PX4 and the bridge concurrently,
        # and PX4's MAVLink offboard instance may transiently hold the companion
        # port during the initial UDP handshake.
        bind_ok = False
        import time as _time
        for _bind_attempt in range(30):
            try:
                self._socket.bind((rx_host, rx_port))
                bind_ok = True
                break
            except OSError:
                if _bind_attempt < 29:
                    _time.sleep(2.0)
        if not bind_ok:
            raise RuntimeError(
                f"Phase 3 companion UDP port {rx_host}:{rx_port} is unavailable "
                f"after 30 retries; stop residual SITL processes before retrying")
        self._socket.connect((tx_host, tx_port))
        self._socket.setblocking(False)
        self._source_system = source_system
        self._source_component = source_component
        if not all(isinstance(value, int) and not isinstance(value, bool) and 1 <= value <= 255
                   for value in (target_system, target_component)):
            raise ValueError("Phase 3 MAVLink targets must be uint8 identifiers")
        self._target_system = target_system
        self._target_component = target_component
        self._mavlink = self._new_parser()
        self._received_status: Optional[Px4HeadingStatus] = None
        self._received_monotonic_sec = 0.0
        self._last_heartbeat_monotonic_sec: Optional[float] = None

    def _new_parser(self) -> Any:
        """Create a fresh parser after discarding an invalid UDP frame.

        The companion port may see unrelated or stale MAVLink traffic while
        PX4/QGC links are starting.  That traffic is not status evidence and
        must never crash the ROS callback or leave a partial frame able to
        contaminate a later valid Ground Alignment status.
        """

        return self._dialect.MAVLink(
            self, srcSystem=self._source_system, srcComponent=self._source_component
        )

    def write(self, data: bytes) -> int:
        try:
            return self._socket.send(data)
        except ConnectionRefusedError:
            # A connected UDP socket can surface an earlier ICMP refusal while
            # PX4 is still starting.  There is no acknowledged request, so
            # retaining the adapter's fail-closed state is the safe outcome.
            return 0

    def send_request(self, request: GroundAlignmentRequest) -> None:
        # Explicit positional mapping keeps this wire call auditable against
        # development.xml and intentionally exposes no image-relative angles.
        self._mavlink.ground_alignment_request_send(
            request.px4_boot_nonce, request.sender_session_id, request.sequence,
            request.vehicle_heading_timestamp, request.target_ground_heading_rad_ned,
            request.relative_ttl_us, request.protocol_version, request.semantic_reference,
            request.sign_declaration, request.lateral_edge_risk,
            int(request.edge_recovery_authorized), int(request.requested_authorization),
            int(request.visual_aligned_candidate),
            request.diagnostic_reason, self._target_system, self._target_component,
        )

    def send_heartbeat_if_due(self, now_monotonic_sec: float) -> bool:
        """Publish only ordinary GCS liveness; no vehicle-control command.

        PX4's inherited fixed-wing airframe policy requires a GCS data link
        before preflight can pass.  A heartbeat satisfies that policy without
        changing navigation, arming, mission, or actuator state.
        """

        if (self._last_heartbeat_monotonic_sec is not None
                and now_monotonic_sec - self._last_heartbeat_monotonic_sec < HEARTBEAT_PERIOD_SEC):
            return False
        self._mavlink.heartbeat_send(
            self._dialect.MAV_TYPE_GCS,
            self._dialect.MAV_AUTOPILOT_INVALID,
            0,
            0,
            self._dialect.MAV_STATE_ACTIVE,
        )
        self._last_heartbeat_monotonic_sec = now_monotonic_sec
        return True

    def poll_status(self, now_monotonic_sec: float) -> Optional[Px4HeadingStatus]:
        while True:
            try:
                packet = self._socket.recv(4096)
            except (BlockingIOError, ConnectionRefusedError):
                # PX4 may not yet own the UDP listener during SITL startup.
                # Treat this exactly as absent status; no request can become
                # authorized until PX4 later publishes its nonce/status.
                break
            for byte in packet:
                try:
                    message = self._mavlink.parse_char(bytes((byte,)))
                except Exception:
                    # pymavlink raises MAVError for malformed magic/CRC.  UDP
                    # is unauthenticated here; discard the entire partial
                    # frame and retain only the already validated status.
                    self._mavlink = self._new_parser()
                    continue
                if message is not None:
                    message_type = message.get_type()
                    if message_type == STATUS_MESSAGE_NAME:
                        if not _message_matches_target(
                                message, self._target_system, self._target_component):
                            continue
                        self._received_status = Px4HeadingStatus(
                            px4_boot_nonce=int(message.px4_boot_nonce),
                            vehicle_heading_rad_ned=float(message.vehicle_heading_rad_ned),
                            vehicle_heading_timestamp=int(message.vehicle_heading_timestamp),
                            protocol_version=int(message.protocol_version),
                            received_monotonic_sec=now_monotonic_sec,
                            handoff_eligible=bool(message.handoff_eligible),
                            acknowledgment=int(message.acknowledgment),
                            state=int(message.state),
                            reason=int(message.reason),
                            accepted_sender_session_id=int(message.accepted_sender_session_id),
                            accepted_sequence=int(message.accepted_sequence),
                        )
        return self._received_status


def _message_matches_target(message: Any, target_system: int, target_component: int) -> bool:
    """Fail closed unless a status came from the configured PX4 identity."""

    try:
        return (
            int(message.get_srcSystem()) == target_system
            and int(message.get_srcComponent()) == target_component
        )
    except (AttributeError, TypeError, ValueError):
        return False


def _parse_udp_endpoint(endpoint: str) -> tuple[str, int]:
    prefix = "udp://"
    if not isinstance(endpoint, str) or not endpoint.startswith(prefix):
        raise ValueError("Phase 3 MAVLink endpoint must be udp://host:port")
    host, separator, port_text = endpoint[len(prefix):].rpartition(":")
    if not separator or not host or not port_text.isdecimal() or not 1 <= int(port_text) <= 65535:
        raise ValueError("Phase 3 MAVLink endpoint must be udp://host:port")
    return host, int(port_text)


def _load_project_dialect(dialect_xml: Path) -> Any:
    """Generate/import the checkout dialect; fail closed when it is absent."""

    if not dialect_xml.is_file() or dialect_xml.name != "development.xml":
        raise RuntimeError("Phase 3 custom MAVLink dialect XML is unavailable")
    digest = hashlib.sha256(dialect_xml.read_bytes()).hexdigest()[:16]
    generated = Path(tempfile.gettempdir()) / "fixedwing_phase3_mavlink" / (digest + ".py")
    generated.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    if not generated.exists():
        from pymavlink.generator import mavgen
        options = mavgen.Opts(str(generated), wire_protocol="2.0", language="Python3", validate=False)
        if not mavgen.mavgen(options, [str(dialect_xml)]):
            raise RuntimeError("failed to generate Phase 3 MAVLink dialect")
    spec = importlib.util.spec_from_file_location("fixedwing_phase3_development_" + digest, generated)
    if spec is None or spec.loader is None:
        raise RuntimeError("failed to load Phase 3 MAVLink dialect")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module

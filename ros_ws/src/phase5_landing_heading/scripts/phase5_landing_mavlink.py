#!/usr/bin/env python3
"""Phase 5 post-landed evidence transport, over the Phase 5 MAVLink contract.

This module is the Phase 5 counterpart of
``px4_interface/scripts/ground_alignment_mavlink.py`` and is deliberately a
separate implementation rather than a subclass, a fork, or a re-export of it:

* it carries ``PHASE5_LANDING_EVIDENCE`` / ``PHASE5_LANDING_STATUS``, a
  different message pair on a different MAVLink instance;
* its status carries a flight session and a landing eligibility that the
  Phase 3 status has no concept of, and which must not be smuggled into that
  status's fields;
* the Phase 3 transport is byte-frozen (``test_phase5_phase3_isolation.py``),
  so it cannot be extended to carry Phase 5 fields even if that were wise.

What is *not* reimplemented here is any part of the Phase 3 semantics: the
guidance-to-NED-heading conversion is the original
``semantic_adapter.SemanticAdapter``, imported and called directly. This module
only moves bytes.

It does not use MAVROS topics, setpoints, MANUAL_CONTROL, RC override, PWM, or
any simulator API. The local PX4 checkout dialect is generated into a private
temporary directory keyed by the dialect's own digest, so the wire CRC always
matches the checkout that is actually checked out.
"""

from __future__ import annotations

import hashlib
import importlib.util
import socket
from dataclasses import dataclass
from pathlib import Path
import tempfile
import time
from typing import Any, Optional


EVIDENCE_MESSAGE_NAME = "PHASE5_LANDING_EVIDENCE"
STATUS_MESSAGE_NAME = "PHASE5_LANDING_STATUS"

# The read-only operator status messages, and the fields of each, in the order the dialect declares
# them. This module receives them for display and for nothing else: no field here feeds a target, an
# authorization or a refusal, and this node never sends one back.
#
# The field list is written out rather than taken from the parsed message so that a field added to
# the dialect does not silently appear in the operator's view without anyone deciding it should.
# `test_phase5_operator_status_transport.py` holds it against `development.xml` in both directions,
# so a drift is caught on either side.
OPERATOR_MESSAGE_FIELDS = {
    "PHASE5_OPERATOR_ORIGIN": (
        "timestamp",
        "px4_boot_nonce",
        "armed_session_id",
        "origin_timestamp",
        "refreshed_origin_timestamp",
        "origin_latitude_deg",
        "origin_longitude_deg",
        "refreshed_origin_latitude_deg",
        "refreshed_origin_longitude_deg",
        "origin_xy_reset_counter",
        "refreshed_xy_reset_counter",
        "origin_refresh_count",
        "protocol_version",
        "origin_valid",
        "refreshed_valid",
        "vehicle_status_timestamp",
        "vehicle_armed",
        "vehicle_status_valid",
    ),
    "PHASE5_OPERATOR_GEOMETRY": (
        "timestamp", "px4_boot_nonce", "armed_session_id", "handoff_timestamp",
        "mission_id", "origin_refresh_count", "loiter_index", "land_index",
        "protocol_version", "pattern_present", "valid", "locked", "reason",
        "reason_token", "local_frame", "loiter_moved", "land_moved", "fault",
        "fault_reason", "fault_severity", "landing_phase", "landing_phase_token",
        "operator_required", "approach_bearing_deg", "course_error_deg",
        "runway_heading_error_deg", "approach_length_m", "approach_height_m",
        "glideslope_ratio", "rollout_available_m",
        "uploaded_loiter_latitude_deg", "uploaded_loiter_longitude_deg",
        "uploaded_land_latitude_deg", "uploaded_land_longitude_deg",
        "effective_loiter_latitude_deg", "effective_loiter_longitude_deg",
        "effective_tangent_latitude_deg", "effective_tangent_longitude_deg",
        "effective_land_latitude_deg", "effective_land_longitude_deg",
    ),
    "PHASE5_OPERATOR_ROLLOUT": (
        "timestamp", "px4_boot_nonce", "armed_session_id", "stop_dwell_elapsed_us",
        "stop_dwell_bound_us", "speed_sample_us", "speed_age_us", "vision_sample_us",
        "vision_sample_age_us", "landed_transition_us", "disarm_transaction_id",
        "disarm_armed_generation", "ownership_token", "wheel_consumer_process_id",
        "wheel_consumer_registration_us", "cycle_sequence", "landed_transitions",
        "reset_cycles", "neutral_frames_sent", "wheel_consumer_instance",
        "wheel_consumer_rebuild_sequence", "wheel_heading_rad_ned", "ground_speed_m_s",
        "protocol_version", "enabled", "session_active", "authoritative", "owner",
        "owner_token", "reason", "reason_token", "wheel_enabled", "wheel_neutral",
        "vision_authority", "neutral_reset_issued", "reset_pending", "alarm",
        "stop_evidence_alarm", "defer_disarm", "disarm_ready", "landed", "speed_valid",
        "evidence_received", "evidence_fresh", "evidence_valid", "evidence_session_matches",
        "cleanup_suspended", "cleanup_fault", "frame_purpose", "registry_refusal",
        "registry_obligation", "registry_fault", "registry_residue_marked", "vision_quality",
    ),
    "PHASE5_OPERATOR_DISARM": (
        "timestamp", "px4_boot_nonce", "armed_session_id", "transaction_id",
        "armed_generation", "accepted_us", "disarm_timestamp", "transaction_attempt",
        "protocol_version", "state", "state_token", "clear_reason", "clear_reason_token",
        "accepted", "suppress_landing_disarm", "disarm_authorized", "alarm",
        "approval_bound", "stop_evidence_valid", "transaction_refused", "disarm_executed",
        "disarm_reason", "disarm_reason_token", "disarm_transition",
    ),
}

OPERATOR_MESSAGE_NAMES = tuple(OPERATOR_MESSAGE_FIELDS)

# Mirrors `Phase5LandingEvidence.msg`'s PROTOCOL_VERSION and
# `Phase5Evidence::kProtocolVersion`. Asserted against both by
# `test_phase5_evidence_wire_contract.py`; a drift here would make PX4 refuse
# every message this module sends, which is fail-closed but silent.
PROTOCOL_VERSION = 1


@dataclass(frozen=True)
class Phase5LandingStatus:
    """The PX4-owned handshake fields this node needs, and nothing else.

    ``received_monotonic_sec`` is a *local* receipt time. It is never compared
    with a PX4 timestamp: ROS and PX4 monotonic clocks are not comparable, so
    freshness is ``now - received_monotonic_sec`` on this machine only, and the
    PX4 hrt timestamps are passed through for PX4 to validate against its own
    clock. Mixing the two would make a working link look stale or a dead one
    look live depending on the two clocks' relative offsets.
    """

    px4_boot_nonce: int
    armed_session_id: int
    vehicle_heading_rad_ned: float
    vehicle_heading_timestamp: int
    protocol_version: int
    state: int
    landing_eligible: bool
    received_monotonic_sec: float

    @property
    def usable(self) -> bool:
        """Structural usability only; not an authorization.

        A status with a zero boot nonce, a zero armed session, no heading
        sample time, a non-finite heading or an unsupported protocol version
        cannot form a target at all. Whether the flight is *eligible* is a
        separate question and is answered by ``landing_eligible``, which PX4
        owns; conflating the two here would let a structurally valid status
        stand in for an authorization PX4 had not given.
        """

        return (
            self.protocol_version == PROTOCOL_VERSION
            and self.px4_boot_nonce != 0
            and self.vehicle_heading_timestamp != 0
            and self.vehicle_heading_rad_ned == self.vehicle_heading_rad_ned  # not NaN
            and abs(self.vehicle_heading_rad_ned) != float("inf")
        )


def _operator_sample(message: Any, message_type: str) -> dict:
    """One operator message, as the flat mapping the status publishes.

    Field by field, from the list this module declares, so a field the dialect gained and this module
    has not been taught cannot appear in the operator's view by accident. A missing attribute is
    recorded as None rather than raising: the message arrived and its field is what is missing, which
    is a thing to show rather than a reason to drop the sample.
    """

    sample: dict = {}
    for name in OPERATOR_MESSAGE_FIELDS[message_type]:
        value = getattr(message, name, None)
        if isinstance(value, (bytes, bytearray)):
            value = bytes(value).split(b"\x00", 1)[0].decode("utf-8", "replace")
        elif isinstance(value, str):
            value = value.split("\x00", 1)[0]
        sample[name] = value
    return sample


class Phase5LandingMavlinkTransport:
    """One UDP endpoint pair carrying the Phase 5 evidence contract."""

    def __init__(self, tx_endpoint: str, rx_endpoint: str, dialect_xml: str,
                 source_system: int = 245, source_component: int = 191,
                 target_system: int = 1, target_component: int = 1) -> None:
        tx_host, tx_port = _parse_udp_endpoint(tx_endpoint)
        rx_host, rx_port = _parse_udp_endpoint(rx_endpoint)
        self._dialect = _load_project_dialect(Path(dialect_xml))
        if not hasattr(self._dialect.MAVLink, "phase5_landing_evidence_send"):
            raise RuntimeError("custom Phase 5 landing MAVLink dialect is unavailable")
        if not all(isinstance(value, int) and not isinstance(value, bool) and 1 <= value <= 255
                   for value in (target_system, target_component)):
            raise ValueError("Phase 5 MAVLink targets must be uint8 identifiers")

        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        # PX4's Phase 5 MAVLink instance sends status from its own local port to
        # this companion rx port, and this socket sends evidence back to PX4's
        # listening port. A single connected UDP endpoint cannot safely do both.
        # Retry with backoff: roslaunch starts PX4 and this node concurrently,
        # and PX4 may transiently hold the companion port during its startup
        # handshake.
        bind_ok = False
        for attempt in range(30):
            try:
                self._socket.bind((rx_host, rx_port))
                bind_ok = True
                break
            except OSError:
                if attempt < 29:
                    time.sleep(2.0)
        if not bind_ok:
            raise RuntimeError(
                f"Phase 5 companion UDP port {rx_host}:{rx_port} is unavailable after 30 "
                f"retries; stop residual SITL processes before retrying")
        self._socket.connect((tx_host, tx_port))
        self._socket.setblocking(False)

        self._source_system = source_system
        self._source_component = source_component
        self._target_system = target_system
        self._target_component = target_component
        self._mavlink = self._new_parser()
        self._received_status: Optional[Phase5LandingStatus] = None
        self._received_monotonic_sec = 0.0
        # The operator status samples, and *when this process received them*. The receipt time is
        # the only clock here that can be subtracted from another reading on this machine; the PX4
        # timestamps inside the samples are carried through untouched and never compared with it.
        self._operator_samples: dict = {}
        self._operator_received_monotonic_sec: dict = {}

    def _new_parser(self) -> Any:
        """A fresh parser after an invalid frame is discarded.

        The companion port can see unrelated or stale MAVLink traffic while
        PX4 and QGC links are starting. That traffic is not status evidence and
        must never leave a partial frame able to contaminate a later valid
        status.
        """

        return self._dialect.MAVLink(
            self, srcSystem=self._source_system, srcComponent=self._source_component)

    def write(self, data: bytes) -> int:
        try:
            return self._socket.send(data)
        except ConnectionRefusedError:
            # A connected UDP socket can surface an earlier ICMP refusal while
            # PX4 is still starting. Nothing is acknowledged, so retaining the
            # fail-closed state is the safe outcome.
            return 0

    def send_evidence(self, *, px4_boot_nonce: int, flight_session_id: int,
                      sender_session_id: int, sequence: int,
                      vehicle_heading_timestamp: int,
                      target_ground_heading_rad_ned: float,
                      relative_ttl_us: int, protocol_version: int) -> None:
        """Emit one post-landed evidence message.

        The positional mapping is explicit so it can be audited against
        ``development.xml`` field by field, and so that a future field inserted
        into the message cannot be silently defaulted into a live send.
        """

        self._mavlink.phase5_landing_evidence_send(
            px4_boot_nonce, flight_session_id, sender_session_id, sequence,
            vehicle_heading_timestamp, target_ground_heading_rad_ned,
            relative_ttl_us, protocol_version,
            self._target_system, self._target_component,
        )

    def poll_status(self, now_monotonic_sec: float) -> Optional[Phase5LandingStatus]:
        """Drain the socket and return the newest Phase 5 status, if any.

        Returns the last status this transport has seen, or None when it has
        seen none. Returning the cached value rather than only a freshly
        arrived one is deliberate: the *caller* applies the freshness bound
        (through ``received_monotonic_sec``) so that a link which goes quiet
        ages out on a rule stated in one place, rather than the transport
        inventing a second one by returning None.
        """

        while True:
            try:
                packet = self._socket.recv(4096)
            except (BlockingIOError, ConnectionRefusedError):
                break
            for byte in packet:
                try:
                    message = self._mavlink.parse_char(bytes((byte,)))
                except Exception:
                    # pymavlink raises MAVError for malformed magic/CRC. UDP is
                    # unauthenticated here; discard the whole partial frame and
                    # retain only the already validated status.
                    self._mavlink = self._new_parser()
                    continue
                if message is None:
                    continue
                message_type = message.get_type()
                # The read-only operator messages are collected here because this is where the
                # socket is drained; nothing about them is allowed to influence the status below, and
                # the `continue` is what keeps that structural rather than a promise.
                if message_type in OPERATOR_MESSAGE_FIELDS:
                    if _message_matches_target(message, self._target_system, self._target_component):
                        self._operator_samples[message_type] = _operator_sample(message, message_type)
                        self._operator_received_monotonic_sec[message_type] = now_monotonic_sec
                    continue
                if message_type != STATUS_MESSAGE_NAME:
                    continue
                if not _message_matches_target(message, self._target_system, self._target_component):
                    continue
                self._received_status = Phase5LandingStatus(
                    px4_boot_nonce=int(message.px4_boot_nonce),
                    armed_session_id=int(message.armed_session_id),
                    vehicle_heading_rad_ned=float(message.vehicle_heading_rad_ned),
                    vehicle_heading_timestamp=int(message.vehicle_heading_timestamp),
                    protocol_version=int(message.protocol_version),
                    state=int(message.state),
                    landing_eligible=bool(message.landing_eligible),
                    received_monotonic_sec=now_monotonic_sec,
                )
                self._received_monotonic_sec = now_monotonic_sec
        return self._received_status

    def received_monotonic_sec(self) -> float:
        return self._received_monotonic_sec

    def operator_status(self, now_monotonic_sec: float) -> dict:
        """The last sample of each operator message, with its age on this machine's clock.

        Display only. Nothing that reads this may feed a target, an authorization or a refusal: the
        operator status is a projection of what PX4 decided, and a node that steered from it would
        be acting on a summary of a decision instead of on the decision.

        The age is ``now - received``, both readings taken here. The PX4 timestamps inside a sample
        are passed through as the fields they are and are never subtracted from a local clock: the
        two are different clocks and the difference between them is an offset, not an age. A message
        that has not been seen is reported as absent rather than as an old sample, so "the link is
        quiet" and "this field is stale" are distinguishable.
        """

        out: dict = {}
        for name in OPERATOR_MESSAGE_NAMES:
            sample = self._operator_samples.get(name)
            received = self._operator_received_monotonic_sec.get(name)
            if sample is None or received is None:
                out[name] = {"present": False, "received_monotonic_sec": None, "age_sec": None,
                             "sample": None}
                continue
            age: Optional[float] = None
            if (isinstance(now_monotonic_sec, (int, float))
                    and now_monotonic_sec == now_monotonic_sec
                    and now_monotonic_sec >= received):
                age = now_monotonic_sec - received
            out[name] = {"present": True, "received_monotonic_sec": received, "age_sec": age,
                         "sample": dict(sample)}
        return out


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
        raise ValueError("Phase 5 MAVLink endpoint must be udp://host:port")
    host, separator, port_text = endpoint[len(prefix):].rpartition(":")
    if not separator or not host or not port_text.isdecimal() or not 1 <= int(port_text) <= 65535:
        raise ValueError("Phase 5 MAVLink endpoint must be udp://host:port")
    return host, int(port_text)


def _load_project_dialect(dialect_xml: Path) -> Any:
    """Generate/import the checkout dialect; fail closed when it is absent.

    Keyed by the dialect file's own digest, into a Phase 5-private directory:
    the generated module is the wire contract, so building it from a version of
    ``development.xml`` other than the one checked out would produce a CRC
    mismatch that looks exactly like a PX4 that is not listening.
    """

    if not dialect_xml.is_file() or dialect_xml.name != "development.xml":
        raise RuntimeError("Phase 5 custom MAVLink dialect XML is unavailable")
    digest = hashlib.sha256(dialect_xml.read_bytes()).hexdigest()[:16]
    generated = Path(tempfile.gettempdir()) / "fixedwing_phase5_mavlink" / (digest + ".py")
    generated.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    if not generated.exists():
        from pymavlink.generator import mavgen
        options = mavgen.Opts(str(generated), wire_protocol="2.0", language="Python3", validate=False)
        if not mavgen.mavgen(options, [str(dialect_xml)]):
            raise RuntimeError("failed to generate Phase 5 MAVLink dialect")
    spec = importlib.util.spec_from_file_location("fixedwing_phase5_development_" + digest, generated)
    if spec is None or spec.loader is None:
        raise RuntimeError("failed to load Phase 5 MAVLink dialect")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module

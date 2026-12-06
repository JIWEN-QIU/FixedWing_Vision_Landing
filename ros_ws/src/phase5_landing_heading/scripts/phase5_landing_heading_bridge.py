#!/usr/bin/env python3
"""Phase 5 post-landed heading bridge.

Node ``phase5_landing_heading_bridge``. It converts gated vision guidance into
the Phase 5 post-landed evidence PX4 steers the nose wheel on after touchdown,
over a MAVLink contract of its own.

What this node reuses, and what it does not
-------------------------------------------
It calls the original ``px4_interface/scripts/semantic_adapter.py``
``SemanticAdapter`` directly: the guidance-schema validation, the correction
bounds, the calibrated yaw sign, the target construction and the
``(-pi, pi]`` normalization are the Phase 3 ones, unmodified, and a change to
any of them lands in exactly one place. That is asserted by hash in
``tests/test_phase5_phase3_isolation.py``.

It does **not** instantiate ``GroundAlignmentBridge`` and it does **not** use
its request-queue, its hold logic, or its one-way handoff latch. Those encode
the *takeoff* contract: a request queue whose authority is consumed once by a
handoff that never comes back. Phase 5 is the opposite situation -- evidence
arrives continuously after a flight that has already ended its takeoff -- and
the takeoff latch is exactly the wrong shape for it (it is one-way, so the
first post-landed frame would permanently end the chain). This node therefore
has its own lifecycle, stated below, and none of it is a copy of that one.

The lifecycle, and why each part is where it is
-----------------------------------------------
1. **Nothing is sent unless PX4 says the flight is eligible.** The eligibility
   is ``landing_eligible`` on ``PHASE5_LANDING_STATUS``: PX4 has observed this
   armed flight airborne and currently reports landed. It is not
   ``handoff_eligible`` -- that is the *takeoff* handshake, and it is true
   during the takeoff roll, which is the window this node must never steer.
   Requiring PX4's own answer rather than inferring one from guidance freshness
   is what keeps a single authority over "may vision steer now".

2. **A boot change withdraws everything and restarts the sender session.** A
   new boot nonce means the previous nonce's sequence window is meaningless,
   so the session id and sequence are regenerated rather than carried. PX4
   would refuse them anyway -- the boot identity is part of its admission gate
   -- but a sender that keeps sending a dead session fills the operator's
   status with refusals instead of the one reason that matters.

3. **Leaving eligibility withdraws the cached advice.** The adapter may retain
   a target across a high-edge-risk frame; that retention is only ever
   *within* an eligible window. Carrying it across the boundary would let a
   heading formed before takeoff be re-sent after the next landing, which is
   precisely the retained-heading hazard the rollout arbiter exists to close.
   This is settled on every status read, not only on the send path: a disarm, a
   mode exit or a go-around is visible in the status the timer publishes even
   when no guidance frame is arriving, and a window that ended between two
   frames has to be closed there.

   The same rule covers the flight session. A status naming an armed session
   this node is not bound to means the flight the retained target was
   authorized for is over, and a target held across that boundary would be
   presented as the new flight's first post-landed evidence.

4. **The sequence and the heading stamp belong to the transmission, not to the
   request.** The adapter is also the retainer: on a high-edge-risk frame it
   hands back a request it built earlier, carrying that message's sequence and
   heading timestamp. Re-sending those verbatim would put one sequence on the
   wire twice, which PX4 refuses as a replay, so a retained target that is
   otherwise authorized would be silently discarded. This node therefore
   allocates the sequence per send and stamps the sample from the status being
   acted on. It changes nothing about *whether* a target may be retained --
   that stays the adapter's own timeout -- only how the retained one is
   labelled.

5. **The status freshness bound is measured locally.** ``PHASE5_LANDING_STATUS``
   carries PX4 hrt timestamps and this node carries a ROS monotonic clock; the
   two are not comparable. Freshness is therefore ``now - received_monotonic``
   on this machine, and the PX4 timestamps are passed through untouched for PX4
   to validate against its own clock.

The guidance topic is the *gated* one, never the raw Phase 5 guidance topic.
The gate withholds guidance until the Phase 3 handoff has been observed; this
node adds no second gate, because a second gate would be a second place for the
withholding rule to live and to drift.

The MAVLink endpoints are Phase 5-scoped because two processes cannot bind the
same companion rx port. Phase 3 owns rx 14540 / tx 14580; Phase 5 defaults to
rx 14541 / tx 14581.
"""

from __future__ import annotations

import json
from pathlib import Path
import secrets
import sys
import threading
import time
from typing import Any, Optional

_SCRIPT_DIR = Path(__file__).resolve().parent

# The Phase 3 adapter module does `sys.path.insert(0, <its own dir>)`, which is
# not enough here: this file lives in a different package. Make the Phase 3
# scripts importable from BOTH the source tree
# (<src>/phase5_landing_heading/scripts -> <src>/px4_interface/scripts) and a
# catkin devel/install layout (lib/phase5_landing_heading -> lib/px4_interface).
for _candidate in reversed((
        _SCRIPT_DIR.parents[1] / "px4_interface" / "scripts",  # source tree sibling
        _SCRIPT_DIR.parent / "px4_interface",                  # catkin devel / install sibling
)):
    if _candidate.is_dir():
        sys.path.insert(0, str(_candidate))
sys.path.insert(0, str(_SCRIPT_DIR))

import rospy  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from phase5_landing_mavlink import Phase5LandingMavlinkTransport, Phase5LandingStatus  # noqa: E402
from semantic_adapter import AdapterConfig, Px4HeadingStatus, SemanticAdapter  # noqa: E402


def _numeric_param(name: str, default: float) -> float:
    """Same convention as the Phase 3 node: bad input becomes NaN, not a repair."""

    value = rospy.get_param(name, default)
    if isinstance(value, bool):
        return float("nan")
    try:
        return float(value)
    except (TypeError, ValueError):
        return float("nan")


class Phase5LandingHeadingBridge:
    """The send decision, separate from ROS so it can be executed on its own."""

    def __init__(self, adapter: SemanticAdapter, transport: Any,
                 request_tx_enabled: bool = False,
                 status_max_age_sec: float = 0.5,
                 session_id: Optional[int] = None) -> None:
        self._adapter = adapter
        self._transport = transport
        self._request_tx_enabled = request_tx_enabled
        self._status_max_age_sec = status_max_age_sec
        self._session_id = session_id or secrets.randbits(62) or 1
        self._sequence = 0
        self._px4_boot_nonce: Optional[int] = None
        self._flight_session_id = 0
        self.last_reason = "awaiting_px4_landing_status"
        self.evidence_sent = 0
        self.last_target_rad_ned: Optional[float] = None

    # -- the one decision this node makes -------------------------------------------------------

    def consume_guidance(self, raw_json: str, now_monotonic_sec: float) -> None:
        try:
            command = json.loads(raw_json)
        except (TypeError, ValueError):
            command = None

        status = self._read_status(now_monotonic_sec)

        if status is None:
            self._withhold("px4_landing_status_missing")
            return

        if not status.usable:
            self._withhold("px4_landing_status_unusable")
            return

        if not status.landing_eligible:
            # PX4's own answer, reported as PX4's own token so an operator can
            # tell "this flight has not taken off yet" from "this node has no
            # status at all". The state token comes from PX4, not from here.
            self._withhold(f"flight_not_eligible_state_{status.state}")
            return

        if not self._status_is_fresh(status, now_monotonic_sec):
            self._withhold("px4_landing_status_stale")
            return

        # The adapter is handed the same shape the Phase 3 bridge hands it,
        # built from the Phase 5 status instead of the Phase 3 one. The
        # `handoff_eligible` field is left false on purpose: this is not a
        # handoff, and repurposing the Phase 3 handoff flag for the Phase 5
        # eligibility would make the two contracts indistinguishable to
        # anything reading a status later.
        adapter_status = Px4HeadingStatus(
            px4_boot_nonce=status.px4_boot_nonce,
            vehicle_heading_rad_ned=status.vehicle_heading_rad_ned,
            vehicle_heading_timestamp=status.vehicle_heading_timestamp,
            protocol_version=status.protocol_version,
            received_monotonic_sec=status.received_monotonic_sec,
            handoff_eligible=False,
        )

        result = self._adapter.adapt(
            command, adapter_status, self._session_id, self._sequence + 1, now_monotonic_sec)
        self.last_reason = result.reason

        if result.request is None:
            return

        if not self._request_tx_enabled:
            self.last_reason = "request_tx_disabled"
            return

        # `used_cached_advice` is the adapter's retained target under a
        # high-edge-risk frame. It is still a target the adapter authorized
        # from fresh evidence within this eligible window, so it is sent; what
        # is forbidden is carrying it *across* a window boundary, which
        # `_withhold` performs.
        #
        # Two of the fields below are this node's rather than the adapter's,
        # because they describe *this transmission* and the adapter produced its
        # request for an earlier one:
        #
        #   * `sequence` is allocated here, per send, and never a number the
        #     adapter happened to store. On the retained-target path the
        #     adapter returns a request it built earlier, carrying the sequence
        #     of the message that built it; re-sending that number would put the
        #     same sequence on the wire twice, and PX4 refuses a repeat by
        #     design -- so a retained target that is otherwise authorized would
        #     be discarded as a replay. Numbering the send, not the request,
        #     keeps the adapter's retention limit exactly as it was: how long a
        #     target may be *retained* is still the adapter's rule, and this
        #     changes only how the retained target is labelled.
        #
        #   * `vehicle_heading_timestamp` is the PX4 heading sample this
        #     decision rests on, which is the one on the status being acted on
        #     now. A retained target is an absolute ground heading, so carrying
        #     it forward changes what the aircraft would be steered to not at
        #     all; what must not be carried forward is a claim about which
        #     heading sample authorized it. PX4 ages exactly that claim.
        wire_sequence = self._sequence + 1
        self._transport.send_evidence(
            px4_boot_nonce=result.request.px4_boot_nonce,
            flight_session_id=self._flight_session_id,
            sender_session_id=result.request.sender_session_id,
            sequence=wire_sequence,
            vehicle_heading_timestamp=status.vehicle_heading_timestamp,
            target_ground_heading_rad_ned=result.request.target_ground_heading_rad_ned,
            relative_ttl_us=result.request.relative_ttl_us,
            protocol_version=result.request.protocol_version,
        )
        self._sequence = wire_sequence
        self.evidence_sent += 1
        self.last_target_rad_ned = result.request.target_ground_heading_rad_ned

    # -- helpers --------------------------------------------------------------------------------

    def _read_status(self, now_monotonic_sec: float) -> Optional[Phase5LandingStatus]:
        """The newest status, with every boundary it implies already settled.

        Both paths that read the status go through here -- the send path and
        the observation the status timer publishes -- because both have to act
        on what the status says about the life of the window. Reading it in one
        place is what keeps those two from disagreeing about whether a retained
        target is still this flight's.
        """

        return self._settle_status_boundaries(self._transport.poll_status(now_monotonic_sec))

    def _settle_status_boundaries(self, status: Optional[Phase5LandingStatus]) -> Optional[Phase5LandingStatus]:
        """Every way the eligible window can end, settled on the status that arrived.

        Three of them exist, and none of them needs a guidance frame to be
        noticed: a PX4 boot change, a flight session this node is not bound to
        (a new armed session, or the end of the old one), and a status that
        reports the flight ineligible or unusable. Handling them only where
        guidance is consumed would leave the adapter holding a target across
        the whole gap, and the next landing would re-send it stamped with the
        new flight session -- a heading formed for one flight, presented as the
        next one's first post-landed evidence.

        The cache is the thing that has to go, and it goes on the *observation*
        path too. A disarm, a mode exit or a go-around may arrive between two
        guidance frames, and the frame that follows belongs to a different
        window than the target being held.
        """

        status = self._rebind_on_boot_change(status)
        if status is None:
            return None

        # A non-zero session that is not the one this node is bound to: the flight
        # the retained target was authorized for is over. Zero is not treated as a
        # change of its own, because a disarmed status is already ineligible and the
        # branch below clears on that; and because a node that has not yet seen its
        # first status is bound to nothing, which is not a boundary it crossed.
        if self._flight_session_id != 0 and status.armed_session_id != self._flight_session_id:
            self._adapter.withdraw_cached_advice()
            self.last_reason = "px4_flight_session_changed"
        if status.armed_session_id != self._flight_session_id:
            self._flight_session_id = status.armed_session_id

        if not status.usable or not status.landing_eligible:
            self._adapter.withdraw_cached_advice()

        return status

    def _rebind_on_boot_change(self, status: Optional[Phase5LandingStatus]) -> Optional[Phase5LandingStatus]:
        """A new PX4 boot invalidates the session, the sequence and the cache.

        Detected from the status rather than from a timeout: a boot change is
        observable the moment the new handshake arrives, and waiting for the
        old one to age out would leave this node sending a sequence PX4 has
        already discarded.
        """

        if status is None:
            return None
        if self._px4_boot_nonce is not None and status.px4_boot_nonce != self._px4_boot_nonce:
            self._adapter.withdraw_cached_advice()
            self._session_id = secrets.randbits(62) or 1
            self._sequence = 0
            self._flight_session_id = 0
            self.last_reason = "px4_rebooted"
        self._px4_boot_nonce = status.px4_boot_nonce
        return status

    def _status_is_fresh(self, status: Phase5LandingStatus, now_monotonic_sec: float) -> bool:
        bound = self._status_max_age_sec
        if not isinstance(bound, (int, float)) or bound != bound or bound <= 0.0:
            return False
        if not isinstance(now_monotonic_sec, (int, float)) or now_monotonic_sec != now_monotonic_sec:
            return False
        received = status.received_monotonic_sec
        if now_monotonic_sec < received:
            return False
        return now_monotonic_sec - received <= bound

    def _withhold(self, reason: str) -> None:
        """Stop steering *and* drop anything the adapter was retaining."""

        self._adapter.withdraw_cached_advice()
        self.last_reason = reason

    def operator_observation(self, now_monotonic_sec: float) -> dict:
        """The read-only operator view: what PX4 last published, and how long ago it arrived.

        This is a *separate* method from ``status_observation`` and is published on a separate
        topic, for a reason that is structural rather than stylistic. ``status_observation`` is
        the bridge's own decision record -- why it withheld, which session it is bound to, what it
        last sent -- and the heading gate reads it to corroborate the PX4 status. Folding PX4's
        geometry, rollout and disarm records into that same document would put two different
        authorities' claims in one place, and the next reader to consume that document could not
        tell which fields the bridge decided and which it merely relayed.

        Nothing here can change a decision. The transport collects these messages where it drains
        the socket and consumes them nowhere; this method reads the collection and adds no state.
        The age it reports is measured against ``now_monotonic_sec`` -- a reading on this machine's
        clock -- and never against the PX4 hrt timestamps carried inside the samples, which are a
        different clock whose difference from this one is an offset rather than an age.
        """

        return {
            "received_monotonic_sec": now_monotonic_sec,
            "operator_messages": self._transport.operator_status(now_monotonic_sec),
        }

    def status_observation(self, now_monotonic_sec: float) -> dict:
        # The same read the send path makes, boundaries included. This is not
        # only a report: the status timer is the one thing guaranteed to run
        # while no guidance frame is arriving, so it is where a disarm, a mode
        # exit or a new armed session is first seen. A window that ended between
        # two frames has to be closed here, or the retained target waits for the
        # next landing with nothing left to notice it had gone.
        status = self._read_status(now_monotonic_sec)
        return {
            "request_tx_enabled": self._request_tx_enabled,
            "bridge_reason": self.last_reason,
            "sender_session_id": self._session_id,
            "last_sequence": self._sequence,
            "evidence_sent": self.evidence_sent,
            "last_target_rad_ned": self.last_target_rad_ned,
            "px4_status_present": status is not None,
            "px4_boot_nonce": status.px4_boot_nonce if status else None,
            "px4_armed_session_id": status.armed_session_id if status else None,
            "px4_landing_eligible": status.landing_eligible if status else False,
            "px4_state": status.state if status else None,
            "px4_heading_timestamp": status.vehicle_heading_timestamp if status else None,
            "px4_status_age_sec": (
                now_monotonic_sec - status.received_monotonic_sec if status else None
            ),
        }


class Phase5LandingHeadingBridgeNode:
    def __init__(self) -> None:
        # Serialize socket/cache access; take the clock only after acquiring the lock.
        self._bridge_lock = threading.Lock()
        config = AdapterConfig(
            calibrated_yaw_sign=int(rospy.get_param("~calibrated_yaw_sign", 0)),
            max_visual_correction_deg=_numeric_param("~max_visual_correction_deg", 12.0),
            heading_status_max_age_sec=_numeric_param("~heading_status_max_age_sec", 0.25),
            cached_advice_timeout_sec=_numeric_param("~cached_advice_timeout_sec", 0.60),
            relative_ttl_us=int(rospy.get_param("~relative_ttl_us", 150000)),
            aligned_correction_tolerance_deg=_numeric_param("~aligned_correction_tolerance_deg", 1.0),
        )
        transport = Phase5LandingMavlinkTransport(
            rospy.get_param("~mavlink_tx_endpoint", "udp://127.0.0.1:14581"),
            rospy.get_param("~mavlink_rx_endpoint", "udp://127.0.0.1:14541"),
            rospy.get_param("~dialect_xml", ""),
            target_system=int(rospy.get_param("~target_system", 1)),
            target_component=int(rospy.get_param("~target_component", 1)),
        )
        self._bridge = Phase5LandingHeadingBridge(
            SemanticAdapter(config), transport,
            request_tx_enabled=bool(rospy.get_param("~request_tx_enabled", False)),
            status_max_age_sec=_numeric_param("~handoff_status_max_age_sec", 0.5),
        )
        self._status_pub = rospy.Publisher("~status", String, queue_size=1)
        # The operator's read-only view, on a topic of its own. It is republished on the same
        # timer as the status so that the reported ages keep advancing when PX4 goes quiet: a
        # view that is only written when something arrives cannot show that nothing is arriving.
        self._operator_status_pub = rospy.Publisher("~operator_status", String, queue_size=1)
        self._guidance_topic = str(rospy.get_param(
            "~guidance_command_topic", "/phase5/landing_heading_gate/gated_guidance_command"
        ))
        rospy.Subscriber(self._guidance_topic, String, self._guidance_callback, queue_size=1)
        # Read-only mirror of the upstream gate's own status. It is used for a
        # single throttled log line and for nothing else: it can never enable a
        # transmit, and the payload is not able to create a request.
        self._gate_status_topic = str(rospy.get_param(
            "~gate_status_topic", "/phase5/phase5_landing_heading_gate/status"
        ))
        self._last_gate_reason = None
        rospy.Subscriber(self._gate_status_topic, String, self._gate_status_callback, queue_size=1)
        rospy.Timer(rospy.Duration(0.1), self._publish_status)
        rospy.loginfo(
            "phase5_landing_heading_bridge: gated guidance=%s gate status=%s",
            self._guidance_topic, self._gate_status_topic,
        )

    def _guidance_callback(self, msg: String) -> None:
        # `msg` is the gate output, i.e. already gated upstream. This node adds
        # no second gate: it must never see ungated guidance at all.
        with self._bridge_lock:
            self._bridge.consume_guidance(msg.data, time.monotonic())

    def _gate_status_callback(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except (TypeError, ValueError):
            rospy.logwarn_throttle(5.0, "phase5 landing heading gate status is not valid JSON")
            return
        if not isinstance(payload, dict):
            return
        reason = payload.get("reason")
        if reason != self._last_gate_reason:
            self._last_gate_reason = reason
            rospy.loginfo(
                "phase5 landing heading gate: %s (%s) open=%s",
                reason, payload.get("reason_text"), payload.get("gate_open"),
            )

    def _publish_status(self, _event: rospy.timer.TimerEvent) -> None:
        with self._bridge_lock:
            now = time.monotonic()
            payload = self._bridge.status_observation(now)
            # Prevent another callback stamping the cache after this observation's clock.
            operator = self._bridge.operator_observation(now)
        self._status_pub.publish(String(json.dumps(payload, sort_keys=True)))
        self._operator_status_pub.publish(String(json.dumps(operator, sort_keys=True)))


def main() -> None:
    rospy.init_node("phase5_landing_heading_bridge")
    Phase5LandingHeadingBridgeNode()
    rospy.spin()


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""ROS wrapper around the pure Phase 5 handoff gate.

Node ``phase5_landing_heading_gate``.  It subscribes the Phase 5 guidance
command, the Phase 3 ground alignment bridge status, and the Phase 5 bridge
status; republishes the guidance payload byte-for-byte onto the gated topic
*only* while the pure :mod:`phase5_heading_gate` decision is open; and publishes
its own JSON status for observability.

Two read-only inputs, because one of them cannot answer the question alone.  The
Phase 3 status is where the takeoff handoff is observed, but the Phase 3 bridge
caches and re-publishes it on a timer, so its receipt time only ever proves the
publisher is alive.  The Phase 5 bridge status carries the age the Phase 5
transport measured when it parsed a real PX4 frame - a value a re-delivered
Phase 3 payload cannot reset - and the PX4 boot nonce that status belongs to.
Both are passed to the pure module verbatim; this node decides nothing.  See the
module docstring of :mod:`phase5_heading_gate` for the full mechanism.

There is no path in this node that publishes guidance without going through the
pure decision module: the republish happens inside the guidance callback and
only under ``gate.evaluate(...).open``.  While the gate is closed nothing is
published at all - no empty, no synthetic, no "unavailable" message - so the
Phase 5 bridge simply starves, which is the fail-closed outcome.

Why the gate exists: PX4's ``GroundAlignment::acceptRequest()`` pins the FIRST
sender's session id, so a Phase 5 request that arrives before the Phase 3
handoff would abort Phase 3 alignment with ``REASON_REQUEST_INVALID``.  See the
module docstring of :mod:`phase5_heading_gate` for the full mechanism.
"""

from __future__ import annotations

import json
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parent))

import rospy
from std_msgs.msg import Bool, String

from phase5_heading_gate import GateConfig, Phase5HeadingGate, reason_text, reason_token


STATUS_PUBLISH_PERIOD_SEC = 0.1


def _numeric_param(name: str, default: float) -> float:
    """Same convention as the Phase 3 nodes: bad input becomes NaN, not a repair."""

    value = rospy.get_param(name, default)
    if isinstance(value, bool):
        return float("nan")
    try:
        value = float(value)
    except (TypeError, ValueError):
        return float("nan")
    return value


class Phase5LandingHeadingGateNode:
    def __init__(self) -> None:
        self._gate = Phase5HeadingGate(
            GateConfig(
                handoff_status_max_age_sec=_numeric_param("~handoff_status_max_age_sec", 0.5),
                px4_status_max_age_sec=_numeric_param("~px4_status_max_age_sec", 0.5),
            )
        )
        self._guidance_topic = str(rospy.get_param(
            "~guidance_command_topic", "/phase5/takeoff_heading_guidance/guidance_command"
        ))
        self._phase3_status_topic = str(rospy.get_param(
            "~phase3_status_topic", "/phase3_ground_alignment_bridge/status"
        ))
        self._px4_status_topic = str(rospy.get_param(
            "~px4_status_topic", "/phase5/phase5_landing_heading_bridge/status"
        ))
        self._gated_topic = str(rospy.get_param(
            "~gated_guidance_command_topic", "/phase5/landing_heading_gate/gated_guidance_command"
        ))
        self._last_published_count = 0
        self._blocked_count = 0

        self._gated_pub = rospy.Publisher(self._gated_topic, String, queue_size=1)
        self._status_pub = rospy.Publisher("~status", String, queue_size=1)
        rospy.Subscriber(self._guidance_topic, String, self._guidance_callback, queue_size=1)
        rospy.Subscriber(self._phase3_status_topic, String, self._phase3_status_callback, queue_size=1)
        rospy.Subscriber(self._px4_status_topic, String, self._px4_status_callback, queue_size=1)
        # Operator escape hatch: it can only close the gate, never open it.
        rospy.Subscriber("~reset", Bool, self._reset_callback, queue_size=1)
        rospy.Timer(rospy.Duration(STATUS_PUBLISH_PERIOD_SEC), self._publish_status)
        rospy.loginfo(
            "phase5_landing_heading_gate: guidance=%s phase3_status=%s px4_status=%s gated=%s",
            self._guidance_topic, self._phase3_status_topic, self._px4_status_topic,
            self._gated_topic,
        )

    def _phase3_status_callback(self, msg: String) -> None:
        self._gate.observe_status(msg.data, time.monotonic())

    def _px4_status_callback(self, msg: String) -> None:
        self._gate.observe_px4_status(msg.data, time.monotonic())

    def _reset_callback(self, msg: Bool) -> None:
        if msg.data:
            self._gate.reset()
            rospy.logwarn("phase5_landing_heading_gate: gate reset; awaiting a new handoff observation")

    def _guidance_callback(self, msg: String) -> None:
        """Forward the exact payload, at the guidance topic's own rate, if open."""

        if not self._gate.evaluate(time.monotonic()).open:
            self._blocked_count += 1
            return
        self._gated_pub.publish(msg)
        self._last_published_count += 1

    def _publish_status(self, _event: rospy.timer.TimerEvent) -> None:
        now = time.monotonic()
        decision = self._gate.evaluate(now)
        payload = {
            "gate_open": decision.open,
            "reason": reason_token(decision.reason),
            "reason_text": reason_text(decision.reason),
            "status_age_sec": self._gate.status_age_sec(now),
            "handoff_observed": decision.handoff_observed,
            "handoff_observed_at": decision.handoff_observed_at,
            "latched_boot_nonce": decision.latched_boot_nonce,
            "px4_status_age_sec": decision.px4_status_age_sec,
            "guidance_command_topic": self._guidance_topic,
            "gated_guidance_command_topic": self._gated_topic,
            "phase3_status_topic": self._phase3_status_topic,
            "px4_status_topic": self._px4_status_topic,
            "forwarded_count": self._last_published_count,
            "withheld_count": self._blocked_count,
        }
        self._status_pub.publish(String(json.dumps(payload, sort_keys=True)))


def main() -> None:
    rospy.init_node("phase5_landing_heading_gate")
    Phase5LandingHeadingGateNode()
    rospy.spin()


if __name__ == "__main__":
    main()

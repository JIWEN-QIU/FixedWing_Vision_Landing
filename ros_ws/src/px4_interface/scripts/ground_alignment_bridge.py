#!/usr/bin/env python3
"""ROS node joining frozen Phase 2 GuidanceCommand to custom MAVLink only."""

from __future__ import annotations

import json
from dataclasses import replace
import math
from pathlib import Path
import secrets
import sys
import time
from typing import Any, Optional

sys.path.insert(0, str(Path(__file__).resolve().parent))

import rospy
from std_msgs.msg import String

from ground_alignment_mavlink import GroundAlignmentMavlinkTransport
from semantic_adapter import AdapterConfig, Px4HeadingStatus, SemanticAdapter


class GroundAlignmentBridge:
    """Small controller with custom MAVLink requests only by default."""

    def __init__(self, adapter: SemanticAdapter, transport: Any, session_id: Optional[int] = None,
                 enable_gcs_heartbeat: bool = False, stale_guidance_hold_sec: float = 0.60,
                 request_tx_enabled: bool = True) -> None:
        self._adapter = adapter
        self._transport = transport
        self._session_id = session_id or secrets.randbits(63) or 1
        self._sequence = 0
        self._px4_boot_nonce: Optional[int] = None
        self._handoff_complete = False
        self._enable_gcs_heartbeat = enable_gcs_heartbeat
        self._request_tx_enabled = request_tx_enabled
        self._stale_guidance_hold_sec = stale_guidance_hold_sec
        self._last_authorized_request = None
        self._last_authorized_at: Optional[float] = None
        self.last_reason = "awaiting_px4_heading_status"

    def _maintain_transport_liveness(self, now_monotonic_sec: float) -> None:
        """Permit the transport's rate-limited MAVLink heartbeat, if provided."""

        heartbeat = getattr(self._transport, "send_heartbeat_if_due", None)
        if self._enable_gcs_heartbeat and callable(heartbeat):
            heartbeat(now_monotonic_sec)

    def consume_guidance(self, raw_json: str, now_monotonic_sec: float) -> None:
        try:
            command = json.loads(raw_json)
        except (TypeError, ValueError):
            command = None
        self._maintain_transport_liveness(now_monotonic_sec)
        status = self._transport.poll_status(now_monotonic_sec)

        if status is not None:
            if self._px4_boot_nonce is not None and status.px4_boot_nonce != self._px4_boot_nonce:
                # A PX4 reboot invalidates both nonce and replay window. Start
                # a new sender session only after observing the new handshake.
                self._adapter.withdraw_cached_advice()
                self._session_id = secrets.randbits(63) or 1
                self._sequence = 0
                self._handoff_complete = False
                self._last_authorized_request = None
                self._last_authorized_at = None

            self._px4_boot_nonce = status.px4_boot_nonce

            if status.handoff_eligible:
                self._adapter.withdraw_cached_advice()
                self._handoff_complete = True
                self._last_authorized_request = None
                self._last_authorized_at = None
                self.last_reason = "px4_handoff_eligible"
                return

        if self._handoff_complete:
            self.last_reason = "px4_handoff_complete"
            return

        result = self._adapter.adapt(command, status, self._session_id, self._sequence + 1, now_monotonic_sec)
        self.last_reason = result.reason
        if result.request is not None and not result.used_cached_advice:
            if not self._request_tx_enabled:
                self.last_reason = "request_tx_disabled"
                return
            self._transport.send_request(result.request)
            self._sequence += 1
            self._last_authorized_request = result.request
            self._last_authorized_at = now_monotonic_sec
            return

        # A vision frame marked stale and a high-edge-risk frame are never
        # allowed to create or alter a target.  They may only renew the most
        # recent target that was authorized from fresh, stable evidence.  The
        # absolute wall-clock cap prevents an input outage from becoming an
        # indefinite PX4 ownership lease.
        stale_frame = (
            isinstance(command, dict)
            and command.get("availability_reason") == "vision_observation_stale"
        )
        may_hold = result.used_cached_advice or (
            stale_frame and result.reason == "guidance_unavailable"
        )
        if self._request_tx_enabled and may_hold and self._hold_is_usable(status, now_monotonic_sec):
            renewed = replace(
                self._last_authorized_request,
                vehicle_heading_timestamp=status.vehicle_heading_timestamp,
                sequence=self._sequence + 1,
            )
            self._transport.send_request(renewed)
            self._sequence += 1
            self.last_reason = "retained_target_heartbeat"

    def _hold_is_usable(self, status: Optional[Px4HeadingStatus], now: float) -> bool:
        if (
            self._last_authorized_request is None
            or self._last_authorized_at is None
            or status is None
            or not isinstance(self._stale_guidance_hold_sec, (int, float))
            or not math.isfinite(self._stale_guidance_hold_sec)
            or self._stale_guidance_hold_sec <= 0.0
            or now < self._last_authorized_at
            or now - self._last_authorized_at > self._stale_guidance_hold_sec
        ):
            return False
        return status.px4_boot_nonce == self._last_authorized_request.px4_boot_nonce

    def status_observation(self, now_monotonic_sec: float) -> dict[str, object]:
        self._maintain_transport_liveness(now_monotonic_sec)
        status = self._transport.poll_status(now_monotonic_sec)
        return {
            "heartbeat_enabled": self._enable_gcs_heartbeat,
            "request_tx_enabled": self._request_tx_enabled,
            "bridge_reason": self.last_reason,
            "sender_session_id": self._session_id,
            "last_sequence": self._sequence,
            "px4_status_present": status is not None,
            "px4_boot_nonce": status.px4_boot_nonce if status else None,
            "px4_handoff_eligible": status.handoff_eligible if status else False,
            # Diagnostic mirror of PX4-owned status.  These fields are never
            # fed into SemanticAdapter or emitted in a request.
            "px4_acknowledgment": status.acknowledgment if status else None,
            "px4_state": status.state if status else None,
            "px4_reason": status.reason if status else None,
            "px4_accepted_sender_session_id": status.accepted_sender_session_id if status else None,
            "px4_accepted_sequence": status.accepted_sequence if status else None,
        }


def _numeric_param(name: str, default: float) -> float:
    value = rospy.get_param(name, default)
    try:
        return float(value)
    except (TypeError, ValueError):
        return float("nan")


class GroundAlignmentBridgeNode:
    def __init__(self) -> None:
        config = AdapterConfig(
            calibrated_yaw_sign=int(rospy.get_param("~calibrated_yaw_sign", 0)),
            max_visual_correction_deg=_numeric_param("~max_visual_correction_deg", 12.0),
            heading_status_max_age_sec=_numeric_param("~heading_status_max_age_sec", 0.25),
            cached_advice_timeout_sec=_numeric_param("~cached_advice_timeout_sec", 0.20),
            relative_ttl_us=int(rospy.get_param("~relative_ttl_us", 150000)),
            aligned_correction_tolerance_deg=_numeric_param("~aligned_correction_tolerance_deg", 1.0),
        )
        transport = GroundAlignmentMavlinkTransport(
            rospy.get_param("~mavlink_tx_endpoint", "udp://127.0.0.1:14580"),
            rospy.get_param("~mavlink_rx_endpoint", "udp://127.0.0.1:14540"),
            rospy.get_param("~dialect_xml", ""),
            target_system=int(rospy.get_param("~target_system", 1)),
            target_component=int(rospy.get_param("~target_component", 1)),
        )
        self._bridge = GroundAlignmentBridge(
            SemanticAdapter(config), transport,
            enable_gcs_heartbeat=bool(rospy.get_param("~enable_gcs_heartbeat", False)),
            stale_guidance_hold_sec=_numeric_param("~stale_guidance_hold_sec", 0.60),
            request_tx_enabled=bool(rospy.get_param("~request_tx_enabled", False)),
        )
        self._status_pub = rospy.Publisher("~status", String, queue_size=1)
        guidance_topic = rospy.get_param(
            "~guidance_command_topic", "/phase2/takeoff_heading_guidance/guidance_command"
        )
        rospy.Subscriber(guidance_topic, String, self._guidance_callback, queue_size=1)
        rospy.Timer(rospy.Duration(0.1), self._publish_status)

    def _guidance_callback(self, msg: String) -> None:
        self._bridge.consume_guidance(msg.data, time.monotonic())

    def _publish_status(self, _event: rospy.timer.TimerEvent) -> None:
        payload = self._bridge.status_observation(time.monotonic())
        self._status_pub.publish(String(json.dumps(payload, sort_keys=True)))


def main() -> None:
    rospy.init_node("phase3_ground_alignment_bridge")
    GroundAlignmentBridgeNode()
    rospy.spin()


if __name__ == "__main__":
    main()

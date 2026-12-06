#!/usr/bin/env python3
"""Bridge lifecycle tests for the PX4-owned Phase 3 handshake."""

from pathlib import Path
import sys
import unittest


SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPTS))

from ground_alignment_bridge import GroundAlignmentBridge  # noqa: E402
from semantic_adapter import AdapterConfig, Px4HeadingStatus, SemanticAdapter  # noqa: E402


def command():
    return ('{"schema_version":2,"available":true,"availability_reason":"ok",'
            '"visual_correction_deg":1.0,"correction_units":"degrees",'
            '"positive_correction_convention":"rightward_image_alignment_correction",'
            '"target":"reduce_runway_heading_error_to_zero","freshness":"fresh",'
            '"stability":"stable","lateral_edge_risk":"none"}')


def high_risk_command():
    return command().replace('"visual_correction_deg":1.0', '"visual_correction_deg":-12.0').replace(
        '"lateral_edge_risk":"none"', '"lateral_edge_risk":"high"'
    )


def stale_command():
    return command().replace('"available":true', '"available":false').replace(
        '"availability_reason":"ok"', '"availability_reason":"vision_observation_stale"'
    ).replace('"freshness":"fresh"', '"freshness":"stale"')


class FakeTransport:
    def __init__(self, statuses):
        self.statuses = list(statuses)
        self.sent = []
        self.heartbeat_ticks = []

    def send_heartbeat_if_due(self, now):
        self.heartbeat_ticks.append(now)

    def poll_status(self, _now):
        return self.statuses.pop(0) if self.statuses else None

    def send_request(self, request):
        self.sent.append(request)


def status(nonce, handoff_eligible=False):
    return Px4HeadingStatus(nonce, 0.0, 1_000_000, received_monotonic_sec=10.0,
                            handoff_eligible=handoff_eligible)


class GroundAlignmentBridgeTest(unittest.TestCase):
    def test_nonce_change_starts_new_sender_session_and_sequence(self):
        transport = FakeTransport([status(10), status(20)])
        bridge = GroundAlignmentBridge(SemanticAdapter(AdapterConfig(calibrated_yaw_sign=1)), transport, session_id=99)
        bridge.consume_guidance(command(), 10.1)
        bridge.consume_guidance(command(), 10.1)
        self.assertEqual(len(transport.sent), 2)
        self.assertEqual(transport.sent[0].sequence, 1)
        self.assertEqual(transport.sent[1].sequence, 1)
        self.assertNotEqual(transport.sent[0].sender_session_id, transport.sent[1].sender_session_id)
        self.assertEqual(transport.sent[1].px4_boot_nonce, 20)

    def test_handoff_stops_new_requests_and_clears_execution_path(self):
        transport = FakeTransport([status(10, handoff_eligible=True)])
        bridge = GroundAlignmentBridge(SemanticAdapter(AdapterConfig(calibrated_yaw_sign=1)), transport, session_id=99)
        bridge.consume_guidance(command(), 10.1)
        bridge.consume_guidance(command(), 10.2)
        self.assertEqual(transport.sent, [])
        self.assertEqual(bridge.last_reason, "px4_handoff_complete")

    def test_high_risk_heartbeats_prior_authorized_target_with_a_new_sequence(self):
        transport = FakeTransport([
            status(10),
            Px4HeadingStatus(10, 0.0, 1_000_001, received_monotonic_sec=10.10),
        ])
        bridge = GroundAlignmentBridge(SemanticAdapter(AdapterConfig(calibrated_yaw_sign=1)), transport, session_id=99)

        bridge.consume_guidance(command(), 10.1)
        original = transport.sent[0]
        bridge.consume_guidance(high_risk_command(), 10.15)

        self.assertEqual(bridge.last_reason, "retained_target_heartbeat")
        self.assertEqual(len(transport.sent), 2)
        self.assertEqual(transport.sent[1].sequence, 2)
        self.assertEqual(transport.sent[1].target_ground_heading_rad_ned, original.target_ground_heading_rad_ned)
        self.assertEqual(bridge.status_observation(10.15)["last_sequence"], 2)

    def test_one_stale_vision_result_heartbeats_only_the_prior_authorized_target(self):
        transport = FakeTransport([
            status(10),
            Px4HeadingStatus(10, 0.0, 1_000_001, received_monotonic_sec=10.10),
        ])
        bridge = GroundAlignmentBridge(SemanticAdapter(AdapterConfig(calibrated_yaw_sign=1)), transport, session_id=99)

        bridge.consume_guidance(command(), 10.1)
        original = transport.sent[0]
        bridge.consume_guidance(stale_command(), 10.2)

        self.assertEqual(bridge.last_reason, "retained_target_heartbeat")
        self.assertEqual(len(transport.sent), 2)
        self.assertEqual(transport.sent[1].sequence, 2)
        self.assertEqual(transport.sent[1].target_ground_heading_rad_ned, original.target_ground_heading_rad_ned)
        self.assertEqual(transport.sent[1].vehicle_heading_timestamp, 1_000_001)

    def test_hold_expires_without_a_new_fresh_authorization(self):
        transport = FakeTransport([
            status(10),
            Px4HeadingStatus(10, 0.0, 1_000_001, received_monotonic_sec=10.70),
        ])
        bridge = GroundAlignmentBridge(
            SemanticAdapter(AdapterConfig(calibrated_yaw_sign=1)), transport,
            session_id=99, stale_guidance_hold_sec=0.60,
        )

        bridge.consume_guidance(command(), 10.1)
        bridge.consume_guidance(stale_command(), 10.71)

        self.assertEqual(bridge.last_reason, "guidance_unavailable")
        self.assertEqual(len(transport.sent), 1)

    def test_status_timer_does_not_emit_gcs_heartbeat_by_default(self):
        transport = FakeTransport([])
        bridge = GroundAlignmentBridge(SemanticAdapter(AdapterConfig(calibrated_yaw_sign=0)), transport, session_id=99)

        observation = bridge.status_observation(10.1)

        self.assertEqual(transport.heartbeat_ticks, [])
        self.assertEqual(transport.sent, [])
        self.assertFalse(observation["px4_status_present"])

    def test_status_observation_exposes_px4_state_machine_diagnostics_read_only(self):
        observed = status(10)
        observed = Px4HeadingStatus(
            **{**observed.__dict__, "acknowledgment": 1, "state": 2, "reason": 0,
               "accepted_sender_session_id": 99, "accepted_sequence": 7}
        )
        bridge = GroundAlignmentBridge(
            SemanticAdapter(AdapterConfig(calibrated_yaw_sign=1)), FakeTransport([observed]), session_id=99
        )
        observation = bridge.status_observation(10.1)
        self.assertEqual(observation["px4_acknowledgment"], 1)
        self.assertEqual(observation["px4_state"], 2)
        self.assertEqual(observation["px4_reason"], 0)
        self.assertEqual(observation["px4_accepted_sender_session_id"], 99)
        self.assertEqual(observation["px4_accepted_sequence"], 7)

    def test_explicit_heartbeat_opt_in_keeps_no_execution_request(self):
        transport = FakeTransport([])
        bridge = GroundAlignmentBridge(
            SemanticAdapter(AdapterConfig(calibrated_yaw_sign=0)), transport,
            session_id=99, enable_gcs_heartbeat=True,
        )

        bridge.status_observation(10.1)

        self.assertEqual(transport.heartbeat_ticks, [10.1])
        self.assertEqual(transport.sent, [])

    def test_receive_only_hardware_gate_never_sends_or_retains_a_request(self):
        transport = FakeTransport([status(10), status(10)])
        bridge = GroundAlignmentBridge(
            SemanticAdapter(AdapterConfig(calibrated_yaw_sign=1)), transport,
            session_id=99, request_tx_enabled=False,
        )

        bridge.consume_guidance(command(), 10.1)
        bridge.consume_guidance(stale_command(), 10.2)
        observation = bridge.status_observation(10.2)

        self.assertEqual(transport.sent, [])
        self.assertEqual(observation["last_sequence"], 0)
        self.assertFalse(observation["request_tx_enabled"])


if __name__ == "__main__":
    unittest.main()

#!/usr/bin/env python3
"""Wire-level guard for the project custom MAVLink request transport."""

from pathlib import Path
import sys
import unittest
from unittest.mock import patch


SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPTS))

from ground_alignment_mavlink import (  # noqa: E402
    HEARTBEAT_PERIOD_SEC,
    REQUEST_MESSAGE_NAME,
    STATUS_MESSAGE_NAME,
    _load_project_dialect,
    _message_matches_target,
    _parse_udp_endpoint,
)
from ground_alignment_mavlink import GroundAlignmentMavlinkTransport  # noqa: E402


ROOT = Path(__file__).resolve().parents[4]
DIALECT_XML = ROOT / "PX4-Autopilot/src/modules/mavlink/mavlink/message_definitions/v1.0/development.xml"


class GroundAlignmentMavlinkTest(unittest.TestCase):
    def test_endpoint_is_dedicated_udp_not_a_mavros_topic(self):
        self.assertEqual(_parse_udp_endpoint("udp://127.0.0.1:14540"), ("127.0.0.1", 14540))
        with self.assertRaises(ValueError):
            _parse_udp_endpoint("/mavros/setpoint_raw/local")

    def test_checkout_dialect_has_only_the_custom_request_status_contract(self):
        dialect = _load_project_dialect(DIALECT_XML)
        self.assertTrue(hasattr(dialect.MAVLink, "ground_alignment_request_send"))
        self.assertEqual(REQUEST_MESSAGE_NAME, "GROUND_ALIGNMENT_REQUEST")
        self.assertEqual(STATUS_MESSAGE_NAME, "GROUND_ALIGNMENT_STATUS")
        message = dialect.MAVLink_ground_alignment_request_message(
            1, 2, 3, 4, 0.5, 100000, 1, 1, 1, 0, 0, 1, 0, 0, 1, 1
        )
        fields = message.to_dict()
        self.assertIn("target_ground_heading_rad_ned", fields)
        self.assertNotIn("visual_correction_deg", fields)
        self.assertNotIn("heading_error_deg", fields)
        self.assertIn("edge_recovery_authorized", fields)

    def test_transport_binds_companion_rx_and_sends_to_px4_listener(self):
        class FakeSocket:
            def __init__(self):
                self.bound = None
                self.connected = None

            def setsockopt(self, *_args):
                pass

            def bind(self, endpoint):
                self.bound = endpoint

            def connect(self, endpoint):
                self.connected = endpoint

            def setblocking(self, _enabled):
                pass

            def send(self, data):
                return len(data)

        fake_socket = FakeSocket()
        with patch("ground_alignment_mavlink.socket.socket", return_value=fake_socket):
            GroundAlignmentMavlinkTransport(
                "udp://127.0.0.1:14580", "udp://127.0.0.1:14540", str(DIALECT_XML)
            )
        self.assertEqual(fake_socket.bound, ("127.0.0.1", 14540))
        self.assertEqual(fake_socket.connected, ("127.0.0.1", 14580))

    def test_request_targets_are_explicitly_configured_and_checked(self):
        class FakeSocket:
            def setsockopt(self, *_args): pass
            def bind(self, _endpoint): pass
            def connect(self, _endpoint): pass
            def setblocking(self, _enabled): pass
            def send(self, data): return len(data)

        with patch("ground_alignment_mavlink.socket.socket", return_value=FakeSocket()):
            transport = GroundAlignmentMavlinkTransport(
                "udp://127.0.0.1:14580", "udp://127.0.0.1:14540", str(DIALECT_XML),
                target_system=42, target_component=7,
            )
            with self.assertRaises(ValueError):
                GroundAlignmentMavlinkTransport(
                    "udp://127.0.0.1:14580", "udp://127.0.0.1:14540", str(DIALECT_XML), target_system=0
                )
        self.assertEqual(transport._target_system, 42)
        self.assertEqual(transport._target_component, 7)

    def test_status_identity_must_match_the_configured_px4(self):
        class Message:
            def __init__(self, system, component):
                self.system = system
                self.component = component

            def get_srcSystem(self):
                return self.system

            def get_srcComponent(self):
                return self.component

        self.assertTrue(_message_matches_target(Message(42, 7), 42, 7))
        self.assertFalse(_message_matches_target(Message(41, 7), 42, 7))
        self.assertFalse(_message_matches_target(Message(42, 6), 42, 7))
        self.assertFalse(_message_matches_target(object(), 42, 7))

    def test_poll_discards_status_from_another_mavlink_identity(self):
        class FakeSocket:
            def __init__(self):
                self.calls = 0

            def setsockopt(self, *_args): pass
            def bind(self, _endpoint): pass
            def connect(self, _endpoint): pass
            def setblocking(self, _enabled): pass
            def send(self, data): return len(data)

            def recv(self, _size):
                self.calls += 1
                if self.calls == 1:
                    return b"x"
                raise BlockingIOError()

        class ForeignStatus:
            def get_type(self):
                return STATUS_MESSAGE_NAME

            def get_srcSystem(self):
                return 99

            def get_srcComponent(self):
                return 1

        class Parser:
            def parse_char(self, _byte):
                return ForeignStatus()

        with patch("ground_alignment_mavlink.socket.socket", return_value=FakeSocket()):
            transport = GroundAlignmentMavlinkTransport(
                "udp://127.0.0.1:14580", "udp://127.0.0.1:14540", str(DIALECT_XML),
                target_system=1, target_component=1,
            )
        transport._mavlink = Parser()

        self.assertIsNone(transport.poll_status(10.0))

    def test_transport_emits_only_rate_limited_standard_gcs_liveness(self):
        class FakeSocket:
            def setsockopt(self, *_args):
                pass

            def bind(self, _endpoint):
                pass

            def connect(self, _endpoint):
                pass

            def setblocking(self, _enabled):
                pass

            def send(self, data):
                return len(data)

        with patch("ground_alignment_mavlink.socket.socket", return_value=FakeSocket()):
            transport = GroundAlignmentMavlinkTransport(
                "udp://127.0.0.1:14580", "udp://127.0.0.1:14540", str(DIALECT_XML)
            )
        with patch.object(transport._mavlink, "heartbeat_send") as send_heartbeat:
            self.assertTrue(transport.send_heartbeat_if_due(10.0))
            self.assertFalse(transport.send_heartbeat_if_due(10.0 + HEARTBEAT_PERIOD_SEC - 0.01))
            self.assertTrue(transport.send_heartbeat_if_due(10.0 + HEARTBEAT_PERIOD_SEC))

        self.assertEqual(send_heartbeat.call_count, 2)
        self.assertEqual(send_heartbeat.call_args.args, (
            transport._dialect.MAV_TYPE_GCS,
            transport._dialect.MAV_AUTOPILOT_INVALID,
            0,
            0,
            transport._dialect.MAV_STATE_ACTIVE,
        ))

    def test_startup_udp_refusal_is_fail_closed_absent_status_not_callback_error(self):
        class FakeSocket:
            def setsockopt(self, *_args):
                pass

            def bind(self, _endpoint):
                pass

            def connect(self, _endpoint):
                pass

            def setblocking(self, _enabled):
                pass

            def send(self, _data):
                raise ConnectionRefusedError()

            def recv(self, _size):
                raise ConnectionRefusedError()

        with patch("ground_alignment_mavlink.socket.socket", return_value=FakeSocket()):
            transport = GroundAlignmentMavlinkTransport(
                "udp://127.0.0.1:14580", "udp://127.0.0.1:14540", str(DIALECT_XML)
            )

        self.assertEqual(transport.write(b"heartbeat"), 0)
        self.assertIsNone(transport.poll_status(10.0))

    def test_malformed_udp_frame_is_discarded_without_crashing_or_retaining_parser_state(self):
        class FakeSocket:
            def __init__(self):
                self.calls = 0

            def setsockopt(self, *_args):
                pass

            def bind(self, _endpoint):
                pass

            def connect(self, _endpoint):
                pass

            def setblocking(self, _enabled):
                pass

            def send(self, data):
                return len(data)

            def recv(self, _size):
                self.calls += 1
                if self.calls == 1:
                    return b"\x6e\x00\x11"
                raise BlockingIOError()

        fake_socket = FakeSocket()
        with patch("ground_alignment_mavlink.socket.socket", return_value=fake_socket):
            transport = GroundAlignmentMavlinkTransport(
                "udp://127.0.0.1:14580", "udp://127.0.0.1:14540", str(DIALECT_XML)
            )

        original_parser = transport._mavlink
        self.assertIsNone(transport.poll_status(10.0))
        self.assertIsNot(transport._mavlink, original_parser)


if __name__ == "__main__":
    unittest.main()

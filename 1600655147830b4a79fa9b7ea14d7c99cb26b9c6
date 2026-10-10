import unittest
from types import SimpleNamespace

from scripts.native_sdf_recovery.contracts import ContractViolation
from scripts.native_sdf_recovery.control import ControlSurface, Operation
from scripts.native_sdf_recovery.mavlink_adapter import (
    FrozenMission,
    MavlinkTimeouts,
    PassiveIncomingTimeline,
    PymavlinkSemanticTransport,
)


class FakeMav:
    def __init__(self):
        self.calls = []

    def __getattr__(self, name):
        if not name.endswith("_send"):
            raise AttributeError(name)

        def send(*args):
            self.calls.append((name, args))

        return send


class FakeConnection:
    def __init__(self, replies=()):
        self.mav = FakeMav()
        self._replies = {kind: list(items) for kind, items in replies}
        self.requests = []

    def recv_match(self, *, type, blocking, timeout):
        self.requests.append((type, blocking, timeout))
        values = self._replies.get(type, [])
        return values.pop(0) if values else None


def target_message(**fields):
    return SimpleNamespace(get_srcSystem=lambda: 1, get_srcComponent=lambda: 1, **fields)


class ControlSurfaceReadbackContractTest(unittest.TestCase):
    def test_readback_before_upload_is_rejected_by_the_frozen_mission_adapter(self):
        transport = PymavlinkSemanticTransport(FakeConnection(), target_system=1, target_component=1)

        with self.assertRaisesRegex(ContractViolation, "forbidden before"):
            ControlSurface(transport, enabled=True).readback_fixture()

    def test_readback_reuses_the_exact_payload_that_was_uploaded(self):
        class RecordingTransport:
            def __init__(self):
                self.calls = []

            def dispatch(self, operation, payload):
                self.calls.append((operation, payload))
                return payload

        payload = object()
        recording = RecordingTransport()
        control = ControlSurface(recording, enabled=True)

        control.upload_fixture(payload)
        control.readback_fixture()

        self.assertEqual(recording.calls, [(Operation.MISSION_UPLOAD, payload), (Operation.MISSION_READBACK, payload)])


class PymavlinkSemanticTransportContractTest(unittest.TestCase):
    def setUp(self):
        self.item = (0, 0, 3, 22, 1, 1, 0, 0, 0, 0, 473981425, 85472169, 0)
        self.mission = FrozenMission((self.item,), (self.item,))

    def test_heartbeat_wait_is_bounded_when_target_px4_never_replies(self):
        connection = FakeConnection()
        transport = PymavlinkSemanticTransport(connection, target_system=1, target_component=1, timeouts=MavlinkTimeouts(0.01, 2))

        with self.assertRaisesRegex(ContractViolation, "bounded receive budget"):
            transport.dispatch(Operation.HEARTBEAT, None)

        self.assertEqual([request[0] for request in connection.requests], ["HEARTBEAT", "HEARTBEAT"])
        self.assertEqual(connection.mav.calls[0][0], "heartbeat_send")

    def test_uploads_only_the_frozen_mission_items_after_px4_requests_them(self):
        connection = FakeConnection((
            ("MISSION_ACK", (SimpleNamespace(type=0), SimpleNamespace(type=0))),
            ("MISSION_REQUEST_INT", (SimpleNamespace(seq=0),)),
        ))
        transport = PymavlinkSemanticTransport(connection, target_system=1, target_component=1)

        uploaded = transport.dispatch(Operation.MISSION_UPLOAD, self.mission)

        self.assertEqual(uploaded, 1)
        self.assertEqual([name for name, _ in connection.mav.calls], ["mission_clear_all_send", "heartbeat_send", "mission_count_send", "mission_item_int_send"])

    def test_readback_returns_only_target_px4_item_tuples(self):
        connection = FakeConnection((
            ("MISSION_COUNT", (SimpleNamespace(count=1),)),
            ("MISSION_ITEM_INT", (target_message(
                mission_type=0, seq=0, frame=3, command=22, current=1, autocontinue=1,
                param1=0.0, param2=0.0, param3=0.0, param4=0.0, x=473981425, y=85472169, z=0.0,
            ),)),
        ))
        transport = PymavlinkSemanticTransport(connection, target_system=1, target_component=1)

        observed = transport.dispatch(Operation.MISSION_READBACK, self.mission)

        self.assertEqual(observed, self.mission.expected_readback_tuples)
        self.assertEqual([name for name, _ in connection.mav.calls], ["mission_request_list_send", "heartbeat_send", "mission_request_int_send"])

    def test_rejected_mission_ack_fails_before_any_mission_item_is_sent(self):
        connection = FakeConnection((("MISSION_ACK", (SimpleNamespace(type=1),)),))
        transport = PymavlinkSemanticTransport(connection, target_system=1, target_component=1)

        with self.assertRaisesRegex(ContractViolation, "rejected"):
            transport.dispatch(Operation.MISSION_UPLOAD, self.mission)

        self.assertEqual([name for name, _ in connection.mav.calls], ["mission_clear_all_send", "heartbeat_send"])

    def test_rejected_arm_ack_reports_px4_result_without_consuming_the_full_receive_budget(self):
        connection = FakeConnection((("COMMAND_ACK", (
            SimpleNamespace(command=400, result=4, result_param2=123),
        )),))
        transport = PymavlinkSemanticTransport(connection, target_system=1, target_component=1, timeouts=MavlinkTimeouts(0.01, 2))

        with self.assertRaisesRegex(ContractViolation, "command 400: result=4, result_param2=123"):
            transport.dispatch(Operation.ARM, None)

        self.assertEqual([request[0] for request in connection.requests], ["COMMAND_ACK"])
        self.assertEqual([name for name, _ in connection.mav.calls], ["command_long_send", "heartbeat_send"])

    def test_auto_mission_uses_unpacked_px4_main_and_sub_mode_parameters(self):
        connection = FakeConnection((("COMMAND_ACK", (SimpleNamespace(command=176, result=0),)),))
        transport = PymavlinkSemanticTransport(connection, target_system=1, target_component=1)

        self.assertTrue(transport.dispatch(Operation.AUTO_MISSION, None))

        self.assertEqual(connection.mav.calls[0], (
            "command_long_send", (1, 1, 176, 0, 1.0, 4.0, 4.0, 0.0, 0.0, 0.0, 0.0),
        ))

    def test_hold_uses_unpacked_px4_auto_loiter_parameters(self):
        connection = FakeConnection((("COMMAND_ACK", (SimpleNamespace(command=176, result=0),)),))
        transport = PymavlinkSemanticTransport(connection, target_system=1, target_component=1)

        self.assertTrue(transport.dispatch(Operation.HOLD, None))

        self.assertEqual(connection.mav.calls[0], (
            "command_long_send", (1, 1, 176, 0, 1.0, 4.0, 3.0, 0.0, 0.0, 0.0, 0.0),
        ))

    def test_prearm_health_requires_consecutive_px4_prearm_bits(self):
        healthy = target_message(onboard_control_sensors_health=1 << 28)
        unhealthy = target_message(onboard_control_sensors_health=0)
        connection = FakeConnection((("SYS_STATUS", (unhealthy, healthy, healthy)),))
        transport = PymavlinkSemanticTransport(
            connection, target_system=1, target_component=1,
            timeouts=MavlinkTimeouts(0.01, 3, prearm_healthy_samples=2),
        )

        self.assertTrue(transport.verify_prearm_ready())
        self.assertEqual([request[0] for request in connection.requests], ["SYS_STATUS"] * 3)
        self.assertEqual([name for name, _ in connection.mav.calls], ["heartbeat_send"])

    def test_prearm_health_accepts_the_observed_px4_health_word(self):
        observed_px4_health = target_message(onboard_control_sensors_health=0x1320C83F)
        connection = FakeConnection((("SYS_STATUS", (observed_px4_health,) * 5),))
        transport = PymavlinkSemanticTransport(
            connection, target_system=1, target_component=1,
            timeouts=MavlinkTimeouts(0.01, 5, prearm_healthy_samples=5),
        )

        self.assertTrue(transport.verify_prearm_ready())

    def test_prearm_health_ignores_empty_polls_between_healthy_status_frames(self):
        healthy = target_message(onboard_control_sensors_health=0x1320C83F)
        replies = (healthy, None, None, None, None) * 4 + (healthy,)
        connection = FakeConnection((("SYS_STATUS", replies),))
        transport = PymavlinkSemanticTransport(
            connection, target_system=1, target_component=1,
            timeouts=MavlinkTimeouts(0.01, len(replies), prearm_healthy_samples=5),
        )

        self.assertTrue(transport.verify_prearm_ready())
        self.assertEqual(len(connection.requests), len(replies))

    def test_prearm_health_failure_reports_empty_and_unhealthy_frame_counts(self):
        unhealthy = target_message(onboard_control_sensors_health=0)
        connection = FakeConnection((("SYS_STATUS", (None, unhealthy, None)),))
        transport = PymavlinkSemanticTransport(
            connection, target_system=1, target_component=1,
            timeouts=MavlinkTimeouts(0.01, 3, prearm_healthy_samples=2),
        )

        with self.assertRaisesRegex(ContractViolation, "polls=3, empty_polls=2, healthy_frames=0, unhealthy_frames=1"):
            transport.verify_prearm_ready()

    def test_prearm_health_fails_without_a_bounded_healthy_window(self):
        unhealthy = target_message(onboard_control_sensors_health=0)
        connection = FakeConnection((("SYS_STATUS", (unhealthy, unhealthy)),))
        transport = PymavlinkSemanticTransport(
            connection, target_system=1, target_component=1,
            timeouts=MavlinkTimeouts(0.01, 2, prearm_healthy_samples=2),
        )

        with self.assertRaisesRegex(ContractViolation, "pre-Arm health"):
            transport.verify_prearm_ready()

    def test_transport_exposes_no_generic_raw_send_operation(self):
        transport = PymavlinkSemanticTransport(FakeConnection(), target_system=1, target_component=1)

        self.assertFalse(hasattr(transport, "raw_send"))
        self.assertFalse(hasattr(transport, "command_long"))

    def test_passive_telemetry_drain_never_sends_and_collects_only_attitude_timing(self):
        attitude = SimpleNamespace(get_type=lambda: "ATTITUDE", time_boot_ms=123)
        unrelated = SimpleNamespace(get_type=lambda: "HEARTBEAT")
        connection = FakeConnection(((None, (unrelated, attitude, None)),))
        timeline = PassiveIncomingTimeline(run_id="run-a")
        transport = PymavlinkSemanticTransport(connection, target_system=1, target_component=1, incoming_timeline=timeline)

        observed = transport.drain_passive_telemetry(max_messages=3)

        self.assertEqual(observed, 2)
        self.assertEqual(connection.mav.calls, [])
        self.assertEqual([request[0] for request in connection.requests], [None, None, None])
        self.assertEqual([sample.px4_boot_ms for sample in timeline.samples], [123])

    def test_passive_timeline_rejects_nonmonotonic_px4_boot_time(self):
        timeline = PassiveIncomingTimeline(run_id="run-a")
        message = SimpleNamespace(get_type=lambda: "ATTITUDE", time_boot_ms=123)
        timeline.observe(message, received_monotonic_ns=1)

        with self.assertRaisesRegex(ContractViolation, "not strictly"):
            timeline.observe(message, received_monotonic_ns=2)

    def test_hold_verification_reads_only_target_loiter_heartbeats(self):
        connection = FakeConnection((("HEARTBEAT", (
            target_message(custom_mode=0x04040000), target_message(custom_mode=0x03040000),
        )),))
        transport = PymavlinkSemanticTransport(connection, target_system=1, target_component=1)

        self.assertTrue(transport.verify_hold_heartbeat())
        self.assertEqual(connection.mav.calls, [])


if __name__ == "__main__":
    unittest.main()

import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from scripts.native_sdf_recovery.contracts import ContractViolation
from scripts.native_sdf_recovery.live_mavlink import LazyPymavlinkTransport, PymavlinkEndpointObserver
from scripts.native_sdf_recovery.mavlink_adapter import MavlinkTimeouts, PassiveIncomingTimeline


class Connection:
    def __init__(self, *messages): self.messages = list(messages); self.calls = []
    def recv_match(self, *, type, blocking, timeout):
        self.calls.append((type, blocking, timeout))
        return self.messages.pop(0) if self.messages else None


def heartbeat(system=1, component=1, mav_type=1):
    return SimpleNamespace(get_srcSystem=lambda: system, get_srcComponent=lambda: component, type=mav_type)


class LiveMavlinkObserverContractTest(unittest.TestCase):
    def test_lazy_transport_defers_connection_creation_until_a_post_launch_operation(self):
        calls = []
        connection = Connection()
        transport = LazyPymavlinkTransport(
            "udpin:127.0.0.1:14550", target_system=1, target_component=1,
            timeouts=MavlinkTimeouts(0.01, 1), timeline=PassiveIncomingTimeline(run_id="run-a"),
            connection_factory=lambda endpoint: calls.append(endpoint) or connection,
        )
        self.assertEqual(calls, [])
        self.assertIs(transport.connection, connection)
        self.assertEqual(calls, ["udpin:127.0.0.1:14550"])

    def test_transport_rejects_the_px4_local_gcs_listener_as_a_conductor_endpoint(self):
        with self.assertRaisesRegex(ContractViolation, "exactly udpin:127.0.0.1:14550"):
            LazyPymavlinkTransport(
                "udpout:127.0.0.1:18570", target_system=1, target_component=1,
                timeouts=MavlinkTimeouts(0.01, 1), timeline=PassiveIncomingTimeline(run_id="run-a"),
            )

    def test_collects_only_bounded_incoming_heartbeats_without_any_send_surface(self):
        connection = Connection(heartbeat(), heartbeat(), heartbeat())
        observer = PymavlinkEndpointObserver(connection, udp_port=18570, receive_seconds=0.1)

        observed = observer.heartbeats(3)

        self.assertEqual([(item.system_id, item.component_id) for item in observed], [(1, 1)] * 3)
        self.assertEqual([call[0] for call in connection.calls], ["HEARTBEAT"] * 3)
        self.assertFalse(hasattr(observer, "send"))

    def test_missing_heartbeats_fail_after_a_finite_budget(self):
        observer = PymavlinkEndpointObserver(Connection(), udp_port=18570, receive_seconds=0.01)
        with self.assertRaisesRegex(ContractViolation, "bounded"):
            observer.heartbeats(1)

    def test_prelaunch_owner_probe_uses_proc_tables_read_only(self):
        observer = PymavlinkEndpointObserver(Connection(), udp_port=18570, receive_seconds=0.01)
        with patch("builtins.open", side_effect=[
            type("F", (), {"read": lambda self: "header\n  1: 00000000:488A 00000000:0000 07\n", "__enter__": lambda self: self, "__exit__": lambda *args: None})(),
            OSError(),
        ]):
            owners = observer.port_owners()
        self.assertEqual(owners, ("/proc/net/udp:00000000:488A",))


if __name__ == "__main__":
    unittest.main()

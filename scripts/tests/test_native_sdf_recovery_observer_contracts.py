import ast
import os
import tempfile
import unittest
from pathlib import Path

from scripts.native_sdf_recovery.contracts import ContractViolation
from scripts.native_sdf_recovery.observer import JsonlModelStateObserver, PassiveULogDiscovery
from scripts.native_sdf_recovery.reducer import calibrate_clocks


def write_lines(path: Path, *lines: str) -> None:
    path.write_text("".join(lines), encoding="utf-8")


HEADER = '{"clock_domain":"monotonic","recorder_started_monotonic_ns":100,"record_type":"header","run_id":"run-a","schema_version":1,"source":"ros_model_states_recorder"}\n'
STATE_1 = '{"gazebo_sim_ns":1000,"model_name":"plane","monotonic_ns":101,"orientation_xyzw":[0,0,0,1],"position_xyz":[1,2,3],"record_type":"model_state","run_id":"run-a","sequence":1}\n'
STATE_2 = '{"gazebo_sim_ns":2000,"model_name":"plane","monotonic_ns":102,"orientation_xyzw":[0,0,0,1],"position_xyz":[2,2,3],"record_type":"model_state","run_id":"run-a","sequence":2}\n'
ANCHOR_1 = '{"anchor_contract":"px4_hrt_gazebo_same_message_v1","gazebo_sim_ns":1000,"message_id":"a","monotonic_ns":101,"px4_hrt_us":10,"record_type":"clock_anchor","receive_sequence":1,"run_id":"run-a"}\n'
ANCHOR_2 = '{"anchor_contract":"px4_hrt_gazebo_same_message_v1","gazebo_sim_ns":2000,"message_id":"b","monotonic_ns":102,"px4_hrt_us":20,"record_type":"clock_anchor","receive_sequence":2,"run_id":"run-a"}\n'
ANCHOR_3 = '{"anchor_contract":"px4_hrt_gazebo_same_message_v1","gazebo_sim_ns":3000,"message_id":"c","monotonic_ns":103,"px4_hrt_us":30,"record_type":"clock_anchor","receive_sequence":3,"run_id":"run-a"}\n'
LINK_BATCH = '{"clock_sample_policy":"latest_clock_at_receive_not_same_physics_tick","gazebo_sim_ns":1500,"links":[{"angular_velocity_xyz":[0,0,0],"linear_velocity_xyz":[0,0,0],"link_name":"phase3_steerable_plane::base_link","orientation_xyzw":[0,0,0,1],"position_xyz":[0,0,0]},{"angular_velocity_xyz":[0,0,0],"linear_velocity_xyz":[0,0,0],"link_name":"phase3_steerable_plane::front_steer_link","orientation_xyzw":[0,0,0,1],"position_xyz":[0,0,0]},{"angular_velocity_xyz":[0,0,0],"linear_velocity_xyz":[0,0,0],"link_name":"phase3_steerable_plane::front_wheel_link","orientation_xyzw":[0,0,0,1],"position_xyz":[0,0,0]},{"angular_velocity_xyz":[0,0,0],"linear_velocity_xyz":[0,0,0],"link_name":"phase3_steerable_plane::left_rear_wheel_link","orientation_xyzw":[0,0,0,1],"position_xyz":[0,0,0]},{"angular_velocity_xyz":[0,0,0],"linear_velocity_xyz":[0,0,0],"link_name":"phase3_steerable_plane::right_rear_wheel_link","orientation_xyzw":[0,0,0,1],"position_xyz":[0,0,0]}],"monotonic_ns":150,"record_type":"link_state_batch","run_id":"run-a","sequence":2}\n'


class JsonlModelStateObserverContractTest(unittest.TestCase):
    def test_accepts_a_header_model_states_and_same_message_clock_anchors(self):
        with tempfile.TemporaryDirectory() as directory:
            trace = Path(directory) / "trace.jsonl"
            write_lines(trace, HEADER, STATE_1, ANCHOR_1, STATE_2, ANCHOR_2, ANCHOR_3)

            batch = JsonlModelStateObserver(trace, run_id="run-a", max_read_bytes=8_192, max_records=16).read_new()

        self.assertTrue(batch.ready)
        self.assertEqual([event.sequence for event in batch.model_states], [1, 2])
        self.assertEqual([anchor.px4_hrt_us for anchor in batch.clock_anchors], [10, 20, 30])
        calibration = calibrate_clocks(batch.clock_anchors, max_residual_ns=1, association_window_ns=10)
        self.assertEqual(calibration.run_id, "run-a")

    def test_does_not_consume_an_incomplete_final_jsonl_line_until_it_is_completed(self):
        with tempfile.TemporaryDirectory() as directory:
            trace = Path(directory) / "trace.jsonl"
            write_lines(trace, HEADER, STATE_1[:-1])
            observer = JsonlModelStateObserver(trace, run_id="run-a", max_read_bytes=8_192, max_records=16)

            first = observer.read_new()
            self.assertEqual(first.model_states, ())
            self.assertFalse(first.ready)
            with trace.open("a", encoding="utf-8") as stream:
                stream.write("\n")
            second = observer.read_new()

        self.assertEqual([event.sequence for event in second.model_states], [1])

    def test_accepts_bounded_link_kinematics_without_treating_it_as_a_clock_anchor(self):
        with tempfile.TemporaryDirectory() as directory:
            trace = Path(directory) / "trace.jsonl"
            write_lines(trace, HEADER.replace("ros_model_states_recorder", "ros_gazebo_state_recorder"), STATE_1, LINK_BATCH)
            batch = JsonlModelStateObserver(trace, run_id="run-a", max_read_bytes=8_192, max_records=16).read_new()
        self.assertEqual([batch.sequence for batch in batch.link_state_batches], [2])
        self.assertEqual(batch.clock_anchors, ())

    def test_rejects_wrong_run_and_nonmonotonic_metadata(self):
        with tempfile.TemporaryDirectory() as directory:
            trace = Path(directory) / "trace.jsonl"
            bad = STATE_1.replace('"run-a"', '"run-b"')
            write_lines(trace, HEADER, bad)
            with self.assertRaisesRegex(ContractViolation, "run_id"):
                JsonlModelStateObserver(trace, run_id="run-a", max_read_bytes=8_192, max_records=16).read_new()

            write_lines(trace, HEADER, STATE_1, STATE_1.replace('"sequence":1', '"sequence":1').replace('"monotonic_ns":101', '"monotonic_ns":100'))
            with self.assertRaisesRegex(ContractViolation, "sequence"):
                JsonlModelStateObserver(trace, run_id="run-a", max_read_bytes=8_192, max_records=16).read_new()

    def test_rejects_unbounded_or_rotated_trace_input(self):
        with tempfile.TemporaryDirectory() as directory:
            trace = Path(directory) / "trace.jsonl"
            write_lines(trace, HEADER, STATE_1)
            observer = JsonlModelStateObserver(trace, run_id="run-a", max_read_bytes=len(HEADER), max_records=16)
            with self.assertRaisesRegex(ContractViolation, "bounded"):
                observer.read_new()

            observer = JsonlModelStateObserver(trace, run_id="run-a", max_read_bytes=8_192, max_records=16)
            observer.read_new()
            trace.write_text(HEADER, encoding="utf-8")
            with self.assertRaisesRegex(ContractViolation, "truncated"):
                observer.read_new()

    def test_rejects_clock_anchor_without_the_same_message_contract(self):
        with tempfile.TemporaryDirectory() as directory:
            trace = Path(directory) / "trace.jsonl"
            write_lines(trace, HEADER, ANCHOR_1.replace('px4_hrt_gazebo_same_message_v1', 'wall_clock'))
            with self.assertRaisesRegex(ContractViolation, "same-message"):
                JsonlModelStateObserver(trace, run_id="run-a", max_read_bytes=8_192, max_records=16).read_new()


class PassiveULogDiscoveryContractTest(unittest.TestCase):
    def test_discovers_exactly_one_current_nonempty_ulog_and_requires_stability(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            candidate = root / "log" / "2026-01-01" / "run.ulg"
            candidate.parent.mkdir(parents=True)
            candidate.write_bytes(b"ULog" * 8)
            now = candidate.stat().st_mtime_ns
            discovery = PassiveULogDiscovery(root, not_before_wall_ns=now - 1, min_bytes=8, max_candidates=4)

            first = discovery.readiness()
            second = discovery.readiness()

        self.assertFalse(first.ready)
        self.assertTrue(second.ready)
        self.assertEqual(second.path, candidate)

    def test_rejects_multiple_current_ulogs_or_unbounded_scan(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "a.ulg").write_bytes(b"a" * 8)
            (root / "b.ulg").write_bytes(b"b" * 8)
            with self.assertRaisesRegex(ContractViolation, "exactly one"):
                PassiveULogDiscovery(root, not_before_wall_ns=0, min_bytes=1, max_candidates=4).readiness()
            with self.assertRaisesRegex(ContractViolation, "bounded"):
                PassiveULogDiscovery(root, not_before_wall_ns=0, min_bytes=1, max_candidates=1).readiness()

    def test_treats_no_current_ulog_as_not_ready_during_live_startup(self):
        with tempfile.TemporaryDirectory() as directory:
            readiness = PassiveULogDiscovery(Path(directory), not_before_wall_ns=0, min_bytes=1, max_candidates=1).readiness()
        self.assertFalse(readiness.ready)
        self.assertIsNone(readiness.path)


class ObserverStaticBoundaryTest(unittest.TestCase):
    def test_observer_has_no_control_or_runtime_imports(self):
        source = Path(__file__).resolve().parents[1] / "native_sdf_recovery" / "observer.py"
        tree = ast.parse(source.read_text(encoding="utf-8"))
        imports = {
            alias.name.split(".")[0]
            for node in ast.walk(tree)
            if isinstance(node, (ast.Import, ast.ImportFrom))
            for alias in node.names
        }
        banned = {"rospy", "gazebo", "pymavlink", "mavutil", "subprocess", "socket", "requests"}
        self.assertFalse(imports & banned)
        calls = {
            node.func.attr
            for node in ast.walk(tree)
            if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
        }
        self.assertFalse({"Popen", "send", "publish", "kill", "system"} & calls)


if __name__ == "__main__":
    unittest.main()

import ast
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from scripts.native_sdf_recovery_gazebo_applied import CaptureError, _JsonlWriter, _encoded_size, _frames, _is_receive_marker, _record, _source_record, _tail_is_failure


def message(current="nan", error="nan", target="-0.0", applied="1e-3"):
    return ('data: "seq=999 hrt_us=999 sim_time_usec=999 channel=7 type=position_kinematic '
            'action=SetPosition target=%s current=%s error=%s applied=%s"' % (target, current, error, applied))


class AppliedRecorderContractTest(unittest.TestCase):
    def test_position_kinematic_nan_is_explicitly_unavailable_but_target_and_applied_are_finite(self):
        record = _record("run-a", 1, "/gazebo/default/phase4/applied_sequence", message())
        self.assertEqual(record["t"], 999_000); self.assertEqual(record["c"], 7)
        self.assertIsNone(record["i"]); self.assertIsNone(record["e"])
        self.assertEqual(record["x"], "-0.0"); self.assertEqual(record["p"], "1e-3")
        source = _source_record("run-a", 2, "/gazebo/default/phase4/applied_sequence", message())
        source["received_monotonic_ns"] = 123
        self.assertEqual(_record("run-a", 2, "/gazebo/default/phase4/applied_sequence", message(), source)["m"], 123)

    def test_position_control_type_is_accepted_with_setforce_pid(self):
        # Formal Phase-4 SDF fix: front_steer switched from position_kinematic
        # (SetPosition) to position (PID SetForce).  The recorder allowlist must
        # accept this control type with a finite applied force.
        raw = ('data: "seq=999 hrt_us=999 sim_time_usec=999 channel=9 type=position '
               'action=SetForce target=-0.001 current=-0.0005 error=-0.0005 applied=0.002"')
        record = _record("run-a", 1, "/gazebo/default/phase4/applied_sequence", raw)
        self.assertEqual(record["y"], "position")
        self.assertEqual(record["a"], "SetForce")
        self.assertEqual(record["c"], 9)
        self.assertEqual(record["x"], "-0.001")
        self.assertEqual(record["i"], "-0.0005")
        self.assertEqual(record["e"], "-0.0005")
        self.assertEqual(record["p"], "0.002")

    def test_applied_parser_rejects_missing_duplicate_nonfinite_and_wrong_framing(self):
        topic = "/gazebo/default/phase4/applied_sequence"
        self.assertIsNone(_record("r", 1, topic, message().replace("applied=1e-3", "applied=inf")))
        self.assertIsNone(_record("r", 1, topic, message().replace("target=-0.0", "target=nan")))
        self.assertIsNone(_record("r", 1, topic, message().replace(" channel=7", " channel=7 channel=7")))
        self.assertIsNone(_record("r", 1, topic, "prefix " + message()))

    def test_plugin_receive_marker_is_raw_only_and_near_misses_remain_invalid(self):
        self.assertTrue(_is_receive_marker('data: "seq=297 hrt_us=3296000"'))
        self.assertFalse(_is_receive_marker('data: "seq=0 hrt_us=3296000"'))
        self.assertFalse(_is_receive_marker('data: "seq=00 hrt_us=3296000"'))
        self.assertFalse(_is_receive_marker('data: "seq=297 hrt_us=3296000 extra=1"'))
        self.assertFalse(_is_receive_marker('data: "seq=-1 hrt_us=3296000"'))
        self.assertFalse(_is_receive_marker('data: "seq=297 hrt_us=nan"'))

    def test_intentional_observer_shutdown_does_not_turn_a_partial_echo_frame_into_corruption(self):
        self.assertFalse(_tail_is_failure(b'data: "seq=1', intentionally_stopped=True))
        self.assertTrue(_tail_is_failure(b'data: "seq=1', intentionally_stopped=False))

    def test_lf_callback_framing_is_strict_and_not_cross_message_reassembly(self):
        raw = message().encode(); frames, tail = _frames(b"", raw[:20]); self.assertEqual(frames, [])
        frames, tail = _frames(tail, raw[20:] + b"\n"); self.assertEqual(frames, [raw.decode()]); self.assertEqual(tail, b"")
        with self.assertRaises(CaptureError): _frames(b"data", b"", eof=True)
        with self.assertRaises(CaptureError): _frames(b"", b"bad\r\n")
        with self.assertRaises(CaptureError): _frames(b"", b"\n")

    def test_predeclared_record_bounds_cover_120_second_design(self):
        raw = message(target="-999999999999999999999.999999999", applied="999999999999999999999.999999999")
        record = _record("r" * 64, 999999999999, "/gazebo/default/phase4/applied_sequence", raw)
        self.assertLessEqual(_encoded_size(record), 512)
        self.assertLessEqual(_source_record("r" * 64, 1, "/gazebo/default/phase4/applied_sequence", raw)["payload_bytes"], 1_024)
        self.assertLessEqual(250 * 120 * 512, 24 * 1024 * 1024)
        self.assertLessEqual(250 * 120 * 1_024, 40 * 1024 * 1024)

    def test_writer_batches_fsync_and_forces_one_at_finalization(self):
        now = [0.0]
        with tempfile.TemporaryFile(mode="w+", encoding="utf-8") as stream, mock.patch("scripts.native_sdf_recovery_gazebo_applied.os.fsync") as fsync:
            writer = _JsonlWriter(stream, clock=lambda: now[0])
            self.assertTrue(writer.write({"record_type": "one"}))
            now[0] = 0.49
            self.assertTrue(writer.write({"record_type": "two"}))
            fsync.assert_not_called()
            writer.finalize()
            fsync.assert_called_once_with(stream.fileno())

    def test_script_has_only_allowlisted_passive_gz_operations(self):
        source = (Path(__file__).resolve().parents[1] / "native_sdf_recovery_gazebo_applied.py").read_text(encoding="utf-8")
        self.assertIn('"topic", "-l"', source); self.assertIn('"topic", "-i", topic', source); self.assertIn('"topic", "-e", topic, "-u"', source)
        self.assertIn('"--raw-output", type=Path, required=True', source)
        self.assertIn('len(expected_channels) < 2', source); self.assertIn('"--expected-channels must be a comma-separated integer list"', source)
        self.assertNotIn('"-p"', source); self.assertNotIn('"-r"', source); self.assertNotIn('"-v"', source)
        calls = {node.func.attr for node in ast.walk(ast.parse(source)) if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)}
        self.assertFalse({"publish", "request", "send"} & calls)


if __name__ == "__main__": unittest.main()

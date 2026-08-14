import ast
import json
import unittest
from pathlib import Path

from scripts.native_sdf_recovery_gazebo_contacts import (
    CaptureError, _contact_records, _encoded_size, _frames, _source_record, _tail_is_failure,
)


def frame(sec=12, nsec=34, contacts=1):
    entries = []
    for index in range(contacts):
        entries.append('''contact { collision1: "plane::wheel%d" collision2: "ground::link" depth: -0.0
          wrench { body_1_name: "plane::wheel%d" body_1_wrench { force { x: 1e-3 y: -0.0 z: 2 }
          torque { x: 3 y: 4 z: 5 } } body_2_wrench { force { x: nan } } } }''' % (index, index))
    return " ".join(("time { sec: %d nsec: %d }" % (sec, nsec), " ".join(entries))).replace("\n", " ")


class ContactRecorderContractTest(unittest.TestCase):
    def test_individual_contacts_have_own_ordinal_timestamp_and_raw_backreference(self):
        raw = frame(12, 34, 2)
        records = _contact_records("run-a", 9, "/gazebo/default/physics/contacts", raw,
                                   {"plane::wheel0": 0, "plane::wheel1": 1, "ground::link": 2})
        self.assertEqual([record["o"] for record in records], [1, 2])
        self.assertTrue(all(record["t"] == 12_000_000_034 and record["s"] == 9 for record in records))
        self.assertEqual(len(records[0]["h"]), 64)
        self.assertEqual(records[0]["d"], "-0.0")
        self.assertNotIn("body_2", json.dumps(records))
        captured = _contact_records("run-a", 10, "/gazebo/default/physics/contacts", raw,
                                    {"plane::wheel0": 0, "plane::wheel1": 1, "ground::link": 2},
                                    received_monotonic_ns=123)
        self.assertTrue(all(record["m"] == 123 for record in captured))

    def test_archived_2_contact_payload_reads_body_name_from_wrench(self):
        archive = (Path(__file__).resolve().parents[2] / ".omx/evidence/native-sdf-recovery/"
                   "project-v2-claude-20260730T020005Z/gazebo_contacts_raw.jsonl")
        source = json.loads(archive.read_text(encoding="utf-8").splitlines()[2])
        dictionary = {
            "phase3_steerable_plane::base_link::base_link_collision": 0,
            "phase3_steerable_plane::rotor_puller::rotor_puller_collision": 1,
            "phase3_steerable_plane::front_wheel_link::front_wheel_collision": 2,
            "phase3_steerable_plane::left_rear_wheel_link::left_rear_wheel_collision": 3,
            "phase3_steerable_plane::right_rear_wheel_link::right_rear_wheel_collision": 4,
            "asphalt_plane::link::collision": 5,
        }
        records = _contact_records("run-a", 1, source["topic"], source["payload_text"], dictionary)
        self.assertEqual([(record["a"], record["z"]) for record in records], [(4, 5), (2, 5)])
        self.assertTrue(all("body_2" not in json.dumps(record) for record in records))

    def test_intentional_observer_shutdown_does_not_turn_a_partial_echo_frame_into_corruption(self):
        self.assertFalse(_tail_is_failure(b"contact {", intentionally_stopped=True))
        self.assertTrue(_tail_is_failure(b"contact {", intentionally_stopped=False))

    def test_contact_parser_rejects_time_and_wrench_ambiguities(self):
        dictionary = {"plane::wheel0": 0, "ground::link": 1}
        with self.assertRaises(CaptureError):
            _contact_records("r", 1, "/x/physics/contacts", frame().replace("time {", "time { sec: 1 nsec: 2 } time {", 1), dictionary)
        with self.assertRaises(CaptureError):
            _contact_records("r", 1, "/x/physics/contacts", frame().replace("body_1_name: \"plane::wheel0\"", "body_1_name: \"wrong\""), dictionary)
        nested_only = frame().replace('wrench { body_1_name: "plane::wheel0" ', "wrench { ", 1).replace(
            "body_1_wrench {", 'body_1_wrench { body_1_name: "plane::wheel0" ', 1,
        )
        with self.assertRaises(CaptureError):
            _contact_records("r", 1, "/x/physics/contacts", nested_only, dictionary)
        with self.assertRaises(CaptureError):
            _contact_records("r", 1, "/x/physics/contacts", frame().replace("depth: -0.0", "depth: -1"), dictionary)
        with self.assertRaises(CaptureError):
            _contact_records("r", 1, "/x/physics/contacts", frame().replace("x: 1e-3", "x: inf"), dictionary)
        with self.assertRaises(CaptureError):
            _contact_records("r", 1, "/x/physics/contacts", frame().replace("ground::link", "ground::{literal}"), dictionary)

    def test_strict_lf_framing_handles_split_chunks_and_rejects_tail_or_utf8_loss(self):
        raw = frame().encode()
        first, tail = _frames(b"", raw[:17])
        self.assertEqual(first, [])
        second, tail = _frames(tail, raw[17:] + b"\n")
        self.assertEqual(second, [raw.decode()])
        self.assertEqual(tail, b"")
        with self.assertRaises(CaptureError): _frames(b"partial", b"", eof=True)
        with self.assertRaises(CaptureError): _frames(b"", b"\xff\n")
        with self.assertRaises(CaptureError): _frames(b"", b"\n")

    def test_predeclared_dictionary_and_format_bounds_are_fail_closed(self):
        raw = frame(999999999, 999999999, 3)
        names = {"plane::wheel0": 0, "plane::wheel1": 1, "plane::wheel2": 2, "ground::link": 3}
        records = _contact_records("r" * 64, 999999999999, "/gazebo/default/physics/contacts", raw, names)
        self.assertTrue(all(_encoded_size(record) <= 512 for record in records))
        self.assertLessEqual(_source_record("r" * 64, 1, "/gazebo/default/physics/contacts", raw)["payload_bytes"], 3_072)
        with self.assertRaises(CaptureError): _contact_records("r", 1, "/x/physics/contacts", frame(), {"ground::link": 1})

    def test_script_has_only_allowlisted_passive_gz_operations(self):
        source = (Path(__file__).resolve().parents[1] / "native_sdf_recovery_gazebo_contacts.py").read_text(encoding="utf-8")
        self.assertIn('"topic", "-l"', source); self.assertIn('"topic", "-i", topic', source); self.assertIn('"topic", "-e", topic, "-u"', source)
        self.assertIn('"--raw-output", type=Path, required=True', source)
        self.assertIn('"--collision-name", action="append"', source)
        self.assertNotIn('"-p"', source); self.assertNotIn('"-r"', source); self.assertNotIn('"-v"', source)
        calls = {node.func.attr for node in ast.walk(ast.parse(source)) if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)}
        self.assertFalse({"publish", "request", "send"} & calls)


if __name__ == "__main__": unittest.main()

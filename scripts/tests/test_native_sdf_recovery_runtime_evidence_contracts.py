import json
import hashlib
import tempfile
import time
import unittest
from pathlib import Path

from scripts.native_sdf_recovery.contracts import ContractViolation
from scripts.native_sdf_recovery.clock_bridge import Px4GroundtruthSample
from scripts.native_sdf_recovery.mavlink_adapter import PassiveIncomingTimeline
from scripts.native_sdf_recovery.runtime_evidence import (
    GazeboModelStateCallbacks,
    LiveEvidencePolicy,
    ULogCallbacks,
    finalize_dual_source_evidence,
    _read_applied_trace,
    _read_contact_trace,
    PayloadPending,
)


POLICY = LiveEvidencePolicy(16_384, 32, 4, 2, 200, 1, 100, 1.3962634015954636, -2.0, 2.0)
HEADER = '{"clock_domain":"gazebo_sim_plus_host_monotonic","record_type":"header","recorder_started_monotonic_ns":1,"run_id":"run-a","schema_version":1,"source":"ros_model_states_recorder"}\n'


def state(sequence, sim, host):
    return ('{"gazebo_sim_ns":%s,"model_name":"plane","monotonic_ns":%s,'
            '"orientation_xyzw":[0,0,0,1],"position_xyz":[0,0,0],'
            '"record_type":"model_state","run_id":"run-a","sequence":%s}\n') % (sim, host, sequence)


def timeline():
    result = PassiveIncomingTimeline(run_id="run-a")
    for index, (boot, host) in enumerate(((100, 1_000), (200, 2_000), (300, 3_000)), start=1):
        result.observe(type("Message", (), {"get_type": lambda self: "ATTITUDE", "time_boot_ms": boot})(), received_monotonic_ns=host)
    return result


def groundtruth_samples(_path, run_id):
    return tuple(
        Px4GroundtruthSample(
            timestamp_us=boot, north_m=0.0, east_m=float(index) - 0.75, down_m=0.0,
            velocity_ned_m_s=(5.0, 0.0, 0.0), sequence=index, run_id=run_id,
        )
        for index, boot in enumerate((100, 200, 300), start=1)
    )


def flight_events(_path):
    return ((100, 0.0, 0.0), (200, 0.0, 0.0), (300, 0.0, 0.0)), ((100, True),)


class RuntimeEvidenceContractTest(unittest.TestCase):
    def test_versioned_sealed_v1_contact_fixture_hash_and_reader_compatibility(self):
        fixture_dir = Path(__file__).resolve().parents[1] / "fixtures" / "sealed_v1_contact_fixture"
        fixture = fixture_dir / "gazebo_contacts.jsonl"
        manifest_path, seal_path = fixture_dir / "manifest.json", fixture_dir / "SEALED"
        self.assertTrue(fixture.is_file() and manifest_path.is_file() and seal_path.is_file())
        manifest_bytes = manifest_path.read_bytes()
        self.assertEqual(seal_path.read_text(encoding="ascii"), hashlib.sha256(manifest_bytes).hexdigest() + "\n")
        manifest = json.loads(manifest_bytes)
        self.assertEqual(manifest["artifact_sha256"]["gazebo_contacts.jsonl"], hashlib.sha256(fixture.read_bytes()).hexdigest())
        visibility = _read_contact_trace(
            fixture, run_id="sealed-v1-fixture",
            max_bytes=4 * 1024 * 1024, max_records=4_096,
        )
        self.assertEqual(visibility["samples"], 1)

    def test_v2_contact_reader_requires_raw_cross_reference_and_keeps_v1_sealed_shape_readable(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            topic, payload = "/gazebo/default/physics/contacts", ('time { sec: 1 nsec: 0 } contact { collision1: "wheel" collision2: "ground" depth: -0.0 '
                                                                   'wrench { body_1_name: "wheel" body_1_wrench { force { x: 0 y: 0 z: 1 } torque { x: 0 y: 0 z: 0 } } } }')
            digest = hashlib.sha256(payload.encode()).hexdigest()
            header = {"schema_version": 2, "record_type": "header", "source": "gazebo_transport_contacts_recorder", "run_id": "run-a", "read_only_contract": "gz_topic_list_info_echo_only", "parser_version": "contacts-lf-v2", "dictionary": {"collisions": ["wheel", "ground"]}}
            verified = {"record_type": "topic_verified", "run_id": "run-a", "topic": topic, "message_type": "gazebo.msgs.Contacts", "monotonic_ns": 1}
            source = {"record_type": "gazebo_contact_source_raw", "run_id": "run-a", "capture_sequence": 1, "received_monotonic_ns": 10, "topic": topic, "message_type": "gazebo.msgs.Contacts", "parser_version": "contacts-lf-v2", "payload_bytes": len(payload), "payload_sha256": digest, "payload_text": payload}
            contact = {"record_type": "contact", "s": 1, "o": 1, "m": 10, "t": 1_000_000_000, "h": digest, "b": len(payload), "a": 0, "z": 1, "d": "-0.0", "f": ["0", "0", "1"], "q": ["0", "0", "0"]}
            parsed, raw = root / "contacts.jsonl", root / "contacts_raw.jsonl"
            parsed.write_text("\n".join(json.dumps(record) for record in (header, verified, contact)) + "\n", encoding="utf-8")
            raw.write_text("\n".join(json.dumps(record) for record in (header, verified, source)) + "\n", encoding="utf-8")
            self.assertEqual(_read_contact_trace(parsed, raw_path=raw, run_id="run-a", max_bytes=1, max_records=1)["samples"], 1)
            contact["h"] = "0" * 64
            parsed.write_text("\n".join(json.dumps(record) for record in (header, verified, contact)) + "\n", encoding="utf-8")
            with self.assertRaisesRegex(ContractViolation, "canonical replay"):
                _read_contact_trace(parsed, raw_path=raw, run_id="run-a", max_bytes=1, max_records=1)

            legacy = root / "legacy.jsonl"
            legacy.write_text(
                '{"read_only_contract":"gz_topic_list_info_echo_only","record_type":"header","run_id":"run-a","schema_version":1,"source":"gazebo_transport_contacts_recorder"}\n'
                '{"record_type":"topic_verified","run_id":"run-a","topic":"/legacy/physics/contacts","message_type":"gazebo.msgs.Contacts"}\n'
                '{"record_type":"gazebo_contact_raw","run_id":"run-a","topic":"/legacy/physics/contacts","message_type":"gazebo.msgs.Contacts","sequence":1,"received_monotonic_ns":1,"gazebo_sim_ns":1,"collision_pairs":[["a","b"]],"raw_protobuf_text":"x"}\n',
                encoding="utf-8",
            )
            self.assertEqual(_read_contact_trace(legacy, run_id="run-a", max_bytes=4096, max_records=4)["samples"], 1)

    def test_v2_contact_near_limit_raw_payload_round_trips_even_when_its_json_envelope_is_larger(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            topic = "/gazebo/default/physics/contacts"
            prefix, suffix = 'time { sec: 1 nsec: 0 } world: "', '"'
            payload = prefix + ("x" * (3_072 - len(prefix.encode()) - len(suffix.encode()))) + suffix
            self.assertEqual(len(payload.encode()), 3_072)
            digest = hashlib.sha256(payload.encode()).hexdigest()
            header = {"schema_version": 2, "record_type": "header", "source": "gazebo_transport_contacts_recorder", "run_id": "run-a", "read_only_contract": "gz_topic_list_info_echo_only", "parser_version": "contacts-lf-v2", "dictionary": {"collisions": ["wheel", "ground"]}}
            verified = {"record_type": "topic_verified", "run_id": "run-a", "topic": topic, "message_type": "gazebo.msgs.Contacts", "monotonic_ns": 1}
            source = {"record_type": "gazebo_contact_source_raw", "run_id": "run-a", "capture_sequence": 1, "received_monotonic_ns": 2, "topic": topic, "message_type": "gazebo.msgs.Contacts", "parser_version": "contacts-lf-v2", "payload_bytes": len(payload), "payload_sha256": digest, "payload_text": payload}
            parsed, raw = root / "contacts.jsonl", root / "contacts_raw.jsonl"
            parsed.write_text("\n".join(json.dumps(record) for record in (header, verified)) + "\n", encoding="utf-8")
            raw.write_text("\n".join(json.dumps(record) for record in (header, verified, source)) + "\n", encoding="utf-8")
            self.assertGreater(len(raw.read_bytes()), len(payload.encode()))
            with self.assertRaisesRegex(PayloadPending, "payload is pending"):
                _read_contact_trace(parsed, raw_path=raw, run_id="run-a", max_bytes=1, max_records=1)

    def test_v2_applied_reader_requires_raw_cross_reference_and_explicit_reordering(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            topic, payload = "/gazebo/default/phase4/applied_sequence", 'data: "seq=1 hrt_us=1 sim_time_usec=1 channel=7 type=position_kinematic action=SetPosition target=0 current=nan error=nan applied=0"'
            digest = hashlib.sha256(payload.encode()).hexdigest()
            header = {"schema_version": 2, "record_type": "header", "source": "gazebo_transport_applied_recorder", "run_id": "run-a", "read_only_contract": "gz_topic_list_info_echo_only", "parser_version": "applied-lf-v2"}
            verified = {"record_type": "topic_verified", "run_id": "run-a", "topic": topic, "message_type": "gazebo.msgs.GzString", "monotonic_ns": 1}
            source = {"record_type": "gazebo_applied_source_raw", "run_id": "run-a", "capture_sequence": 1, "received_monotonic_ns": 10, "topic": topic, "message_type": "gazebo.msgs.GzString", "parser_version": "applied-lf-v2", "payload_bytes": len(payload), "payload_sha256": digest, "payload_text": payload}
            applied = {"record_type": "applied", "s": 1, "m": 10, "t": 1_000, "h": digest, "b": len(payload), "q": 1, "u": 1, "c": 7, "y": "position_kinematic", "a": "SetPosition", "x": "0", "i": None, "e": None, "p": "0", "r": False}
            parsed, raw = root / "applied.jsonl", root / "applied_raw.jsonl"
            parsed.write_text("\n".join(json.dumps(record) for record in (header, verified, applied)) + "\n", encoding="utf-8")
            raw.write_text("\n".join(json.dumps(record) for record in (header, verified, source)) + "\n", encoding="utf-8")
            self.assertEqual(_read_applied_trace(parsed, raw_path=raw, run_id="run-a", max_bytes=1, max_records=1, expected_channels=(1, 7))["samples"], 1)
            applied["r"] = True
            parsed.write_text("\n".join(json.dumps(record) for record in (header, verified, applied)) + "\n", encoding="utf-8")
            with self.assertRaisesRegex(ContractViolation, "canonical replay"):
                _read_applied_trace(parsed, raw_path=raw, run_id="run-a", max_bytes=1, max_records=1, expected_channels=(1, 7))

    def test_v2_contact_reader_preserves_source_reordering_without_using_receive_order_as_physics_order(self):
        with tempfile.TemporaryDirectory() as directory:
            root, topic = Path(directory), "/gazebo/default/physics/contacts"
            header = {"schema_version": 2, "record_type": "header", "source": "gazebo_transport_contacts_recorder", "run_id": "run-a", "read_only_contract": "gz_topic_list_info_echo_only", "parser_version": "contacts-lf-v2", "dictionary": {"collisions": ["wheel", "ground"]}}
            verified = {"record_type": "topic_verified", "run_id": "run-a", "topic": topic, "message_type": "gazebo.msgs.Contacts", "monotonic_ns": 1}
            payloads = (
                'time { sec: 3 nsec: 504000000 } contact { collision1: "wheel" collision2: "ground" depth: 0 wrench { body_1_name: "wheel" body_1_wrench { force { x: 0 y: 0 z: 1 } torque { x: 0 y: 0 z: 0 } } } }',
                'time { sec: 3 nsec: 532000000 } contact { collision1: "wheel" collision2: "ground" depth: 0 wrench { body_1_name: "wheel" body_1_wrench { force { x: 0 y: 0 z: 1 } torque { x: 0 y: 0 z: 0 } } } }',
            )
            from scripts.native_sdf_recovery_gazebo_contacts import _contact_records, _source_record
            sources, parsed_records = [], []
            for sequence, payload in enumerate(payloads, start=1):
                source = _source_record("run-a", sequence, topic, payload)
                source["received_monotonic_ns"] = sequence * 10
                sources.append(source)
                parsed_records.extend(_contact_records("run-a", sequence, topic, payload, {"wheel": 0, "ground": 1}, received_monotonic_ns=sequence * 10))
            parsed, raw = root / "contacts.jsonl", root / "contacts_raw.jsonl"
            parsed.write_text("\n".join(json.dumps(item) for item in (header, verified, *parsed_records)) + "\n", encoding="utf-8")
            raw.write_text("\n".join(json.dumps(item) for item in (header, verified, *sources)) + "\n", encoding="utf-8")
            visibility = _read_contact_trace(parsed, raw_path=raw, run_id="run-a", max_bytes=1, max_records=1)
            self.assertEqual((visibility["samples"], visibility["out_of_order_source_samples"]), (2, 0))
            reordered_payload = payloads[1].replace("532000000", "496000000")
            sources[1] = _source_record("run-a", 2, topic, reordered_payload)
            sources[1]["received_monotonic_ns"] = 20
            parsed_records[-1:] = _contact_records("run-a", 2, topic, reordered_payload, {"wheel": 0, "ground": 1}, received_monotonic_ns=20)
            parsed.write_text("\n".join(json.dumps(item) for item in (header, verified, *parsed_records)) + "\n", encoding="utf-8")
            raw.write_text("\n".join(json.dumps(item) for item in (header, verified, *sources)) + "\n", encoding="utf-8")
            visibility = _read_contact_trace(parsed, raw_path=raw, run_id="run-a", max_bytes=1, max_records=1)
            self.assertEqual((visibility["out_of_order_source_samples"], visibility["max_source_reorder_ns"]), (1, 8_000_000))

    def test_v2_applied_reader_joins_sparse_expected_channel_records_to_full_raw_stream(self):
        with tempfile.TemporaryDirectory() as directory:
            root, topic = Path(directory), "/gazebo/default/phase4/applied_sequence"
            header = {"schema_version": 2, "record_type": "header", "source": "gazebo_transport_applied_recorder", "run_id": "run-a", "read_only_contract": "gz_topic_list_info_echo_only", "parser_version": "applied-lf-v2"}
            verified = {"record_type": "topic_verified", "run_id": "run-a", "topic": topic, "message_type": "gazebo.msgs.GzString", "monotonic_ns": 1}
            raw_payloads = (
                'data: "seq=1 hrt_us=1"',
                'data: "seq=1 hrt_us=1 sim_time_usec=1 channel=1 type=position_kinematic action=SetPosition target=0 current=nan error=nan applied=0"',
                'data: "seq=2 hrt_us=2 sim_time_usec=2 channel=7 type=position_kinematic action=SetPosition target=0 current=nan error=nan applied=0"',
            )
            from scripts.native_sdf_recovery_gazebo_applied import _record, _source_record
            sources, compact = [], []
            for sequence, payload in enumerate(raw_payloads, start=1):
                source = _source_record("run-a", sequence, topic, payload)
                source["received_monotonic_ns"] = sequence * 10
                sources.append(source)
                if sequence == 3:
                    record = _record("run-a", sequence, topic, payload, source)
                    record["r"] = False
                    compact.append(record)
            parsed, raw = root / "applied.jsonl", root / "applied_raw.jsonl"
            parsed.write_text("\n".join(json.dumps(item) for item in (header, verified, *compact)) + "\n", encoding="utf-8")
            raw.write_text("\n".join(json.dumps(item) for item in (header, verified, *sources)) + "\n", encoding="utf-8")
            visibility = _read_applied_trace(parsed, raw_path=raw, run_id="run-a", max_bytes=1, max_records=1, expected_channels=(7,))
            self.assertEqual((visibility["samples"], visibility["raw_source_messages"]), (1, 3))
            parsed.write_text("\n".join(json.dumps(item) for item in (header, verified)) + "\n", encoding="utf-8")
            with self.assertRaisesRegex(PayloadPending, "eligible"):
                _read_applied_trace(parsed, raw_path=raw, run_id="run-a", max_bytes=1, max_records=1, expected_channels=(1, 7))
            parsed.write_text("\n".join(json.dumps(item) for item in (header, verified, compact[0], compact[0])) + "\n", encoding="utf-8")
            with self.assertRaisesRegex(ContractViolation, "duplicate"):
                _read_applied_trace(parsed, raw_path=raw, run_id="run-a", max_bytes=1, max_records=1, expected_channels=(7,))
            sources[2]["payload_text"] = raw_payloads[2].replace("position_kinematic", "wrong_type")
            sources[2]["payload_sha256"] = hashlib.sha256(sources[2]["payload_text"].encode()).hexdigest()
            sources[2]["payload_bytes"] = len(sources[2]["payload_text"].encode())
            raw.write_text("\n".join(json.dumps(item) for item in (header, verified, *sources)) + "\n", encoding="utf-8")
            with self.assertRaisesRegex(ContractViolation, "identity"):
                _read_applied_trace(parsed, raw_path=raw, run_id="run-a", max_bytes=1, max_records=1, expected_channels=(7,))

    def test_v2_raw_payloads_reject_escaped_control_characters_and_invalid_unicode_before_replay(self):
        from scripts.native_sdf_recovery.runtime_evidence import _source_map

        cases = (
            ("Gazebo contact", "gazebo_contact_source_raw", "gazebo.msgs.Contacts", "contacts-lf-v2", 3_072),
            ("Gazebo applied", "gazebo_applied_source_raw", "gazebo.msgs.GzString", "applied-lf-v2", 1_024),
        )
        for label, record_type, message_type, parser, limit in cases:
            for payload in ("", "escaped\rcontrol", "embedded\nline", "unterminated-tail\n", "\ud800"):
                source = {"record_type": record_type, "run_id": "run-a", "capture_sequence": 1,
                          "received_monotonic_ns": 1, "topic": "/gazebo/default/topic", "message_type": message_type,
                          "parser_version": parser, "payload_bytes": 1, "payload_sha256": "0" * 64,
                          "payload_text": json.loads(json.dumps(payload))}
                with self.assertRaises(ContractViolation, msg=f"{label}: {payload!r}"):
                    _source_map([source], verified={"topic": "/gazebo/default/topic"}, run_id="run-a",
                                record_type=record_type, message_type=message_type, parser=parser,
                                label=label, max_payload_bytes=limit)

    def test_recorder_uses_gazebo_clock_topic_not_rospy_wall_time(self):
        recorder = (Path(__file__).resolve().parents[1] / "native_sdf_recovery_ros_recorder.py").read_text(encoding="utf-8")
        self.assertIn("from rosgraph_msgs.msg import Clock", recorder)
        self.assertIn('rospy.Subscriber("/clock", Clock, clock_callback', recorder)
        self.assertIn('"gazebo_sim_ns": latest_gazebo_sim_ns', recorder)
        self.assertNotIn('"gazebo_sim_ns": rospy.Time.now()', recorder)
        self.assertIn('rospy.Subscriber("/gazebo/link_states", LinkStates, link_callback', recorder)
        self.assertIn("latest_clock_at_receive_not_same_physics_tick", recorder)

    def test_gazebo_callbacks_share_one_append_only_read_between_readiness_and_trace(self):
        with tempfile.TemporaryDirectory() as directory:
            trace = Path(directory) / "gazebo_trace.jsonl"
            trace.write_text(HEADER + state(1, 1_000_000, time.monotonic_ns()), encoding="utf-8")
            callbacks = GazeboModelStateCallbacks(trace, run_id="run-a", policy=POLICY)
            self.assertTrue(callbacks.readiness().ready)
            observed = callbacks.trace()
            self.assertEqual(len(observed.events), 1)
            self.assertEqual(callbacks.trace().events, ())

    def test_gazebo_roll_guard_stops_early_without_claiming_cause(self):
        with tempfile.TemporaryDirectory() as directory:
            trace = Path(directory) / "gazebo_trace.jsonl"
            trace.write_text(
                HEADER + ('{"gazebo_sim_ns":1,"model_name":"plane",'
                          '"orientation_xyzw":[0.7071068,0,0,0.7071068],"position_xyz":[0,0,0],'
                          f'"record_type":"model_state","run_id":"run-a","sequence":1,"monotonic_ns":{time.monotonic_ns()}}}\n'),
                encoding="utf-8",
            )
            callbacks = GazeboModelStateCallbacks(trace, run_id="run-a", policy=POLICY)
            callbacks.readiness()
            result = callbacks.trace()
            self.assertTrue(result.safety_triggered)
            self.assertIn("read-only anomaly guard", result.reason)

    def test_gazebo_low_z_guard_stops_early(self):
        with tempfile.TemporaryDirectory() as directory:
            trace = Path(directory) / "gazebo_trace.jsonl"
            trace.write_text(
                HEADER + ('{"gazebo_sim_ns":1,"model_name":"plane",'
                          '"orientation_xyzw":[0,0,0,1],"position_xyz":[0,0,-2.1],'
                          f'"record_type":"model_state","run_id":"run-a","sequence":1,"monotonic_ns":{time.monotonic_ns()}}}\n'),
                encoding="utf-8",
            )
            callbacks = GazeboModelStateCallbacks(trace, run_id="run-a", policy=POLICY)
            callbacks.readiness()
            self.assertTrue(callbacks.trace().safety_triggered)

    def test_stock_liftoff_requires_sustained_base_ground_separation(self):
        with tempfile.TemporaryDirectory() as directory:
            trace = Path(directory) / "gazebo_trace.jsonl"
            trace.write_text(
                HEADER
                + state(1, 1_000_000_000, time.monotonic_ns()).replace('"position_xyz":[0,0,0]', '"position_xyz":[0,0,0.8]')
                + state(2, 1_100_000_000, time.monotonic_ns() + 1).replace('"position_xyz":[0,0,0]', '"position_xyz":[0,0,1.1]')
                + state(3, 1_300_000_000, time.monotonic_ns() + 2).replace('"position_xyz":[0,0,0]', '"position_xyz":[0,0,1.1]'),
                encoding="utf-8",
            )
            callbacks = GazeboModelStateCallbacks(trace, run_id="run-a", policy=POLICY)
            self.assertTrue(callbacks.readiness().ready)
            result = callbacks.trace()
            self.assertTrue(result.complete)
            self.assertFalse(result.landed)
            self.assertIn("liftoff witness", result.reason)

    def test_stock_liftoff_dwell_uses_the_configured_initial_observation_window(self):
        with tempfile.TemporaryDirectory() as directory:
            trace = Path(directory) / "gazebo_trace.jsonl"
            trace.write_text(
                HEADER
                + state(1, 1_000_000_000, time.monotonic_ns()).replace('"position_xyz":[0,0,0]', '"position_xyz":[0,0,0.8]')
                + state(2, 2_000_000_000, time.monotonic_ns() + 1).replace('"position_xyz":[0,0,0]', '"position_xyz":[0,0,1.1]')
                + state(3, 5_900_000_000, time.monotonic_ns() + 2).replace('"position_xyz":[0,0,0]', '"position_xyz":[0,0,1.1]')
                + state(4, 6_000_000_000, time.monotonic_ns() + 3).replace('"position_xyz":[0,0,0]', '"position_xyz":[0,0,1.1]'),
                encoding="utf-8",
            )
            policy = LiveEvidencePolicy(16_384, 32, 4, 2, 200, 1, 100, 1.3962634015954636, -2.0, 2.0, 0.2, 4.0)
            callbacks = GazeboModelStateCallbacks(trace, run_id="run-a", policy=policy)
            callbacks.readiness()
            self.assertTrue(callbacks.trace().complete)

    def test_post_stop_finalization_copies_exactly_one_stable_ulog_and_writes_bridge(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            trace = root / "gazebo_trace.jsonl"
            trace.write_text(
                HEADER
                + state(1, 1_000_000, 1_100)
                + state(2, 2_000_000, 2_100).replace('"position_xyz":[0,0,0]', '"position_xyz":[1,0,0]')
                + state(3, 3_000_000, 3_100).replace('"position_xyz":[0,0,0]', '"position_xyz":[2,0,0]')
                + state(4, 4_000_000, 4_100).replace('"position_xyz":[0,0,0]', '"position_xyz":[3,0,0]'),
                encoding="utf-8",
            )
            ulog = root / "rootfs" / "log" / "run.ulg"
            ulog.parent.mkdir(parents=True)
            ulog.write_bytes(b"ULog")
            evidence = root / "evidence"
            evidence.mkdir()

            bridge = finalize_dual_source_evidence(
                run_id="run-a", gazebo_trace=trace, ulog_root=root / "rootfs",
                ulog_not_before_wall_ns=ulog.stat().st_mtime_ns - 1, evidence_directory=evidence,
                px4_timeline=timeline(), policy=POLICY, groundtruth_reader=groundtruth_samples,
                flight_event_reader=flight_events,
            )

            self.assertEqual((evidence / "ulog.ulg").read_bytes(), b"ULog")
            self.assertTrue((evidence / "clock_mapping.json").is_file())
            self.assertTrue((evidence / "dynamic_audit.json").is_file())
            self.assertEqual(bridge.paired_samples, 3)

    def test_dynamic_audit_uses_px4_scalar_first_quaternion_and_requires_one_calibrated_window(self):
        from scripts.native_sdf_recovery.clock_bridge import GroundtruthClockBridge
        from scripts.native_sdf_recovery.reducer import ClockCalibration
        from scripts.native_sdf_recovery.runtime_evidence import _audit_dynamic_events
        from scripts.native_sdf_recovery.observer import ModelState
        bridge = GroundtruthClockBridge(ClockCalibration(1_000.0, 0.0, 0.0, 100_000_000, "run-a"), 3, 0.0, 5.0, 1.0)
        states = (
            ModelState(1, 15_420_000_000, 1, (0, 0, 0), (0.770, 0.0, 0.0, 0.640)),
        )
        audit = _audit_dynamic_events(
            run_id="run-a", bridge=bridge, gazebo_states=states, ulog_path=Path("unused"), policy=POLICY,
            flight_event_reader=lambda _path: (((15_400_000, 1.54, 0.0),), ((15_400_000, True),)),
        )
        self.assertTrue(audit.supports_safety_completion)
        self.assertEqual(audit.decision, "evidence_backed_anomaly_class")
        self.assertEqual(audit.artifact["attitude_anomaly"]["delta_ns"], 20_000_000)

    def test_finalization_rejects_missing_ulog_or_unpaired_trace_before_mapping(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            trace = root / "gazebo_trace.jsonl"
            trace.write_text(HEADER, encoding="utf-8")
            evidence = root / "evidence"
            evidence.mkdir()
            with self.assertRaisesRegex(ContractViolation, "ULog"):
                finalize_dual_source_evidence(
                    run_id="run-a", gazebo_trace=trace, ulog_root=root / "rootfs", ulog_not_before_wall_ns=time.time_ns(),
                    evidence_directory=evidence, px4_timeline=timeline(), policy=POLICY, groundtruth_reader=groundtruth_samples,
                )
            self.assertFalse((evidence / "clock_mapping.json").exists())

    def test_finalization_preserves_raw_clock_inputs_when_the_fit_is_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            trace = root / "gazebo_trace.jsonl"
            trace.write_text(
                HEADER
                + state(1, 1_000_000, 1_100)
                + state(2, 2_000_000, 2_100).replace('"position_xyz":[0,0,0]', '"position_xyz":[1,0,0]')
                + state(3, 80_000_000, 3_100).replace('"position_xyz":[0,0,0]', '"position_xyz":[2,0,0]')
                + state(4, 160_000_000, 4_100).replace('"position_xyz":[0,0,0]', '"position_xyz":[3,0,0]'),
                encoding="utf-8",
            )
            ulog = root / "rootfs" / "log" / "run.ulg"
            ulog.parent.mkdir(parents=True)
            ulog.write_bytes(b"ULog")
            evidence = root / "evidence"
            evidence.mkdir()

            with self.assertRaisesRegex(ContractViolation, "residual"):
                finalize_dual_source_evidence(
                    run_id="run-a", gazebo_trace=trace, ulog_root=root / "rootfs",
                    ulog_not_before_wall_ns=ulog.stat().st_mtime_ns - 1, evidence_directory=evidence,
                    px4_timeline=timeline(), policy=POLICY, groundtruth_reader=groundtruth_samples,
                )

            diagnostic = json.loads((evidence / "clock_bridge_inputs.json").read_text(encoding="utf-8"))
            self.assertEqual(diagnostic["run_id"], "run-a")
            self.assertEqual(len(diagnostic["px4_groundtruth_samples"]), 3)
            self.assertEqual(len(diagnostic["gazebo_model_state_samples"]), 4)
            self.assertEqual(diagnostic["anchor_contract"], "ulog_groundtruth_gazebo_position_ned_enu_v1")
            self.assertEqual(diagnostic["policy"]["max_residual_ns"], 1)
            self.assertFalse((evidence / "clock_mapping.json").exists())

    def test_ulog_callbacks_are_read_only_and_do_not_claim_complete_trace_before_finalization(self):
        with tempfile.TemporaryDirectory() as directory:
            callbacks = ULogCallbacks(Path(directory), not_before_wall_ns=0, policy=POLICY)
            self.assertFalse(callbacks.readiness().ready)
            self.assertFalse(callbacks.trace().complete)


if __name__ == "__main__":
    unittest.main()

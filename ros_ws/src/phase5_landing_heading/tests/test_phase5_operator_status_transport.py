#!/usr/bin/env python3
"""The read-only operator status: what it carries, and what it can never do.

PX4 streams three read-only messages -- the transformed geometry it is actually
flying, the per-cycle rollout state, and the disarm decision -- so that what the
aircraft did can be read back off the wire instead of argued about from a log.
This suite pins the receiving half of that contract:

  * the field lists in ``phase5_landing_mavlink`` are held against
    ``development.xml`` in **both** directions, so a field added to the dialect
    cannot silently reach an operator's screen and a field removed from it
    cannot leave a name behind that quietly reads ``None`` forever;

  * a sample that has never arrived is reported **absent**, not old. "The link
    is quiet" and "this field is stale" are different facts and an operator
    acting on the first while being shown the second is the failure this
    distinction exists to prevent;

  * the only age reported is measured against this machine's monotonic clock.
    The PX4 timestamps inside a sample are hrt microseconds; subtracting them
    from a ROS monotonic reading yields an offset, not an age, so a test feeds a
    sample whose PX4 timestamp is a hundred thousand times the local clock and
    requires the reported age to stay small;

  * an operator message is collected where the socket is drained and reaches no
    decision. The transport's status, the bridge's send decision and the
    bridge's own status document are all pinned as unchanged by its arrival.

No ROS runtime is needed and no socket is bound: the transport is built without
its constructor, with a scripted socket standing in for the UDP endpoint and the
dialect generated from this checkout, so the CRC under test is the real one.
"""

import importlib
import importlib.util
import json
import math
import re
import sys
import types
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path


PACKAGE = Path(__file__).resolve().parents[1]
ROS_SRC = PACKAGE.parent
BRIDGE_SCRIPTS = PACKAGE / "scripts"
ADAPTER_SCRIPTS = ROS_SRC / "px4_interface" / "scripts"
REPO_ROOT = PACKAGE.parents[2]
DIALECT_XML = (REPO_ROOT / "PX4-Autopilot" / "src" / "modules" / "mavlink" / "mavlink"
               / "message_definitions" / "v1.0" / "development.xml")

MAVLINK_SOURCE = BRIDGE_SCRIPTS / "phase5_landing_mavlink.py"
BRIDGE_SOURCE = BRIDGE_SCRIPTS / "phase5_landing_heading_bridge.py"

OPERATOR_PREFIX = "PHASE5_OPERATOR_"
GEOMETRY = "PHASE5_OPERATOR_GEOMETRY"
ROLLOUT = "PHASE5_OPERATOR_ROLLOUT"
DISARM = "PHASE5_OPERATOR_DISARM"

TARGET_SYSTEM = 1
TARGET_COMPONENT = 1


def _install_ros_stubs():
    """Make ``rospy`` importable without a ROS environment, when it is not."""

    if importlib.util.find_spec("rospy") is not None:
        return ()

    rospy = types.ModuleType("rospy")
    rospy.get_param = lambda name, default=None: default
    rospy.loginfo = lambda *args, **kwargs: None
    rospy.logwarn = lambda *args, **kwargs: None
    rospy.logwarn_throttle = lambda *args, **kwargs: None

    std_msgs = types.ModuleType("std_msgs")
    msg = types.ModuleType("std_msgs.msg")

    class String:
        def __init__(self, data=""):
            self.data = data

    msg.String = String
    std_msgs.msg = msg
    stubs = {"rospy": rospy, "std_msgs": std_msgs, "std_msgs.msg": msg}
    sys.modules.update(stubs)
    return tuple(stubs)


def _import_modules():
    """The bridge, the transport and the reused Phase 3 adapter, from this tree."""

    stubbed = _install_ros_stubs()
    for name in ("phase5_landing_heading_bridge", "phase5_landing_mavlink", "semantic_adapter"):
        sys.modules.pop(name, None)
    for directory in (str(ADAPTER_SCRIPTS), str(BRIDGE_SCRIPTS)):
        while directory in sys.path:
            sys.path.remove(directory)
        sys.path.insert(0, directory)
    try:
        bridge = importlib.import_module("phase5_landing_heading_bridge")
        mavlink = importlib.import_module("phase5_landing_mavlink")
        semantic = importlib.import_module("semantic_adapter")
    finally:
        for directory in (str(ADAPTER_SCRIPTS), str(BRIDGE_SCRIPTS)):
            while directory in sys.path:
                sys.path.remove(directory)
        for stub in stubbed:
            sys.modules.pop(stub, None)
    return bridge, mavlink, semantic


BRIDGE, MAVLINK, SEMANTIC = _import_modules()

ADAPTER_PARAMETERS = dict(
    calibrated_yaw_sign=-1,
    max_visual_correction_deg=12.0,
    heading_status_max_age_sec=0.25,
    cached_advice_timeout_sec=0.60,
    relative_ttl_us=150000,
    aligned_correction_tolerance_deg=1.0,
)


def dialect_messages():
    """``{name: [field, ...]}`` for every operator message the dialect declares."""

    root = ET.parse(DIALECT_XML).getroot()
    found = {}
    for message in root.findall("messages/message"):
        name = message.get("name", "")
        if name.startswith(OPERATOR_PREFIX):
            found[name] = [field.get("name") for field in message.findall("field")]
    return found


def _wire_messages():
    """``{name: {field: declared_type}}``, for every message this suite packs."""

    root = ET.parse(DIALECT_XML).getroot()
    found = {}
    for message in root.findall("messages/message"):
        found[message.get("name", "")] = {
            field.get("name"): field.get("type") for field in message.findall("field")}
    return found


def _defaults(message_name):
    """A value for every field of a message, so only the fields under test are chosen.

    The generated Python classes take every field as a positional parameter, so a frame cannot be
    built from the two or three fields a test cares about without naming the rest. Reading the
    field list from the dialect means a field added to a message does not break this suite with a
    missing-argument error that looks like a product failure.
    """

    return {field: (b"" if field_type.startswith("char[") else 0)
            for field, field_type in _wire_messages()[message_name].items()}


def dialect():
    return MAVLINK._load_project_dialect(DIALECT_XML)


class _Sink:
    """The file object a pymavlink MAVLink instance writes packed frames to."""

    def __init__(self):
        self.data = bytearray()

    def write(self, data):
        self.data.extend(data)

    def close(self):
        pass


def frame(message_name, source_system=TARGET_SYSTEM, source_component=TARGET_COMPONENT, **fields):
    """One packed MAVLink v2 frame, as bytes, from the dialect in this checkout."""

    module = dialect()
    sink = _Sink()
    sender = module.MAVLink(sink, srcSystem=source_system, srcComponent=source_component)
    message_class = getattr(module, "MAVLink_" + message_name.lower() + "_message")
    payload = _defaults(message_name)
    payload.update(fields)
    sender.send(message_class(**payload))
    return bytes(sink.data)


def status_frame(**fields):
    payload = {"px4_boot_nonce": 5, "armed_session_id": 6, "vehicle_heading_rad_ned": 0.25,
               "vehicle_heading_timestamp": 900, "protocol_version": 1, "state": 4,
               "landing_eligible": 1}
    payload.update(fields)
    return frame(MAVLINK.STATUS_MESSAGE_NAME, **payload)


class _ScriptedSocket:
    """A UDP endpoint that yields the given packets and then reports empty."""

    def __init__(self, packets):
        self._packets = list(packets)

    def recv(self, _size):
        if not self._packets:
            raise BlockingIOError
        return self._packets.pop(0)


def transport(packets=()):
    """A real transport with its socket replaced, so nothing binds and nothing blocks."""

    built = object.__new__(MAVLINK.Phase5LandingMavlinkTransport)
    built._dialect = dialect()
    built._source_system = 245
    built._source_component = 191
    built._target_system = TARGET_SYSTEM
    built._target_component = TARGET_COMPONENT
    built._mavlink = built._new_parser()
    built._socket = _ScriptedSocket(packets)
    built._received_status = None
    built._received_monotonic_sec = 0.0
    built._operator_samples = {}
    built._operator_received_monotonic_sec = {}
    return built


class _RecordingTransport:
    """The minimum a bridge needs, for the delegation test only."""

    def __init__(self, operator):
        self.operator = operator
        self.asked = []

    def poll_status(self, now_monotonic_sec):
        return None

    def send_evidence(self, **fields):
        raise AssertionError("the operator path must never reach the send path")

    def operator_status(self, now_monotonic_sec):
        self.asked.append(now_monotonic_sec)
        return self.operator


class OperatorFieldListTest(unittest.TestCase):
    def test_the_declared_messages_are_exactly_the_ones_the_dialect_carries(self):
        declared = set(MAVLINK.OPERATOR_MESSAGE_FIELDS)
        self.assertEqual(set(dialect_messages()), declared,
                         "the transport and development.xml disagree about which operator "
                         "messages exist; a field added to one and not the other would reach an "
                         "operator as None, or never reach them at all")

    def test_each_declared_message_lists_the_dialect_fields_in_dialect_order(self):
        for name, fields in dialect_messages().items():
            with self.subTest(message=name):
                self.assertEqual(tuple(fields), MAVLINK.OPERATOR_MESSAGE_FIELDS[name])

    def test_the_names_tuple_is_the_mapping_key_order(self):
        self.assertEqual(tuple(MAVLINK.OPERATOR_MESSAGE_FIELDS), MAVLINK.OPERATOR_MESSAGE_NAMES)

    def test_the_messages_are_not_the_evidence_or_status_contract_under_another_name(self):
        for name in MAVLINK.OPERATOR_MESSAGE_NAMES:
            with self.subTest(message=name):
                self.assertNotIn(name, (MAVLINK.EVIDENCE_MESSAGE_NAME, MAVLINK.STATUS_MESSAGE_NAME))


class OperatorSampleTest(unittest.TestCase):
    def test_a_declared_field_is_copied_and_an_undeclared_one_cannot_appear(self):
        class Message:
            owner = 1
            reason_token = "vision_active"
            something_new = "not decided yet"

        sample = MAVLINK._operator_sample(Message(), ROLLOUT)
        self.assertEqual(1, sample["owner"])
        self.assertEqual("vision_active", sample["reason_token"])
        self.assertNotIn("something_new", sample)
        self.assertEqual(set(MAVLINK.OPERATOR_MESSAGE_FIELDS[ROLLOUT]), set(sample))

    def test_a_field_the_message_lacks_is_reported_as_none_rather_than_dropped(self):
        sample = MAVLINK._operator_sample(object(), DISARM)
        self.assertEqual(set(MAVLINK.OPERATOR_MESSAGE_FIELDS[DISARM]), set(sample))
        self.assertTrue(all(value is None for value in sample.values()))

    def test_padded_character_arrays_are_trimmed_to_their_text(self):
        class Message:
            state_token = b"stop_ready\x00\x00\x00\x00\x00\x00"
            clear_reason_token = "disarm\x00\x00"
            disarm_reason_token = b"landing"

        sample = MAVLINK._operator_sample(Message(), DISARM)
        self.assertEqual("stop_ready", sample["state_token"])
        self.assertEqual("disarm", sample["clear_reason_token"])
        self.assertEqual("landing", sample["disarm_reason_token"])

    def test_a_field_that_is_not_utf8_decodes_to_something_showable(self):
        class Message:
            state_token = b"\xff\xfe\x00"

        sample = MAVLINK._operator_sample(Message(), DISARM)
        self.assertIsInstance(sample["state_token"], str)
        self.assertTrue(sample["state_token"])


class OperatorStatusReportingTest(unittest.TestCase):
    def test_a_message_that_never_arrived_is_absent_and_not_old(self):
        reported = transport().operator_status(100.0)
        for name in MAVLINK.OPERATOR_MESSAGE_NAMES:
            with self.subTest(message=name):
                self.assertFalse(reported[name]["present"])
                self.assertIsNone(reported[name]["age_sec"])
                self.assertIsNone(reported[name]["received_monotonic_sec"])
                self.assertIsNone(reported[name]["sample"])

    def test_the_age_is_the_local_elapsed_time_and_not_a_px4_difference(self):
        """The sample's own timestamp is hrt microseconds and belongs to another clock.

        It is set here to 10**12 -- four orders of magnitude past the local reading the sample is
        reported at -- so any implementation that subtracted it would report a negative age, and
        any implementation that took its absolute value would report one near a million seconds.
        """

        machine = transport([frame(ROLLOUT, timestamp=10 ** 12, owner=1, reason_token=b"vision_active")])
        machine.poll_status(10.0)
        reported = machine.operator_status(10.25)
        self.assertTrue(reported[ROLLOUT]["present"])
        self.assertAlmostEqual(0.25, reported[ROLLOUT]["age_sec"])
        self.assertEqual(10.0, reported[ROLLOUT]["received_monotonic_sec"])
        self.assertEqual(10 ** 12, reported[ROLLOUT]["sample"]["timestamp"])

    def test_the_age_advances_with_the_local_clock_and_not_with_arrivals(self):
        machine = transport([frame(ROLLOUT, owner=1)])
        machine.poll_status(10.0)
        self.assertAlmostEqual(0.0, machine.operator_status(10.0)[ROLLOUT]["age_sec"])
        self.assertAlmostEqual(5.0, machine.operator_status(15.0)[ROLLOUT]["age_sec"])

    def test_a_clock_reading_before_or_off_the_scale_reports_no_age_rather_than_a_negative_one(self):
        machine = transport([frame(ROLLOUT, owner=1)])
        machine.poll_status(10.0)
        reported = machine.operator_status(9.0)
        self.assertTrue(reported[ROLLOUT]["present"], "the sample still arrived")
        self.assertIsNone(reported[ROLLOUT]["age_sec"])
        self.assertIsNone(machine.operator_status(float("nan"))[ROLLOUT]["age_sec"])
        self.assertIsNone(machine.operator_status("now")[ROLLOUT]["age_sec"])

    def test_each_message_is_reported_independently(self):
        machine = transport([frame(ROLLOUT, owner=1)])
        machine.poll_status(10.0)
        reported = machine.operator_status(10.5)
        self.assertTrue(reported[ROLLOUT]["present"])
        self.assertFalse(reported[GEOMETRY]["present"])
        self.assertFalse(reported[DISARM]["present"])

    def test_a_later_sample_replaces_an_earlier_one(self):
        machine = transport([frame(ROLLOUT, owner=0), frame(ROLLOUT, owner=1)])
        machine.poll_status(10.0)
        reported = machine.operator_status(10.0)
        self.assertEqual(1, reported[ROLLOUT]["sample"]["owner"])

    def test_the_report_is_a_copy_of_the_keys_and_not_a_live_view(self):
        machine = transport([frame(ROLLOUT, owner=1)])
        machine.poll_status(10.0)
        reported = machine.operator_status(10.0)
        reported[ROLLOUT]["sample"]["owner"] = 99
        self.assertEqual(1, machine.operator_status(10.0)[ROLLOUT]["sample"]["owner"])


class OperatorCollectionIsolatedFromTheStatusTest(unittest.TestCase):
    def test_an_operator_message_alone_produces_no_status(self):
        machine = transport([frame(GEOMETRY, reason_token=b"unknown", approach_bearing_deg=90.0)])
        self.assertIsNone(machine.poll_status(10.0))
        self.assertTrue(machine.operator_status(10.0)[GEOMETRY]["present"])

    def test_an_operator_message_does_not_refresh_or_alter_the_status(self):
        machine = transport([status_frame(), frame(ROLLOUT, owner=1), frame(DISARM, state=5)])
        first = machine.poll_status(10.0)
        self.assertIsNotNone(first)
        self.assertEqual(5, first.px4_boot_nonce)
        second = machine.poll_status(12.0)
        self.assertIs(second, first)
        self.assertEqual(900, second.vehicle_heading_timestamp)
        self.assertEqual(10.0, machine.received_monotonic_sec())

    def test_a_status_does_not_enter_the_operator_samples(self):
        machine = transport([status_frame()])
        machine.poll_status(10.0)
        reported = machine.operator_status(10.0)
        self.assertFalse(any(reported[name]["present"] for name in MAVLINK.OPERATOR_MESSAGE_NAMES))

    def test_an_operator_message_from_another_system_is_not_adopted(self):
        machine = transport([frame(ROLLOUT, source_system=42, source_component=7, owner=1)])
        machine.poll_status(10.0)
        self.assertFalse(machine.operator_status(10.0)[ROLLOUT]["present"])

    def test_a_truncated_operator_frame_does_not_blind_the_view(self):
        """A frame cut short must not leave the parser stuck mid-frame.

        A truncated datagram is consumed as the tail of the frame before it, so the frame that
        immediately follows can be lost along with it; that is byte alignment, not a decision, and
        this test does not claim otherwise. What it requires is that the parser resynchronises and
        the view resumes -- a parser left mid-frame would report nothing for the rest of the flight
        while looking exactly like a quiet link. The garbage must never be adopted either: a frame
        whose CRC fails is not a sample, so the surviving owner can never be the truncated one's.
        """

        machine = transport([frame(ROLLOUT, owner=1)[:-4],
                             frame(ROLLOUT, owner=2),
                             frame(ROLLOUT, owner=3)])
        machine.poll_status(10.0)
        reported = machine.operator_status(10.0)
        self.assertTrue(reported[ROLLOUT]["present"],
                        "the parser never resynchronised, so the operator view went blind after one "
                        "truncated frame")
        self.assertIn(reported[ROLLOUT]["sample"]["owner"], (2, 3),
                      "the truncated frame's payload was adopted as a sample")


class OperatorPathReachesNoDecisionTest(unittest.TestCase):
    """The operator messages are collected where the socket is drained and read nowhere else."""

    @classmethod
    def setUpClass(cls):
        cls.source = MAVLINK_SOURCE.read_text()
        cls.bridge_source = BRIDGE_SOURCE.read_text()

    def _method_body(self, name):
        """The dedented body of ``name`` on the transport class, to the next method."""

        start = self.source.index("\n    def %s(" % name) + 1
        following = self.source.find("\n    def ", start)
        return self.source[start:following if following != -1 else len(self.source)]

    def test_the_collection_is_confined_to_the_drain_loop_and_the_reader(self):
        """`_operator_samples` may be named in exactly two places, and no third one exists.

        A single write anywhere else -- a decision path reading a sample, or a second cache kept
        beside this one -- would make the read-only boundary a convention rather than a structure.
        Counting the name in the whole file and in the two methods that are allowed to hold it
        catches both a new use and a new alias of it.
        """

        for member in ("_operator_samples", "_operator_received_monotonic_sec"):
            with self.subTest(member=member):
                total = len(re.findall(re.escape(member) + r"\b", self.source))
                self.assertGreater(total, 0, "the transport does not collect the operator messages")
                allowed = sum(len(re.findall(re.escape(member) + r"\b", self._method_body(name)))
                              for name in ("__init__", "poll_status", "operator_status"))
                self.assertEqual(
                    total, allowed,
                    f"`{member}` is named {total} times but the constructor, the drain loop and the "
                    f"reader account for only {allowed}; an operator sample is reachable from "
                    f"somewhere a decision can see it")

    def test_the_operator_branch_continues_before_the_status_is_parsed(self):
        drain = self.source[self.source.index("def poll_status"):]
        drain = drain[:drain.index("def received_monotonic_sec")]
        branch = drain.index("if message_type in OPERATOR_MESSAGE_FIELDS:")
        status = drain.index("if message_type != STATUS_MESSAGE_NAME:")
        self.assertLess(branch, status)
        between = drain[branch:status]
        self.assertIn("continue", between,
                      "an operator message that does not `continue` falls through into the status "
                      "parse, where `message.landing_eligible` would raise or read as absent")

    def test_the_transport_sends_nothing_back(self):
        for name in MAVLINK.OPERATOR_MESSAGE_NAMES:
            with self.subTest(message=name):
                self.assertNotIn(name.lower() + "_send", self.source)

    def test_the_bridge_asks_the_transport_and_adds_no_decision_of_its_own(self):
        transport_stub = _RecordingTransport({ROLLOUT: {"present": True}})
        bridge = BRIDGE.Phase5LandingHeadingBridge(
            SEMANTIC.SemanticAdapter(SEMANTIC.AdapterConfig(**ADAPTER_PARAMETERS)),
            transport_stub, request_tx_enabled=True, status_max_age_sec=0.5)
        before = bridge.status_observation(10.0)
        observed = bridge.operator_observation(10.0)
        self.assertEqual([10.0], transport_stub.asked)
        self.assertEqual({ROLLOUT: {"present": True}}, observed["operator_messages"])
        self.assertEqual(10.0, observed["received_monotonic_sec"])
        after = bridge.status_observation(10.0)
        self.assertEqual(before, after,
                         "reading the operator view changed the bridge's own status")

    def test_the_bridge_status_does_not_carry_the_operator_fields(self):
        transport_stub = _RecordingTransport({ROLLOUT: {"present": True, "owner": 1}})
        bridge = BRIDGE.Phase5LandingHeadingBridge(
            SEMANTIC.SemanticAdapter(SEMANTIC.AdapterConfig(**ADAPTER_PARAMETERS)),
            transport_stub, request_tx_enabled=True, status_max_age_sec=0.5)
        status = bridge.status_observation(10.0)
        encoded = json.dumps(status, sort_keys=True)
        self.assertNotIn("operator", encoded,
                         "PX4's records must not be folded into the document the gate reads as this "
                         "node's own decision record")
        self.assertIn("px4_status_age_sec", encoded)

    def test_the_node_publishes_the_operator_view_on_its_own_topic(self):
        self.assertIn('rospy.Publisher("~operator_status", String, queue_size=1)', self.bridge_source)
        publisher = self.bridge_source.index('rospy.Publisher("~operator_status"')
        callback = self.bridge_source.index("def _publish_status")
        self.assertLess(publisher, callback)
        body = self.bridge_source[callback:]
        self.assertIn("self._bridge.operator_observation(now)", body,
                      "the operator view is never published")

    def test_the_operator_view_is_published_on_the_timer_even_when_nothing_arrives(self):
        """An age can only be seen to grow in a document that is written while nothing arrives.

        A timer callback runs whether or not a frame has arrived, so publishing from it is what
        makes a quiet link visible. The publish must therefore be unconditional inside that
        callback: behind an ``if``, the operator's view would freeze at its last arrival and look
        exactly like a live one.
        """

        callback = self.bridge_source.index("def _publish_status")
        body = self.bridge_source[callback:]
        following = body.find("\n    def ", 1)
        body = body[:following if following != -1 else len(body)]
        self.assertIn("self._bridge.operator_observation(now)", body)
        for line in body.splitlines():
            if "operator_observation" in line:
                self.assertEqual(len(line) - len(line.lstrip()), 8,
                                 "the operator publish is nested inside a conditional in the timer "
                                 "callback, so a quiet link would stop being shown")

    def test_the_bridge_never_names_an_operator_message_as_something_to_send(self):
        for name in MAVLINK.OPERATOR_MESSAGE_NAMES:
            with self.subTest(message=name):
                self.assertNotIn(name, self.bridge_source.upper(),
                                 "the bridge names a read-only operator message; the only thing it "
                                 "sends is PHASE5_LANDING_EVIDENCE")


class OperatorNumbersAreNotCoercedTest(unittest.TestCase):
    def test_a_null_time_is_not_reported_as_the_epoch(self):
        machine = transport([frame(ROLLOUT, timestamp=0, owner=1)])
        machine.poll_status(10.0)
        sample = machine.operator_status(10.0)[ROLLOUT]["sample"]
        self.assertEqual(0, sample["timestamp"])
        self.assertFalse(math.isnan(sample["timestamp"]))


if __name__ == "__main__":
    unittest.main()

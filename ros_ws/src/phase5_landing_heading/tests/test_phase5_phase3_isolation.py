#!/usr/bin/env python3
"""Phase 3 isolation guard for the Phase 5 landing heading chain.

Two things are asserted here:

1. The Phase 3 sources the Phase 5 chain reuses are byte-identical to the
   revisions this package was written against.  Any later edit to those files
   fails loudly, because the Phase 5 chain would silently change behaviour with
   them (this package imports them, it does not fork them).
2. The Phase 5 instance cannot collide with the running Phase 3 chain: distinct
   MAVLink rx ports, and no Phase 5 publisher on a Phase 3 topic name.  The one
   Phase 3 topic the Phase 5 chain touches is the bridge status, read-only.
"""

import ast
import hashlib
import io
from pathlib import Path
import re
import sys
import tokenize
import unittest


PACKAGE = Path(__file__).resolve().parents[1]
SCRIPTS = PACKAGE / "scripts"
REPO_ROOT = Path(__file__).resolve().parents[4]

PX4_INTERFACE_SCRIPTS = REPO_ROOT / "ros_ws" / "src" / "px4_interface" / "scripts"
RUNWAY_VISION_SCRIPTS = REPO_ROOT / "ros_ws" / "src" / "runway_vision" / "scripts"

# SHA-256 recorded at Phase 5 authoring time.  If one of these changes, the
# Phase 3 chain was modified under the Phase 5 instance: re-verify the shared
# semantics before updating the literal.
FROZEN_PHASE3_SHA256 = {
    "ros_ws/src/px4_interface/scripts/semantic_adapter.py":
        "67d3e759342418cff76a9b789b71cbcc0e00d139486fcd7da4ec00de70d6a9a9",
    "ros_ws/src/px4_interface/scripts/ground_alignment_bridge.py":
        "f2ccc1247171a31f6d50334886408e946d9d627aac1c5609f6b5b59d0118679a",
    "ros_ws/src/px4_interface/scripts/ground_alignment_mavlink.py":
        "b347bb06570b39d8821fa89d538b634fb6a45b62ee45512aab77ef5ffbffde37",
    "ros_ws/src/runway_vision/scripts/runway_vision_node.py":
        "aed878217bc2e57b2f7f3a5571a37fc91dd2b51c753072e90648a183a6a16ae4",
}

PHASE3_STATUS_TOPIC = "/phase3_ground_alignment_bridge/status"

PHASE3_TOPIC_NAMES = (
    "/runway_vision/interface_valid",
    "/runway_vision/heading_error_deg",
    "/runway_vision/lateral_error_runway_half_width",
    "/runway_vision/confidence",
    "/runway_vision/heading_error_source",
    "/runway_vision/image_age_ms",
    "/runway_vision/pipeline_latency_ms",
    "/phase2/takeoff_heading_guidance/guidance_command",
    "/phase2/runway_state_estimation/state",
    PHASE3_STATUS_TOPIC,
)

PHASE5_SOURCES = (
    SCRIPTS / "phase5_heading_gate.py",
    SCRIPTS / "phase5_landing_heading_gate.py",
    SCRIPTS / "phase5_landing_heading_bridge.py",
    # The Phase 5 transport is part of the chain whose namespace isolation is asserted here. It
    # carries its own message pair on its own ports precisely so that the Phase 3 transport --
    # byte-frozen above -- is never extended to carry Phase 5 fields.
    SCRIPTS / "phase5_landing_mavlink.py",
)

_ENDPOINT_RE = re.compile(
    r'~mavlink_(tx|rx)_endpoint",\s*"udp://127\.0\.0\.1:(\d+)"'
)


def sha256_of(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def code_only(path):
    """A module's executable text: comments and docstrings removed.

    The isolation scans below look for a forbidden *name*. A module whose docstring explains why
    it does not use the Phase 3 transport would fail a naive scan of the whole file, and the
    cheapest way to pass would be to delete the explanation. So the negative scans read code.
    """

    source = path.read_text()
    lines = source.splitlines()
    for node in ast.walk(ast.parse(source)):
        if not isinstance(node, (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)):
            continue
        body = getattr(node, "body", None)
        if not body:
            continue
        first = body[0]
        if (isinstance(first, ast.Expr) and isinstance(first.value, ast.Constant)
                and isinstance(first.value.value, str)):
            for index in range(first.lineno - 1, first.end_lineno):
                lines[index] = ""
    for token in tokenize.generate_tokens(io.StringIO(source).readline):
        if token.type == tokenize.COMMENT:
            row, column = token.start
            lines[row - 1] = lines[row - 1][:column]
    return "\n".join(lines)


def endpoint_ports(path):
    return {direction: port for direction, port in _ENDPOINT_RE.findall(path.read_text())}


def _topic_literals(source, test_case, call):
    """Every topic reachable through a ``rospy.Publisher``/``rospy.Subscriber`` call.

    A quoted literal is used directly; a ``self._x`` variable is resolved through
    the default of the ``rospy.get_param("~x_topic", "<default>")`` it is built
    from, which is exactly what a launch file overrides.
    """

    topics = []
    for match in re.finditer(re.escape(call) + r"\(\s*([^,\)]+)", source):
        argument = match.group(1).strip()
        if argument[:1] in ('"', "'"):
            topics.append(argument.strip("\"'"))
            continue
        variable = argument.rsplit(".", 1)[-1]
        assignment = re.search(
            r"self\.%s\s*=\s*str\(\s*rospy\.get_param\(\s*\"[^\"]+\",\s*\"([^\"]*)\""
            % re.escape(variable),
            source,
            re.S,
        )
        test_case.assertIsNotNone(
            assignment,
            f"{call} topic {argument!r} is not a literal and has no resolvable param default",
        )
        topics.append(assignment.group(1))
    return topics


def publisher_topic_literals(source, test_case):
    return _topic_literals(source, test_case, "rospy.Publisher")


def subscriber_topic_literals(source, test_case):
    return _topic_literals(source, test_case, "rospy.Subscriber")


class Phase3SourcesAreFrozenTest(unittest.TestCase):
    def test_recorded_hashes_match_the_repository(self):
        for relative_path, expected in FROZEN_PHASE3_SHA256.items():
            path = REPO_ROOT / relative_path
            with self.subTest(path=relative_path):
                self.assertTrue(path.is_file(), f"{path} is missing")
                self.assertEqual(
                    expected,
                    sha256_of(path),
                    f"{relative_path} drifted from the revision the Phase 5 chain was "
                    "verified against; Phase 3 was edited and Phase 5 reuses it",
                )

    def test_the_four_reused_sources_are_the_hashed_ones(self):
        self.assertEqual(4, len(FROZEN_PHASE3_SHA256))
        for path in (PX4_INTERFACE_SCRIPTS / "semantic_adapter.py",
                     PX4_INTERFACE_SCRIPTS / "ground_alignment_bridge.py",
                     PX4_INTERFACE_SCRIPTS / "ground_alignment_mavlink.py",
                     RUNWAY_VISION_SCRIPTS / "runway_vision_node.py"):
            self.assertTrue(path.is_file(), f"{path} is missing")


class Phase3OneWayPauseIsIntactTest(unittest.TestCase):
    """The Phase 3 vision node still latches its one-way pause, unmodified."""

    @classmethod
    def setUpClass(cls):
        cls.source = (RUNWAY_VISION_SCRIPTS / "runway_vision_node.py").read_text()

    def test_handoff_callback_and_model_release_are_present(self):
        self.assertIn("def _handoff_status_callback", self.source)
        self.assertIn("self.engine = None", self.source)
        self.assertIn("gc.collect()", self.source)

    def test_pause_is_one_way_and_defaults_on(self):
        self.assertIn('rospy.get_param("~disable_after_handoff", True)', self.source)
        self.assertIn("def _pause_phase3_inference", self.source)
        set_true = [match.start() for match in
                    re.finditer(r"self\.phase3_paused_after_handoff\s*=\s*True", self.source)]
        set_false = [match.start() for match in
                     re.finditer(r"self\.phase3_paused_after_handoff\s*=\s*False", self.source)]
        self.assertEqual(1, len(set_true), "the pause must be latched in exactly one place")
        # The only False assignment is the constructor initialization: nothing
        # in the running node ever clears the latch again.
        self.assertEqual(1, len(set_false))
        self.assertLess(set_false[0], self.source.index("def image_callback"))

    def test_handoff_status_subscription_is_behind_the_disable_flag(self):
        self.assertIn(
            "handoff_status_topic, String, self._handoff_status_callback, queue_size=1",
            self.source,
        )
        self.assertIn("if self.disable_after_handoff:", self.source)
        self.assertIn("self.handoff_status_sub = None", self.source)


class MavlinkEndpointSeparationTest(unittest.TestCase):
    def test_phase5_endpoints_are_distinct_from_phase3(self):
        phase3 = endpoint_ports(PX4_INTERFACE_SCRIPTS / "ground_alignment_bridge.py")
        phase5 = endpoint_ports(SCRIPTS / "phase5_landing_heading_bridge.py")
        self.assertEqual({"tx": "14580", "rx": "14540"}, phase3)
        self.assertEqual({"tx": "14581", "rx": "14541"}, phase5)
        for direction in ("tx", "rx"):
            self.assertNotEqual(phase3[direction], phase5[direction],
                                f"Phase 5 {direction} must not reuse the Phase 3 rx/tx port")
        # Cross-collision would also be fatal: the two companion sockets must
        # not share any port in either direction.
        self.assertEqual(set(), set(phase3.values()) & set(phase5.values()))


class Phase5TransportIsIndependentTest(unittest.TestCase):
    """The Phase 5 transport must not be the Phase 3 transport under another name.

    The Phase 3 transport is byte-frozen above, so extending it to carry the Phase 5 message pair
    would fail the hash checks -- but a *copy* of it, edited freely, would not. Copying is what
    this class forbids, because a copy is what makes the two chains drift apart silently later.
    """

    @classmethod
    def setUpClass(cls):
        cls.source = (SCRIPTS / "phase5_landing_mavlink.py").read_text()
        cls.code = code_only(SCRIPTS / "phase5_landing_mavlink.py")

    def test_it_does_not_import_subclass_or_name_the_phase3_transport(self):
        for forbidden in ("ground_alignment_mavlink", "GroundAlignmentMavlinkTransport",
                          "ground_alignment_request"):
            self.assertNotIn(forbidden, self.code)

    def test_it_carries_its_own_message_pair(self):
        self.assertIn('EVIDENCE_MESSAGE_NAME = "PHASE5_LANDING_EVIDENCE"', self.source)
        self.assertIn('STATUS_MESSAGE_NAME = "PHASE5_LANDING_STATUS"', self.source)
        self.assertNotIn("GROUND_ALIGNMENT_REQUEST", self.code)
        self.assertNotIn("GROUND_ALIGNMENT_STATUS", self.code)

    def test_it_generates_its_dialect_into_a_private_directory(self):
        self.assertIn("fixedwing_phase5_mavlink", self.source)
        self.assertNotIn("fixedwing_phase3_mavlink", self.code)


class Phase5PublishesNoPhase3TopicTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.sources = {path.name: path.read_text() for path in PHASE5_SOURCES}

    def test_pure_decision_module_has_no_ros_pub_sub_at_all(self):
        source = self.sources["phase5_heading_gate.py"]
        self.assertNotIn("rospy.Publisher(", source)
        self.assertNotIn("rospy.Subscriber(", source)

    def test_every_publisher_topic_is_a_phase5_or_private_topic(self):
        for name in ("phase5_landing_heading_gate.py", "phase5_landing_heading_bridge.py"):
            topics = publisher_topic_literals(self.sources[name], self)
            self.assertTrue(topics, f"{name} has no resolvable publisher topic")
            for topic in topics:
                with self.subTest(source=name, topic=topic):
                    self.assertTrue(
                        topic.startswith("~") or topic.startswith("/phase5/"),
                        f"{name} publishes on {topic!r}, which is outside the Phase 5 namespace",
                    )

    def test_no_publisher_uses_a_phase3_topic_name(self):
        for name, source in self.sources.items():
            published = publisher_topic_literals(source, self)
            for phase3_topic in PHASE3_TOPIC_NAMES:
                with self.subTest(source=name, topic=phase3_topic):
                    self.assertNotIn(phase3_topic, published)
            # The Phase 3 status topic is the single allowed Phase 3 reference,
            # and it is handled by the read-only subscription test below.
            for phase3_topic in PHASE3_TOPIC_NAMES:
                if phase3_topic == PHASE3_STATUS_TOPIC:
                    continue
                with self.subTest(source=name, topic=phase3_topic):
                    self.assertNotIn(phase3_topic, source,
                                     f"{name} names a Phase 3 topic; publishing there is forbidden")

    def test_the_only_phase3_topic_reference_is_a_read_only_subscription(self):
        gate_source = self.sources["phase5_landing_heading_gate.py"]
        lines = gate_source.splitlines()
        hits = [index for index, line in enumerate(lines) if PHASE3_STATUS_TOPIC in line]
        self.assertEqual(1, len(hits),
                         "the gate must read the Phase 3 bridge status exactly once")
        window = "\n".join(lines[max(0, hits[0] - 3):hits[0] + 3])
        self.assertIn("get_param", window, "the Phase 3 status topic must be a param read")
        self.assertNotIn("Publisher", window)
        self.assertIn("rospy.Subscriber(self._phase3_status_topic", gate_source)
        self.assertNotIn("rospy.Publisher(self._phase3_status_topic", gate_source)
        self.assertIn(PHASE3_STATUS_TOPIC,
                      subscriber_topic_literals(gate_source, self),
                      "the Phase 3 status topic must be subscribed, read-only")

        bridge_source = self.sources["phase5_landing_heading_bridge.py"]
        self.assertNotIn(PHASE3_STATUS_TOPIC, bridge_source)

    def test_gate_publishes_the_gated_topic_and_the_bridge_reads_it(self):
        gated = "/phase5/landing_heading_gate/gated_guidance_command"
        ungated = "/phase5/takeoff_heading_guidance/guidance_command"
        gate_source = self.sources["phase5_landing_heading_gate.py"]
        bridge_source = self.sources["phase5_landing_heading_bridge.py"]

        self.assertIn(gated, publisher_topic_literals(gate_source, self))
        self.assertIn(ungated, subscriber_topic_literals(gate_source, self))
        self.assertIn(gated, subscriber_topic_literals(bridge_source, self))
        self.assertNotIn(ungated, bridge_source)


class LaunchNamespaceIsolationTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import xml.etree.ElementTree as ET

        cls.root = ET.parse(str(PACKAGE / "launch" / "phase5_landing_heading.launch")).getroot()
        cls.group = cls.root.find("group")
        cls.args = {
            arg.get("name"): arg.get("default") for arg in cls.root.findall("arg")
        }

    def test_launch_declares_the_phase5_namespace(self):
        self.assertIsNotNone(self.group)
        self.assertEqual("phase5", self.group.get("ns"))
        self.assertEqual([], self.root.findall("node"))
        self.assertEqual([], self.root.findall("include"))

    def _resolve(self, value):
        """Resolve $(arg ...) with the declared defaults, so values are compared post-roslaunch."""

        for _ in range(5):
            match = re.search(r"\$\(arg ([A-Za-z0-9_]+)\)", value or "")
            if match is None:
                return value or ""
            value = value[:match.start()] + str(self.args[match.group(1)]) + value[match.end():]
        raise AssertionError(f"argument substitution did not terminate for {value!r}")

    def test_no_absolute_topic_parameter_points_at_a_phase3_topic(self):
        for node in self.group.findall("node"):
            for param in node.findall("param"):
                name = param.get("name") or ""
                value = self._resolve(param.get("value"))
                if not name.endswith("_topic") or not value.startswith("/"):
                    continue
                with self.subTest(node=node.get("name"), param=name, value=value):
                    if value == PHASE3_STATUS_TOPIC:
                        self.assertEqual("phase5_landing_heading_gate", node.get("name"))
                        self.assertEqual("phase3_status_topic", name)
                        continue
                    self.assertTrue(
                        value.startswith("/phase5/"),
                        f"{node.get('name')}/{name}={value!r} leaves the Phase 5 namespace",
                    )


if __name__ == "__main__":
    unittest.main()

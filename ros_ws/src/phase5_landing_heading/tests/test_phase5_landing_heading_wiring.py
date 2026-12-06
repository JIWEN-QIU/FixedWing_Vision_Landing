#!/usr/bin/env python3
"""Source- and file-level contract tests for the Phase 5 launch and nodes.

These tests read the launch file and the node sources as text/XML.  They never
call ``rospy.init_node``, never start roscore or roslaunch, and never touch a
simulator.  The single import test is guarded so it cannot run a MAVLink or
socket bind at import time.
"""

import ast
import importlib
import importlib.util
import io
import re
from pathlib import Path
import sys
import textwrap
import tokenize
import unittest
import xml.etree.ElementTree as ET


PACKAGE = Path(__file__).resolve().parents[1]
SCRIPTS = PACKAGE / "scripts"
LAUNCH = PACKAGE / "launch" / "phase5_landing_heading.launch"

if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

GATE_NODE_SOURCE = SCRIPTS / "phase5_landing_heading_gate.py"
BRIDGE_NODE_SOURCE = SCRIPTS / "phase5_landing_heading_bridge.py"

GATED_TOPIC = "/phase5/landing_heading_gate/gated_guidance_command"
PHASE5_GUIDANCE_TOPIC = "/phase5/takeoff_heading_guidance/guidance_command"
PHASE3_STATUS_TOPIC = "/phase3_ground_alignment_bridge/status"
PHASE3_MAVLINK_PORTS = {"14580", "14540"}
PHASE5_MAVLINK_TX = "udp://127.0.0.1:14581"
PHASE5_MAVLINK_RX = "udp://127.0.0.1:14541"


ARG_RE = re.compile(r"\$\(arg ([A-Za-z0-9_]+)\)")


def code_only(path):
    """A module's executable text: comments and docstrings removed.

    The scans below look for a forbidden *name*. A module that explains in its docstring why it
    does not use `GroundAlignmentBridge` would fail a naive scan of the whole file, which would
    push that explanation out of the source -- the opposite of what these tests are for. So the
    negative scans read code, and the positive ones still read the raw file.
    """

    source = path.read_text()
    lines = source.splitlines()
    tree = ast.parse(source)
    for node in ast.walk(tree):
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


def launch_args(root):
    return {arg.get("name"): arg.get("default") for arg in root.findall("arg")}


def resolve(value, args, depth=0):
    """Resolve ``$(arg x)`` exactly as roslaunch would, using the declared defaults."""

    if depth > 5:
        raise AssertionError(f"argument substitution for {value!r} did not terminate")
    match = ARG_RE.search(value or "")
    if match is None:
        return value
    name = match.group(1)
    if name not in args:
        raise AssertionError(f"undeclared launch argument {name!r} used in {value!r}")
    resolved = value[:match.start()] + str(args[name]) + value[match.end():]
    return resolve(resolved, args, depth + 1)


def node_params(node):
    return {param.get("name"): param.get("value") for param in node.findall("param")}


class LaunchFileShapeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.root = ET.parse(str(LAUNCH)).getroot()

    def test_everything_lives_under_the_phase5_namespace(self):
        tags = [child.tag for child in self.root]
        self.assertEqual([], self.root.findall("node"), "no node may sit outside the group")
        self.assertEqual([], self.root.findall("include"), "Phase 5 includes no other launch")
        self.assertEqual({"arg", "group"}, set(tags))
        groups = self.root.findall("group")
        self.assertEqual(1, len(groups))
        self.assertEqual("phase5", groups[0].get("ns"))

    def test_expected_nodes_are_inside_the_group(self):
        group = self.root.find("group")
        nodes = {(node.get("name"), node.get("pkg"), node.get("type")) for node in group.findall("node")}
        self.assertIn(("runway_vision", "phase5_landing_heading", "phase5_runway_vision_launcher.py"), nodes)
        wrapper = (Path(__file__).resolve().parents[1] / "scripts/phase5_runway_vision_launcher.py").read_text()
        self.assertIn("runway_vision_node.py", wrapper)
        self.assertIn("module['RunwayVisionNode']()", wrapper)
        self.assertIn("Phase5VisionLifecycle", wrapper)
        self.assertIn(
            ("runway_state_estimation", "runway_state_estimator", "runway_state_estimation.py"), nodes
        )
        self.assertIn(
            ("takeoff_heading_guidance", "fixedwing_visual_guidance",
             "takeoff_heading_guidance_node.py"), nodes
        )
        self.assertIn(
            ("phase5_landing_heading_gate", "phase5_landing_heading",
             "phase5_landing_heading_gate.py"), nodes
        )
        self.assertIn(
            ("phase5_landing_heading_bridge", "phase5_landing_heading",
             "phase5_landing_heading_bridge.py"), nodes
        )

    def test_launch_starts_no_simulator_px4_or_roscore(self):
        forbidden = ("simulator", "sitl", "gazebo", "roscore", "mavros", "px4")
        group = self.root.find("group")
        for node in group.findall("node"):
            for attribute in ("pkg", "type", "name", "args", "launch-prefix"):
                value = (node.get(attribute) or "").lower()
                for token in forbidden:
                    self.assertNotIn(
                        token, value,
                        f"node {node.get('name')} {attribute}={value!r} looks like a launch of {token}",
                    )

    def test_no_global_parameter_is_written(self):
        self.assertEqual([], self.root.findall("param"))


class LaunchNodeConfigurationTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.root = ET.parse(str(LAUNCH)).getroot()
        cls.group = cls.root.find("group")
        cls.nodes = {node.get("name"): node for node in cls.group.findall("node")}
        cls.args = launch_args(cls.root)
        cls.params = {
            name: {key: resolve(value, cls.args) for key, value in node_params(node).items()}
            for name, node in cls.nodes.items()
        }

    def test_vision_instance_survives_the_handoff(self):
        params = self.params["runway_vision"]
        self.assertEqual("false", params["disable_after_handoff"].strip().lower())

    def test_vision_instance_uses_its_own_image_topic(self):
        params = self.params["runway_vision"]
        self.assertNotEqual("/front_camera/image_raw", params["image_topic"])
        self.assertTrue(params["image_topic"].startswith("/phase5/"))

    def test_vision_instance_keeps_phase3_inference_calibration(self):
        params = self.params["runway_vision"]
        self.assertEqual("384", params["inference_width"])
        self.assertEqual("168", params["inference_height"])
        self.assertTrue(params["checkpoint"].endswith("best.pt"))
        self.assertEqual("bottom_anchor", params["mask_cleaning"])
        self.assertEqual("0.65", params["mask_anchor_row_ratio"])
        self.assertEqual("0.98", params["mask_bottom_row_ratio"])
        self.assertEqual("true", params["temporal_smoothing"])
        self.assertEqual("0.82", params["control_row_ratio"])
        self.assertEqual("16", params["search_radius"])
        self.assertEqual("true", params["prefer_observed_span_for_lateral"])
        self.assertEqual("auto", params["heading_error_source"])
        self.assertEqual("cpu", params["device"])
        self.assertEqual("15", params["max_fps"])

    def test_phase5_chain_is_wired_to_phase5_topics(self):
        estimator = self.params["runway_state_estimation"]
        self.assertEqual("/phase5/runway_vision/interface_valid", estimator["interface_valid_topic"])
        self.assertEqual("/phase5/runway_vision/heading_error_deg", estimator["heading_topic"])
        self.assertEqual(
            "/phase5/runway_vision/lateral_error_runway_half_width", estimator["lateral_topic"]
        )
        self.assertEqual("/phase5/runway_vision/confidence", estimator["confidence_topic"])
        self.assertEqual(
            "/phase5/runway_vision/heading_error_source", estimator["heading_source_topic"]
        )
        self.assertEqual("/phase5/runway_vision/pipeline_latency_ms", estimator["image_age_topic"])
        self.assertEqual("0.75", estimator["max_age_sec"])

    def test_estimator_state_topic_matches_guidance_subscription(self):
        estimator_name = self.nodes["runway_state_estimation"].get("name")
        expected = f"/phase5/{estimator_name}/state"
        self.assertEqual(expected, self.params["takeoff_heading_guidance"]["runway_state_topic"])

    def test_guidance_command_topic_is_the_phase5_guidance_topic(self):
        guidance_name = self.nodes["takeoff_heading_guidance"].get("name")
        self.assertEqual(
            f"/phase5/{guidance_name}/guidance_command",
            self.params["phase5_landing_heading_gate"]["guidance_command_topic"],
        )
        self.assertEqual(PHASE5_GUIDANCE_TOPIC,
                         self.params["phase5_landing_heading_gate"]["guidance_command_topic"])
        self.assertEqual("12.0",
                         self.params["takeoff_heading_guidance"]["max_visual_correction_deg"])

    def test_gate_reads_the_phase3_status_read_only(self):
        params = self.params["phase5_landing_heading_gate"]
        self.assertEqual(PHASE3_STATUS_TOPIC, params["phase3_status_topic"])
        self.assertEqual(0.5, float(params["handoff_status_max_age_sec"]))

    def test_gate_corroborates_the_handoff_with_the_phase5_bridge_status(self):
        """The Phase 3 status alone is replayable; the second input is what is not.

        The Phase 3 bridge caches its last status and re-publishes it on a timer, so a
        fresh receipt time on that topic proves only that the publisher is alive.  The
        gate therefore also reads the Phase 5 bridge status, whose ``px4_status_age_sec``
        is stamped by the Phase 5 transport when it parses a real PX4 frame.
        """

        params = self.params["phase5_landing_heading_gate"]
        bridge_name = self.nodes["phase5_landing_heading_bridge"].get("name")
        # Pinned to the topic the Phase 5 bridge actually publishes its own ~status on.
        self.assertEqual(f"/phase5/{bridge_name}/status", params["px4_status_topic"])
        self.assertEqual(0.5, float(params["px4_status_max_age_sec"]))
        # It is a Phase 5-owned topic, not another Phase 3 read.
        self.assertNotEqual(PHASE3_STATUS_TOPIC, params["px4_status_topic"])
        self.assertTrue(params["px4_status_topic"].startswith("/phase5/"))

    def test_gate_output_is_the_bridge_input(self):
        gate_params = self.params["phase5_landing_heading_gate"]
        bridge_params = self.params["phase5_landing_heading_bridge"]
        self.assertEqual(GATED_TOPIC, gate_params["gated_guidance_command_topic"])
        self.assertEqual(GATED_TOPIC, bridge_params["guidance_command_topic"])

    def test_bridge_gate_status_topic_matches_the_gate_node_resolution(self):
        # The gate node's own ~status resolves under /phase5/<node name>/status.
        gate_name = self.nodes["phase5_landing_heading_gate"].get("name")
        self.assertEqual(
            f"/phase5/{gate_name}/status",
            self.params["phase5_landing_heading_bridge"]["gate_status_topic"],
        )

    def test_bridge_never_subscribes_the_ungated_topic(self):
        bridge_params = self.params["phase5_landing_heading_bridge"]
        self.assertNotEqual(PHASE5_GUIDANCE_TOPIC, bridge_params["guidance_command_topic"])

    def test_bridge_transmits(self):
        self.assertEqual("true",
                         self.params["phase5_landing_heading_bridge"]["request_tx_enabled"])

    def test_bridge_endpoints_are_phase5_scoped(self):
        params = self.params["phase5_landing_heading_bridge"]
        self.assertEqual(PHASE5_MAVLINK_TX, params["mavlink_tx_endpoint"])
        self.assertEqual(PHASE5_MAVLINK_RX, params["mavlink_rx_endpoint"])
        used = {params["mavlink_tx_endpoint"].rsplit(":", 1)[1],
                params["mavlink_rx_endpoint"].rsplit(":", 1)[1]}
        self.assertEqual(set(), used & PHASE3_MAVLINK_PORTS)

    def test_bridge_keeps_the_phase3_calibration_block(self):
        params = self.params["phase5_landing_heading_bridge"]
        self.assertEqual("12.0", params["max_visual_correction_deg"])
        self.assertEqual("0.25", params["heading_status_max_age_sec"])
        self.assertEqual("0.60", params["cached_advice_timeout_sec"])
        self.assertEqual("150000", params["relative_ttl_us"])
        self.assertEqual("1.0", params["aligned_correction_tolerance_deg"])
        self.assertEqual("1", params["target_system"])
        self.assertEqual("1", params["target_component"])
        self.assertIn("development.xml", params["dialect_xml"])

    def test_bridge_bounds_the_age_of_the_px4_landing_status(self):
        """The Phase 5 status is what authorizes steering, so its age must be bounded here.

        The gate's own `handoff_status_max_age_sec` bounds the Phase 3 *handoff* status, which is
        a different link. Inheriting that bound would leave the Phase 5 eligibility signal -- the
        one thing that can authorize a send -- with no freshness rule at all on the bridge side.
        """
        params = self.params["phase5_landing_heading_bridge"]
        self.assertIn("handoff_status_max_age_sec", params)
        self.assertEqual(0.5, float(params["handoff_status_max_age_sec"]))

    def test_bridge_has_no_retired_phase3_bridge_parameters(self):
        """`stale_guidance_hold_sec` / `enable_gcs_heartbeat` were the Phase 3 bridge's knobs.

        They are dropped rather than accepted-and-ignored: a launch that still sets a knob the
        node no longer reads is a launch that looks configured and is not.
        """
        params = self.params["phase5_landing_heading_bridge"]
        self.assertNotIn("stale_guidance_hold_sec", params)
        self.assertNotIn("enable_gcs_heartbeat", params)

    def test_launch_exposes_the_expected_arguments(self):
        args = {arg.get("name"): arg.get("default") for arg in self.root_args()}
        for name in ("mavlink_tx_endpoint", "mavlink_rx_endpoint", "dialect_xml",
                     "target_system", "target_component", "calibrated_yaw_sign"):
            self.assertIn(name, args)
        self.assertEqual(PHASE5_MAVLINK_TX, args["mavlink_tx_endpoint"])
        self.assertEqual(PHASE5_MAVLINK_RX, args["mavlink_rx_endpoint"])
        self.assertEqual("0", args["calibrated_yaw_sign"])
        self.assertIn("development.xml", args["dialect_xml"])

    def root_args(self):
        return ET.parse(str(LAUNCH)).getroot().findall("arg")


class GateNodeSourceTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.source = GATE_NODE_SOURCE.read_text()

    def test_node_name_and_topics(self):
        self.assertIn('rospy.init_node("phase5_landing_heading_gate")', self.source)
        self.assertIn('"~guidance_command_topic", "/phase5/takeoff_heading_guidance/guidance_command"',
                      self.source)
        self.assertIn('"~phase3_status_topic", "/phase3_ground_alignment_bridge/status"',
                      self.source)
        self.assertIn(
            '"~px4_status_topic", "/phase5/phase5_landing_heading_bridge/status"',
            self.source,
        )
        self.assertIn(
            '"~gated_guidance_command_topic", "/phase5/landing_heading_gate/gated_guidance_command"',
            self.source,
        )

    def test_gate_decision_comes_only_from_the_pure_module(self):
        self.assertIn("from phase5_heading_gate import", self.source)
        self.assertIn("Phase5HeadingGate", self.source)
        # No local re-implementation of the handoff policy.
        self.assertNotIn("px4_handoff_eligible", self.source)
        self.assertNotIn("handoff_eligible", self.source)

    def _method_body(self, source, name):
        """The dedented body of ``name``, up to the next method at the same indentation."""
        start_match = re.search(rf"^    def {re.escape(name)}\(", source, re.MULTILINE)
        self.assertIsNotNone(start_match, f"{name} is not defined on the gate node")
        start = source.index("\n", start_match.start()) + 1
        following = re.search(r"^    def ", source[start:], re.MULTILINE)
        return source[start:start + following.start()] if following else source[start:]

    def test_gate_forwards_the_received_payload_unchanged(self):
        body = textwrap.dedent(self.source)
        self.assertIn("self._gated_pub.publish(msg)", body)

    def test_the_forwarding_callback_consults_the_gate_before_publishing(self):
        """The one-publish-site count alone does not show the publish is *gated*.

        An adversarial pass deleted the `self._gate.evaluate(...)` check from
        `_guidance_callback` -- leaving a node that forwards every guidance payload it receives,
        before the handoff, which is the property the Phase 5 gate exists to hold -- and the
        original assertion here still passed, because the publish line was untouched. Counting
        publish sites says nothing about what guards them, so this test reads the callback and
        requires the gate evaluation to come first, with the early return between it and the
        publish.
        """
        source = textwrap.dedent(self.source)
        callback = self._method_body(source, "_guidance_callback")

        self.assertIn("self._gate.evaluate(", callback,
                      "the guidance callback must consult the pure gate before forwarding")
        self.assertIn("return", callback,
                      "a closed gate must return without publishing")

        evaluate_at = callback.index("self._gate.evaluate(")
        return_at = callback.index("return", evaluate_at)
        publish_at = callback.index("self._gated_pub.publish(")
        self.assertLess(evaluate_at, return_at,
                        "the gate is not evaluated before the early return")
        self.assertLess(return_at, publish_at,
                        "the publish is not behind the gate's early return, so a closed gate "
                        "still forwards")

    def test_the_gated_topic_has_no_second_route(self):
        """`_gated_pub` must be used in exactly two places: its construction and the gated publish.

        An aliased bypass (`self._bypass = self._gated_pub`, or a second subscriber callback that
        publishes through it) defeats a count of `self._gated_pub.publish(` by using another name,
        so this test locates every use instead of counting one spelling of one of them.
        """
        source = textwrap.dedent(self.source)
        self.assertEqual(
            1, len(re.findall(r"self\._gated_pub\s*=\s*rospy\.Publisher\(", source)),
            "the gated topic must be constructed exactly once")
        self.assertEqual(
            0, len(re.findall(r"=\s*self\._gated_pub\b(?!\.publish)", source)),
            "no attribute may alias the gated publisher, which would open a second route to the "
            "gated topic without going through the gate",
        )

        callback = self._method_body(source, "_guidance_callback")
        total = len(re.findall(r"self\._gated_pub", source))
        in_callback = len(re.findall(r"self\._gated_pub", callback))
        # One construction, plus the single publish inside the gated callback.
        self.assertEqual(total, 2,
                         f"`self._gated_pub` is used {total} times; it may only be constructed once "
                         f"and published once, from the gate-guarded callback")
        self.assertEqual(in_callback, 1,
                         "the only publish to the gated topic must be the one inside the "
                         "gate-guarded callback")

    def test_gate_publishes_status_fields(self):
        for field in ('"gate_open"', '"reason"', '"reason_text"', '"status_age_sec"',
                      '"handoff_observed"', '"px4_status_age_sec"', '"px4_status_topic"'):
            self.assertIn(field, self.source)
        self.assertIn('rospy.Publisher("~status", String, queue_size=1)', self.source)

    def test_gate_wrapper_hands_the_px4_status_over_undecoded(self):
        """The wrapper decides nothing: it forwards the raw payload and the receipt time.

        Decoding the Phase 5 status here would put the corroboration policy in two
        places.  It stays in the pure module, which is the only thing ``evaluate``
        consults, so the wrapper has no JSON parse of the PX4 status at all.
        """

        code = code_only(GATE_NODE_SOURCE)
        self.assertIn("observe_px4_status(msg.data, time.monotonic())", code)
        self.assertIn('"px4_status_age_sec": decision.px4_status_age_sec', code)
        self.assertNotIn("json.loads", code)


class BridgeNodeSourceTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.source = BRIDGE_NODE_SOURCE.read_text()
        cls.code = code_only(BRIDGE_NODE_SOURCE)

    def test_reuses_the_phase3_semantics_by_import_instead_of_copying_them(self):
        self.assertIn("from semantic_adapter import AdapterConfig, Px4HeadingStatus, SemanticAdapter",
                      self.source)
        for redefinition in ("class SemanticAdapter", "class GroundAlignmentRequest",
                             "class Px4HeadingStatus", "def adapt("):
            self.assertNotIn(redefinition, self.code,
                             f"Phase 5 must not re-implement {redefinition}")

    def test_takes_its_own_transport_rather_than_the_phase3_one(self):
        """The Phase 3 bridge and its transport are the *takeoff* contract.

        `GroundAlignmentBridge` owns a one-way handoff latch and a request queue whose authority
        is consumed once. Post-landed evidence arrives continuously across a flight whose takeoff
        already concluded, so the latch is the wrong shape for it: the first post-landed frame
        would permanently end the chain. The import is forbidden rather than merely unused,
        because an unused import is one refactor away from being used.
        """
        self.assertIn("from phase5_landing_mavlink import", self.source)
        self.assertIn("Phase5LandingMavlinkTransport", self.source)
        for forbidden in ("ground_alignment_bridge", "ground_alignment_mavlink",
                          "GroundAlignmentBridge", "GroundAlignmentMavlinkTransport"):
            self.assertNotIn(forbidden, self.code,
                             f"the Phase 5 bridge names {forbidden}; the Phase 3 takeoff chain "
                             "must not be reachable from the post-landed path")

    def test_never_publishes_the_phase3_request_topic(self):
        """`ground_alignment_request` is the Phase 3 takeoff request queue's uORB topic.

        A Phase 5 evidence message routed through it would land in the queue the Phase 3 handoff
        consumes, which is exactly the cross-wiring the isolation boundary forbids.
        """
        self.assertNotIn("ground_alignment_request", self.code)

    def test_searches_the_sibling_px4_interface_package(self):
        self.assertIn('"px4_interface" / "scripts"', self.source)
        self.assertIn('"px4_interface"', self.source)
        self.assertIn("is_dir()", self.source)

    def test_defaults_are_phase5_scoped(self):
        self.assertIn('"udp://127.0.0.1:14581"', self.source)
        self.assertIn('"udp://127.0.0.1:14541"', self.source)
        self.assertIn(
            '"~guidance_command_topic", "/phase5/landing_heading_gate/gated_guidance_command"',
            self.source,
        )
        self.assertNotIn(PHASE5_GUIDANCE_TOPIC, self.source)

    def test_mirrors_the_phase3_calibration_defaults(self):
        for default in ('"~calibrated_yaw_sign", 0', '"~max_visual_correction_deg", 12.0',
                        '"~heading_status_max_age_sec", 0.25',
                        '"~cached_advice_timeout_sec", 0.60',
                        '"~relative_ttl_us", 150000',
                        '"~aligned_correction_tolerance_deg", 1.0',
                        '"~request_tx_enabled", False',
                        '"~handoff_status_max_age_sec", 0.5',
                        '"~target_system", 1', '"~target_component", 1'):
            self.assertIn(default, self.source)

    def test_the_docstring_states_the_authority_and_the_clock_domain(self):
        docstring = BRIDGE_NODE_SOURCE.read_text().split('"""')[1]
        self.assertIn("landing_eligible", docstring)
        self.assertIn("GroundAlignmentBridge", docstring)
        self.assertIn("monotonic", docstring)
        self.assertIn("session", docstring)

    def _method_body(self, name):
        """The dedented body of ``name``, up to the next method at the same indentation."""
        source = textwrap.dedent(self.code)
        start_match = re.search(rf"^    def {re.escape(name)}\(", source, re.MULTILINE)
        self.assertIsNotNone(start_match, f"{name} is not defined on the bridge")
        start = source.index("\n", start_match.start()) + 1
        following = re.search(r"^    def ", source[start:], re.MULTILINE)
        return source[start:start + following.start()] if following else source[start:]

    def test_eligibility_is_checked_before_the_send_and_not_merely_computed(self):
        """Pins the *order*, because the ordering is the whole safety property.

        PX4 reports eligibility; this node must not steer on its own inference of it. A mutation
        that computes `landing_eligible` and then sends anyway -- or that moves the check below
        the send -- leaves every substring assertion above passing while the node steers a
        pre-takeoff flight. The send must be behind both the eligibility return and the freshness
        return, and the eligibility check must come first.
        """
        callback = self._method_body("consume_guidance")

        self.assertIn("status.landing_eligible", callback,
                      "the callback must consult PX4's own eligibility answer")
        self.assertIn("self._transport.send_evidence(", callback,
                      "the send must live in this callback, not somewhere the ordering test cannot see")

        eligible_at = callback.index("status.landing_eligible")
        eligible_return_at = callback.index("return", eligible_at)
        fresh_at = callback.index("self._status_is_fresh(")
        fresh_return_at = callback.index("return", fresh_at)
        send_at = callback.index("self._transport.send_evidence(")

        self.assertLess(eligible_at, eligible_return_at,
                        "the eligibility check is not guarding an early return")
        self.assertLess(eligible_return_at, send_at,
                        "the send is not behind the eligibility early return, so an ineligible "
                        "flight still emits evidence")
        self.assertLess(fresh_at, fresh_return_at,
                        "the status freshness check is not guarding an early return")
        self.assertLess(fresh_return_at, send_at,
                        "the send is not behind the status freshness early return, so a dead "
                        "PX4 link still emits evidence")
        self.assertLess(eligible_return_at, fresh_at,
                        "eligibility must be decided before freshness")

    def test_every_withhold_drops_the_adapter_cache(self):
        """Leaving an eligible window must drop the retained target, not just stop new sends.

        The adapter can retain a target across a high-edge-risk frame. Retaining it across the
        *eligibility boundary* would let a heading formed before takeoff be re-sent after the
        next landing -- the retained-heading hazard the rollout arbiter exists to close. A
        mutation that turns `_withhold` into a bare `self.last_reason = reason` passes every
        other check in this file.
        """
        self.assertIn("withdraw_cached_advice()", self._method_body("_withhold"),
                      "withholding eligibility must drop the retained target")
        # A boot change is the other way the window ends, and it must clear too.
        self.assertIn("withdraw_cached_advice()", self._method_body("_rebind_on_boot_change"),
                      "a new PX4 boot must drop the retained target with the session")

        callback = self._method_body("consume_guidance")
        self.assertNotIn("withdraw_cached_advice", callback,
                         "the send path must never clear the cache it is about to use; clearing "
                         "belongs to the withhold path")

        # Every exit that happens *before* the adapter is consulted must go through `_withhold`.
        # The exits after it are the adapter's own refusal and the static transmit switch, and
        # neither is a loss of eligibility, so neither may spend the withdrawal.
        adapt_at = callback.index("self._adapter.adapt(")
        before_adapt = callback[:adapt_at]
        self.assertEqual(
            len(re.findall(r"self\._withhold\(", before_adapt)),
            len(re.findall(r"^\s*return\s*$", before_adapt, re.MULTILINE)),
            "an exit before the adapter neither sends nor withdraws the cached advice",
        )
        self.assertGreaterEqual(len(re.findall(r"self\._withhold\(", before_adapt)), 4,
                                "the missing, unusable, ineligible and stale exits must all be "
                                "present")

    @unittest.skipUnless(importlib.util.find_spec("rospy") is not None,
                         "rospy is not importable without a ROS environment")
    def test_module_imports_and_exposes_the_node_class(self):
        # Guarded import: the Phase 3 modules build no socket and generate no
        # MAVLink dialect at import time, so this cannot bind or block.
        module = importlib.import_module("phase5_landing_heading_bridge")
        self.assertTrue(hasattr(module, "Phase5LandingHeadingBridgeNode"))
        self.assertTrue(callable(module.Phase5LandingHeadingBridgeNode._guidance_callback))
        self.assertIn("rospy", sys.modules)

    @unittest.skipUnless(importlib.util.find_spec("rospy") is not None,
                         "rospy is not importable without a ROS environment")
    def test_the_imported_adapter_is_the_shared_phase3_one(self):
        module = sys.modules.get("phase5_landing_heading_bridge")
        if module is None:
            module = importlib.import_module("phase5_landing_heading_bridge")
        semantic = importlib.import_module("semantic_adapter")
        # Identity, not equality: a re-implementation that happened to agree today would pass an
        # equality check and diverge tomorrow.
        self.assertIs(semantic.SemanticAdapter, module.SemanticAdapter)
        self.assertIs(semantic.AdapterConfig, module.AdapterConfig)
        self.assertIs(semantic.Px4HeadingStatus, module.Px4HeadingStatus)

    @unittest.skipUnless(importlib.util.find_spec("rospy") is not None,
                         "rospy is not importable without a ROS environment")
    def test_the_phase3_bridge_classes_are_not_even_imported(self):
        """Not merely unused: absent from the module's namespace.

        Resolved after the import so this cannot be satisfied by import order, and asserted on
        the module object rather than the source text so a dynamically constructed import would
        fail it too.
        """
        module = sys.modules.get("phase5_landing_heading_bridge")
        if module is None:
            module = importlib.import_module("phase5_landing_heading_bridge")
        for forbidden in ("GroundAlignmentBridge", "GroundAlignmentMavlinkTransport",
                          "GroundAlignmentRequest"):
            self.assertFalse(hasattr(module, forbidden),
                             f"the Phase 5 bridge exposed {forbidden}; it must not be reachable")


if __name__ == "__main__":
    unittest.main()

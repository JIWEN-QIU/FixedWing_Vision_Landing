#!/usr/bin/env python3
"""The Phase 5 bridge's call sites against the real Phase 3 adapter, on the host.

`test_phase5_landing_heading_wiring.py` asserts the bridge *imports* the shared
`SemanticAdapter` rather than copying it, but the import-level identity checks there are skipped
without a ROS environment, because the bridge imports `rospy`. That leaves the seam these two
modules actually meet at -- the keyword arguments at every call -- unverified on a host with no
ROS, which is where these suites usually run.

This module closes that seam without ROS. It reads the bridge's call sites out of its AST and
compares them against the *live* signatures of `semantic_adapter` and
`phase5_landing_mavlink`, both of which import cleanly here. So:

  * a field renamed in the adapter fails here rather than at SITL,
  * a keyword dropped from a call fails here rather than silently defaulting,
  * a new `AdapterConfig` field fails here, which forces whoever adds it to decide the Phase 5
    value explicitly instead of inheriting a default chosen for Phase 3's takeoff chain.

Nothing here starts roscore, binds a socket, or generates a MAVLink dialect: the transport module
defers its `pymavlink` import into the function that needs it, and no transport is constructed.
"""

import ast
import dataclasses
import inspect
from pathlib import Path
import sys
import unittest


PACKAGE = Path(__file__).resolve().parents[1]
SCRIPTS = PACKAGE / "scripts"
REPO_ROOT = Path(__file__).resolve().parents[4]
PX4_INTERFACE_SCRIPTS = REPO_ROOT / "ros_ws" / "src" / "px4_interface" / "scripts"

for _path in (SCRIPTS, PX4_INTERFACE_SCRIPTS):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import semantic_adapter  # noqa: E402
import phase5_landing_mavlink  # noqa: E402


BRIDGE_SOURCE = SCRIPTS / "phase5_landing_heading_bridge.py"


def _call_keywords(node):
    """The keyword names of a `Call`, and how many positional arguments it passes."""

    assert isinstance(node, ast.Call), ast.dump(node)
    for keyword in node.keywords:
        assert keyword.arg is not None, "a **-splat call cannot be audited and is not allowed here"
    return {keyword.arg for keyword in node.keywords}, len(node.args)


def _calls_named(tree, name):
    """Every `Call` whose callee is exactly `name` (bare or as the final attribute)."""

    found = []
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call):
            continue
        callee = node.func
        if isinstance(callee, ast.Name) and callee.id == name:
            found.append(node)
        elif isinstance(callee, ast.Attribute) and callee.attr == name:
            found.append(node)
    return found


def _sole_call(tree, name):
    calls = _calls_named(tree, name)
    assert len(calls) == 1, f"expected exactly one {name}() call in the bridge, found {len(calls)}"
    return calls[0]


class BridgeAdapterContractTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tree = ast.parse(BRIDGE_SOURCE.read_text())

    def test_adapter_config_supplies_every_field_explicitly(self):
        """Every `AdapterConfig` field must be named at the call site.

        A field left to its default is a Phase 3 takeoff decision applied to a post-landed
        rollout without anyone choosing it. The Phase 3 defaults are not wrong -- they are simply
        not *decisions about Phase 5*, and the difference is invisible in a diff that does not
        name them.
        """
        supplied, positional = _call_keywords(_sole_call(self.tree, "AdapterConfig"))
        self.assertEqual(0, positional, "AdapterConfig must be configured by keyword")
        fields = {field.name for field in dataclasses.fields(semantic_adapter.AdapterConfig)}
        self.assertEqual(
            fields, supplied,
            "the Phase 5 bridge must name every AdapterConfig field it runs with; "
            f"missing={sorted(fields - supplied)} unknown={sorted(supplied - fields)}",
        )

    def test_adapter_status_supplies_real_fields_and_leaves_no_required_one_out(self):
        supplied, positional = _call_keywords(_sole_call(self.tree, "Px4HeadingStatus"))
        self.assertEqual(0, positional, "Px4HeadingStatus must be built by keyword")
        fields = dataclasses.fields(semantic_adapter.Px4HeadingStatus)
        names = {field.name for field in fields}
        self.assertEqual(set(), supplied - names,
                         f"the bridge sets fields the adapter does not have: "
                         f"{sorted(supplied - names)}")
        required = {
            field.name for field in fields
            if field.default is dataclasses.MISSING
            and field.default_factory is dataclasses.MISSING
        }
        self.assertEqual(set(), required - supplied,
                         f"the bridge omits required Px4HeadingStatus fields: "
                         f"{sorted(required - supplied)}")

    def test_adapter_status_never_claims_a_handoff(self):
        """The Phase 3 handoff flag must be explicitly false, not left to its default.

        `handoff_eligible` is the takeoff handshake. It is true during the takeoff roll, which is
        the window the Phase 5 chain must never steer, and anything downstream that reads this
        status back would read a Phase 5 authorization as a Phase 3 handoff.
        """
        node = _sole_call(self.tree, "Px4HeadingStatus")
        values = {
            keyword.arg: getattr(keyword.value, "value", None) for keyword in node.keywords
        }
        self.assertIn("handoff_eligible", values,
                      "the bridge must state the handoff flag rather than inherit it")
        self.assertIs(False, values["handoff_eligible"])

    def test_the_adapt_call_matches_the_adapter_signature(self):
        node = _sole_call(self.tree, "adapt")
        _, positional = _call_keywords(node)
        parameters = list(inspect.signature(semantic_adapter.SemanticAdapter.adapt).parameters)
        # Bound at the call site, so drop `self`.
        self.assertEqual(parameters[0], "self")
        self.assertEqual(
            len(parameters) - 1, positional,
            f"SemanticAdapter.adapt takes {len(parameters) - 1} arguments after self "
            f"({parameters[1:]}); the bridge passes {positional}",
        )

    def test_the_adapter_result_is_read_through_real_fields(self):
        """Every attribute the bridge reads off the result must exist on `AdapterResult`."""

        result_fields = {field.name for field in dataclasses.fields(semantic_adapter.AdapterResult)}
        request_fields = {
            field.name for field in dataclasses.fields(semantic_adapter.GroundAlignmentRequest)
        }
        read_result = set()
        read_request = set()
        for node in ast.walk(self.tree):
            if not isinstance(node, ast.Attribute):
                continue
            value = node.value
            if isinstance(value, ast.Name) and value.id == "result":
                read_result.add(node.attr)
            if isinstance(value, ast.Attribute) and value.attr == "request":
                read_request.add(node.attr)
        self.assertTrue(read_result, "the bridge does not read the adapter result at all")
        self.assertEqual(set(), read_result - result_fields,
                         f"the bridge reads {sorted(read_result - result_fields)} off the "
                         "adapter result, which has no such field")
        self.assertTrue(read_request, "the bridge never reads the produced request")
        self.assertEqual(set(), read_request - request_fields,
                         f"the bridge reads {sorted(read_request - request_fields)} off the "
                         "Phase 3 request, which has no such field")

    def test_the_transport_send_matches_the_transport_signature(self):
        node = _sole_call(self.tree, "send_evidence")
        supplied, positional = _call_keywords(node)
        self.assertEqual(0, positional, "send_evidence must be called by keyword")
        parameters = inspect.signature(
            phase5_landing_mavlink.Phase5LandingMavlinkTransport.send_evidence).parameters
        expected = {name for name in parameters if name != "self"}
        self.assertEqual(
            expected, supplied,
            "the evidence wire fields must be named one-for-one at the call site; a field left "
            f"out would be sent as a default. missing={sorted(expected - supplied)} "
            f"unknown={sorted(supplied - expected)}",
        )

    def test_every_transport_field_is_keyword_only(self):
        """Positional MAVLink packing is how a field ends up in the wrong slot.

        `phase5_landing_mavlink.send_evidence` forwards to a generated `_send` whose parameter
        order *is* the wire layout, so a caller assembling that call positionally would compile,
        run, and put a heading in a TTL. The keyword-only marker is what makes the mapping
        auditable against `development.xml`.
        """
        parameters = inspect.signature(
            phase5_landing_mavlink.Phase5LandingMavlinkTransport.send_evidence).parameters
        for name, parameter in parameters.items():
            if name == "self":
                continue
            self.assertEqual(inspect.Parameter.KEYWORD_ONLY, parameter.kind,
                             f"send_evidence parameter {name!r} is not keyword-only")


class Phase5StatusShapeTest(unittest.TestCase):
    """The status the bridge consumes is the one the transport produces."""

    def test_landing_status_fields_are_the_ones_the_bridge_reads(self):
        fields = {field.name for field in dataclasses.fields(
            phase5_landing_mavlink.Phase5LandingStatus)}
        required = {"px4_boot_nonce", "armed_session_id", "vehicle_heading_rad_ned",
                    "vehicle_heading_timestamp", "protocol_version", "state",
                    "landing_eligible", "received_monotonic_sec"}
        self.assertEqual(set(), required - fields)

    def test_usability_is_structural_and_not_an_authorization(self):
        """`usable` must not fold eligibility into itself.

        If it did, a structurally valid status would stand in for an authorization PX4 had not
        given, and the bridge's separate `landing_eligible` check would become unreachable. The
        check reads the method's executable statements -- not the method text -- so the docstring
        can keep saying why eligibility is excluded without satisfying the test by itself.
        """
        source = (SCRIPTS / "phase5_landing_mavlink.py").read_text()
        status_class = next(
            node for node in ast.parse(source).body
            if isinstance(node, ast.ClassDef) and node.name == "Phase5LandingStatus"
        )
        usable = next(
            node for node in status_class.body
            if isinstance(node, ast.FunctionDef) and node.name == "usable"
        )
        statements = [
            statement for index, statement in enumerate(usable.body)
            if not (index == 0 and isinstance(statement, ast.Expr)
                    and isinstance(statement.value, ast.Constant))
        ]
        self.assertTrue(statements, "`usable` has no executable body")
        for statement in statements:
            segment = ast.get_source_segment(source, statement)
            self.assertNotIn("landing_eligible", segment,
                             "`usable` consults eligibility; that check belongs to the bridge, "
                             "which must be the single place a send is authorized")

    def test_protocol_version_matches_the_messages_that_carry_it(self):
        """One wire version, declared in three places that must agree.

        The Python constant, the uORB message and the C++ policy each state it. A drift produces
        a PX4 that refuses every message -- fail-closed, but silent, and in the field it looks
        like a dead link.
        """
        px4 = REPO_ROOT / "PX4-Autopilot"
        version = phase5_landing_mavlink.PROTOCOL_VERSION
        self.assertIn(f"PROTOCOL_VERSION = {version}",
                      (px4 / "msg" / "Phase5LandingEvidence.msg").read_text())
        self.assertIn(f"kProtocolVersion = {version}",
                      (px4 / "src" / "modules" / "fw_mode_manager" / "runway_takeoff"
                       / "Phase5Evidence.h").read_text())


if __name__ == "__main__":
    unittest.main()

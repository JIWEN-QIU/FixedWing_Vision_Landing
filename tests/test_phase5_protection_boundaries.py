#!/usr/bin/env python3
"""The boundaries the Phase 5 observability work must not have moved.

This change adds observation and nothing else: three read-only MAVLink messages, their streams, the
per-cycle fields that fill them, and a reconstruction tool that reads them back. Every one of those
touches a file next to a control path, which is exactly the situation in which an observation quietly
becomes an input. The properties below are the ones that would be violated by that, and each is
stated as a property of the tree rather than of a diff, so it keeps holding after this change is
forgotten:

  * **One wheel-control publisher.** `fixed_wing_runway_control` has a single writer in production,
    and a second one -- from the operator path, from a stream, from anywhere -- would make the wheel
    the output of two arbiters. The Phase 5 ROS chain does not name the topic at all.

  * **No Phase 5 actuator or throttle output.** The Phase 5 production files may read the mission and
    publish status; they may not publish an actuator, a thrust or a torque setpoint. Phase 5 owns a
    heading and nothing else.

  * **No in-flight mission upload.** Nothing in the Phase 5 chain speaks the MAVLink mission
    protocol. The operator's `QGC upload -> Arm -> Mission` flow is the only path that puts a mission
    on the vehicle, and a Phase 5 node that could upload one in flight would be a second one.

  * **No second send from the companion.** The Phase 5 bridge emits the evidence message and nothing
    else; the operator messages are received and never answered.

  * **The race coverage this depends on still exists.** The boundaries above are argued from suites
    that drive rearm, mode exit, manual override, the kill switch and the stock landing disarm. A
    boundary that cites coverage which has been deleted is not a boundary, so the check names are
    pinned here: removing one fails this suite rather than silently narrowing what "verified" means.

Nothing here starts a simulator, binds a socket or reads a control path at run time; these are
statements about what the sources do and do not contain, and the execution of that behaviour lives in
the harness suites this file names.
"""

import re
import unittest
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[1]
PX4_DIR = REPO_ROOT / "PX4-Autopilot"
PX4_TEST_DIR = PX4_DIR / "test"
RUNWAY_DIR = PX4_DIR / "src" / "modules" / "fw_mode_manager" / "runway_takeoff"
MAVLINK_DIR = PX4_DIR / "src" / "modules" / "mavlink"
COMMANDER_DIR = PX4_DIR / "src" / "modules" / "commander"

ROS_CHAIN = REPO_ROOT / "ros_ws" / "src" / "phase5_landing_heading"
ROS_SCRIPTS = ROS_CHAIN / "scripts"
ROS_TRANSPORT = ROS_SCRIPTS / "phase5_landing_mavlink.py"
ROS_BRIDGE = ROS_SCRIPTS / "phase5_landing_heading_bridge.py"

# The Phase 5 production files this change touched or added. Named individually rather than globbed:
# a new `Phase5*.cpp` would not be covered by a glob that was written before it existed, and the whole
# point of the list is to be the set a reviewer can check against the change.
PHASE5_PRODUCTION_FILES = (
    RUNWAY_DIR / "Phase5Rollout.h",
    RUNWAY_DIR / "Phase5Rollout.cpp",
    RUNWAY_DIR / "Phase5Evidence.h",
    RUNWAY_DIR / "Phase5Evidence.cpp",
    RUNWAY_DIR / "Phase5LandingFault.h",
    RUNWAY_DIR / "Phase5LandingFault.cpp",
    RUNWAY_DIR / "Phase5LandingPlan.h",
    RUNWAY_DIR / "Phase5LandingPlan.cpp",
    RUNWAY_DIR / "Phase5MissionOverlay.h",
    RUNWAY_DIR / "Phase5MissionOverlay.cpp",
    RUNWAY_DIR / "Phase5DisarmHandshake.h",
    COMMANDER_DIR / "Phase5DisarmAcceptance.h",
    MAVLINK_DIR / "streams" / "PHASE5_OPERATOR_GEOMETRY.hpp",
    MAVLINK_DIR / "streams" / "PHASE5_OPERATOR_ROLLOUT.hpp",
    MAVLINK_DIR / "streams" / "PHASE5_OPERATOR_DISARM.hpp",
)

# The MAVLink mission protocol. `mission_item_s` is deliberately absent: reading the uploaded items is
# how the landing geometry is derived, and forbidding the *read* would forbid the feature. What is
# forbidden is the protocol that puts a mission on the vehicle.
MISSION_UPLOAD_SYMBOLS = (
    "MISSION_COUNT", "MISSION_ITEM_INT", "MISSION_ITEM", "MISSION_ACK", "MISSION_REQUEST",
    "MISSION_CLEAR_ALL", "MISSION_WRITE_PARTIAL_LIST", "MAV_MISSION_ACCEPTED",
    "mission_upload", "upload_mission",
)

# Everything that would make Phase 5 more than a heading owner.
ACTUATOR_SYMBOLS = (
    "throttle", "actuator_motors", "actuator_servos", "actuator_controls",
    "vehicle_thrust_setpoint", "vehicle_torque_setpoint", "manual_control_setpoint",
    "esc_status", "esc_report", "vehicle_attitude_setpoint",
)

# The wheel topics and fields the Phase 5 ROS chain must not name. `wheel_steering_neutral` is absent
# on purpose: it belongs to the Phase 4 SDF and the PX4-side rollout contract, not to this chain.
ROS_FORBIDDEN_WHEEL_SYMBOLS = (
    "fixed_wing_runway_control", "landing_gear_wheel", "wheel_steering",
)

# The race coverage this change's boundaries are argued from. Each name is a check or a scenario in
# one of the suites named beside it; deleting one narrows what "verified" means, and this file is the
# only thing that would notice.
REQUIRED_RACE_COVERAGE = {
    PX4_TEST_DIR / "phase5_rollout_snapshot_test.py": (
        "manual_override_releases_the_cached_heading",
    ),
    PX4_TEST_DIR / "phase5_commander_disarm_test.py": (
        "a_disarm_clears_the_session",
        "a_rearm_clears_the_session",
        "a_rearm_while_the_boundary_asks_still_reports_the_clear",
        "leaving_phase5_clears_the_session",
        "a_foreign_boot_never_ends_a_live_session",
        "the_kill_switch_disarm_does_not_pass_through_the_phase5_approval",
        "there_is_one_automatic_landing_disarm",
        "no_state_reaches_the_disarm_without_a_matched_approval",
    ),
    PX4_TEST_DIR / "phase5_commander_disarm_integration_test.py": (
        "the_kill_switch_disarms_through_an_active_phase5_hold",
        "a_commanded_disarm_is_not_gated_on_the_rollout",
        "a_new_alignment_is_proven_again_after_a_new_arm_cycle",
    ),
}

# The stock landing auto-disarm, which must keep its single entry point and stay reachable when
# Phase 5 is not flying.
STOCK_LANDING_DISARM = PX4_DIR / "src" / "modules" / "commander" / "Commander.cpp"


def source(path):
    return path.read_text(encoding="utf-8", errors="ignore")


def code_only(path):
    """The file with comments removed.

    These scans look for a symbol's *use*, and several of the files explain in a comment why they do
    not use the thing being scanned for. Reading the code rather than the prose is what keeps those
    explanations in the source instead of pushing them out.
    """

    lines = source(path).splitlines()
    inside_block = False
    kept = []
    for line in lines:
        stripped = line.strip()
        if inside_block:
            if "*/" in stripped:
                inside_block = False
            continue
        if stripped.startswith("/*"):
            if "*/" not in stripped:
                inside_block = True
            continue
        if stripped.startswith("//"):
            continue
        kept.append(line.split("//", 1)[0] if "//" in line else line)
    return "\n".join(kept)


def uses_symbol(text, symbol, trailing_boundary):
    """Whether `text` uses `symbol` as a name rather than as part of a longer one.

    A plain substring scan reads `MISSION_ITEM` inside `REASON_MISSION_ITEMS_UNAVAILABLE`, which is a
    reason for *not* turning the uploaded mission into a landing target -- the opposite of speaking
    the mission protocol. The scan is looking for a name, so it matches a name.

    `trailing_boundary` says how strict the end of the match is. The MAVLink mission names are whole
    words and one of them is a prefix of an unrelated identifier here, so those match on both edges.
    The actuator names are a family (`actuator_controls` in `actuator_controls_0`), so those match on
    the leading edge only and a numbered sibling is still caught.
    """

    pattern = r"(?<![A-Za-z0-9_])" + re.escape(symbol)
    if trailing_boundary:
        pattern += r"(?![A-Za-z0-9_])"
    return re.search(pattern, text) is not None


class OneWheelControlPublisherTest(unittest.TestCase):
    """`fixed_wing_runway_control` has exactly one production writer, and it is the mode manager."""

    @classmethod
    def setUpClass(cls):
        cls.holders = []
        for path in sorted((PX4_DIR / "src").rglob("*")):
            if not path.is_file() or path.suffix not in {".c", ".cpp", ".h", ".hpp"}:
                continue
            text = source(path)
            if re.search(r"Publication<\s*fixed_wing_runway_control_s\s*>", text) or \
                    re.search(r"orb_advertise(_multi)?\s*\(\s*ORB_ID\(fixed_wing_runway_control\)", text):
                cls.holders.append(path)

    def test_the_only_production_holder_is_the_mode_manager(self):
        production = [path for path in self.holders
                      if PX4_TEST_DIR not in path.parents and "Test" not in path.name]
        self.assertEqual([PX4_DIR / "src" / "modules" / "fw_mode_manager" / "FixedWingModeManager.hpp"],
                         production,
                         "a second production file holds a publication on the wheel-control topic; "
                         "the wheel would then have two writers")

    def test_the_other_holders_are_test_translation_units(self):
        for path in self.holders:
            if path in (PX4_DIR / "src" / "modules" / "fw_mode_manager" / "FixedWingModeManager.hpp",):
                continue
            with self.subTest(path=str(path.relative_to(REPO_ROOT))):
                self.assertTrue(PX4_TEST_DIR in path.parents or "Test" in path.name,
                                "a non-test translation unit holds a wheel-control publication")

    def test_the_phase5_ros_chain_never_names_a_wheel_topic(self):
        for path in sorted(list(ROS_SCRIPTS.glob("*.py")) + list((ROS_CHAIN / "launch").glob("*.launch"))):
            text = source(path)
            for symbol in ROS_FORBIDDEN_WHEEL_SYMBOLS:
                with self.subTest(path=path.name, symbol=symbol):
                    self.assertNotIn(symbol, text,
                                     f"{path.name} names {symbol}; the companion steers the wheel by "
                                     f"publishing evidence for PX4 to arbitrate, never by naming the "
                                     f"wheel itself")


class NoPhase5ActuatorOrThrottleOutputTest(unittest.TestCase):
    def test_no_phase5_production_file_names_an_actuator_or_throttle_quantity(self):
        for path in PHASE5_PRODUCTION_FILES:
            text = code_only(path).lower()
            for symbol in ACTUATOR_SYMBOLS:
                with self.subTest(path=path.name, symbol=symbol):
                    self.assertFalse(uses_symbol(text, symbol.lower(), trailing_boundary=False),
                                     f"{path.name} names {symbol}; Phase 5 owns a heading and nothing "
                                     f"else")

    def test_no_phase5_production_file_publishes_any_topic(self):
        """The arbiter and the evidence gate are pure; only the manager and Commander publish.

        A `Publication<` appearing in one of these files would be a new writer somewhere in the
        control path, and the type that holds it was built to be free of PX4 headers precisely so it
        could be executed on the host without one.
        """

        for path in PHASE5_PRODUCTION_FILES:
            if path.name.startswith("PHASE5_OPERATOR_"):
                continue  # the streams subscribe; their read-only property is pinned in the stream test
            with self.subTest(path=path.name):
                self.assertNotIn("Publication<", code_only(path))

    def test_the_operator_streams_subscribe_and_never_publish(self):
        for path in PHASE5_PRODUCTION_FILES:
            if not path.name.startswith("PHASE5_OPERATOR_"):
                continue
            with self.subTest(path=path.name):
                text = code_only(path)
                self.assertIn("uORB::Subscription", text)
                self.assertNotIn("Publication", text)

    def test_the_phase5_ros_chain_publishes_nothing_outside_its_own_namespace(self):
        """Restated here for the files this change added, with the namespace rule made explicit."""

        for path in (ROS_TRANSPORT, ROS_BRIDGE):
            text = source(path)
            for match in re.finditer(r"rospy\.Publisher\(\s*([^,\)]+)", text):
                topic = match.group(1).strip().strip('"\'')
                with self.subTest(path=path.name, topic=topic):
                    self.assertTrue(topic.startswith("~") or topic.startswith("/phase5/"),
                                    f"{path.name} publishes on {topic!r}")


class NoInFlightMissionUploadTest(unittest.TestCase):
    def test_no_phase5_production_file_speaks_the_mission_protocol(self):
        for path in PHASE5_PRODUCTION_FILES:
            text = code_only(path)
            for symbol in MISSION_UPLOAD_SYMBOLS:
                with self.subTest(path=path.name, symbol=symbol):
                    self.assertFalse(uses_symbol(text, symbol, trailing_boundary=True),
                                     f"{path.name} names {symbol}; the mission reaches the vehicle "
                                     f"through the operator's upload and nowhere else")

    def test_no_phase5_ros_file_speaks_the_mission_protocol(self):
        for path in sorted(ROS_SCRIPTS.glob("*.py")):
            text = source(path)
            for symbol in MISSION_UPLOAD_SYMBOLS:
                with self.subTest(path=path.name, symbol=symbol):
                    self.assertFalse(uses_symbol(text, symbol, trailing_boundary=True))

    def test_the_transport_defines_exactly_one_send(self):
        """One send call, and it is the evidence message.

        The transport receives the operator messages; a second `*_send` would be a new uplink from
        the companion, and the mission protocol is only the most dangerous thing it could be.
        """

        sends = re.findall(r"\.(\w+_send)\s*\(", code_only(ROS_TRANSPORT))
        self.assertEqual(["phase5_landing_evidence_send"], sorted(set(sends)))

    def test_the_bridge_emits_the_evidence_message_and_nothing_else(self):
        """Every call the bridge makes on the transport is a read of the link or the one send.

        The pair is asserted as a pair: one uplink, and the only other two things it touches the
        transport for are the status it decides from and the operator view it republishes. A third
        read would be a new dependency of the decision path, and `send_evidence` arriving without
        `operator_status` beside it would mean the operator view had stopped being produced.
        """

        calls = re.findall(r"_transport\.(\w+)\s*\(", code_only(ROS_BRIDGE))
        # Both spellings: the transport's own methods send, and the generated pymavlink sender is
        # `*_send`. A third convention would slip past this, which is why the reads are pinned too.
        emits = {name for name in calls if name.startswith("send_") or name.endswith("_send")}
        sends = sorted(emits)
        reads = sorted(set(calls) - emits)
        self.assertEqual(["send_evidence"], sends,
                         "the bridge emits something other than the one evidence message")
        self.assertEqual(["operator_status", "poll_status"], reads,
                         "the bridge reaches the transport for something that is neither a reading "
                         "nor the evidence send")


class StockLandingDisarmStaysReachableTest(unittest.TestCase):
    """Phase 5 defers the stock landing disarm; it does not remove it.

    The deferral is bound to a live session asking for it, and the read of that request lives in
    `Phase5Rollout` so it can be executed on the host. What this checks is the part that cannot be:
    the stock timer is still the one entry point, and the Phase 5 path is an *input* to it rather
    than a replacement for it.
    """

    @classmethod
    def setUpClass(cls):
        cls.text = source(STOCK_LANDING_DISARM)

    def test_every_landing_disarm_call_site_is_accounted_for(self):
        """Two call sites, and each one is the path it is meant to be.

        One is the stock timer releasing on its own; the other is the Phase 5 approval being acted
        on, and the existence of that second one *is* the deferral. So the count is two rather than
        one: a third would be a disarm path this change introduced without saying so, and a missing
        stock one would mean the deferral had quietly become a removal.
        """

        self.assertEqual(2, self.text.count("disarm(arm_disarm_reason_t::landing);"),
                         "the landing disarm call sites are no longer the stock release and the "
                         "Phase 5 release")
        self.assertIn("COM_DISARM_LAND", self.text)

    def test_the_phase5_release_is_named_as_a_transition_before_it_disarms(self):
        """The Phase 5 call carries its attribution into `disarm()` rather than being anonymous.

        `_phase5_disarm_pending_transition` is set to the transition that names this path on the line
        before the call, and `disarm()` consumes it only if the arming state actually changed. That
        is what makes the second call site accountable in the record instead of indistinguishable
        from the stock one in the disarm reason alone.
        """

        self.assertIn("_phase5_disarm_pending_transition = phase5_disarm_decision_s::TRANSITION_PHASE5_STOP",
                      self.text)

    def test_the_stock_timer_still_fires_when_phase5_is_not_holding(self):
        """The stock release is outside every Phase 5 branch, so it stays reachable.

        Located by its own guard rather than by line number, and bounded by its closing brace at the
        enclosing indentation: `_auto_disarm_landed.get_state()` under `_have_taken_off_since_arming`
        is the dwell expiring, and the branch chain above it is an `else if` chain, so a cycle where
        neither the hold nor an approval is in play arrives here.
        """

        block = self._block_starting_at("if (_auto_disarm_landed.get_state()")
        self.assertIn("_have_taken_off_since_arming", block)
        self.assertIn("disarm(arm_disarm_reason_t::landing);", block)

    def test_the_dwell_is_still_bounded_by_the_stock_parameter(self):
        self.assertIn("_auto_disarm_landed.set_hysteresis_time_from(false, _param_com_disarm_land.get()",
                      self.text)
        self.assertIn("_auto_disarm_landed.set_state_and_update(_vehicle_land_detected.landed, now)",
                      self.text)

    def test_the_phase5_hold_is_an_input_to_the_stock_path(self):
        self.assertIn("_phase5_disarm_decision_pub.publish(decision)", self.text)
        self.assertIn("suppress_landing_disarm", self.text)

    def _block_starting_at(self, first_line):
        """The statement beginning with `first_line`, up to the brace that closes it."""

        lines = self.text.splitlines()
        start = next(index for index, line in enumerate(lines) if line.strip().startswith(first_line))
        indent = len(lines[start]) - len(lines[start].lstrip("\t"))
        block = []
        for line in lines[start:]:
            block.append(line)
            if line.strip() == "}" and len(line) - len(line.lstrip("\t")) < indent:
                break
        return "\n".join(block)


class RaceCoverageStillExistsTest(unittest.TestCase):
    """The suites this boundary is argued from must still make the claims it cites."""

    def test_every_cited_check_still_exists(self):
        for path, names in REQUIRED_RACE_COVERAGE.items():
            text = source(path)
            for name in names:
                with self.subTest(path=path.name, check=name):
                    self.assertIn(f'"{name}"', text,
                                  f"{path.name} no longer declares {name}; the boundary that cites "
                                  f"it is now arguing from coverage that does not exist")

    def test_the_origin_refresh_race_is_still_an_observable_field(self):
        """An origin refresh moves the frame the geometry is expressed in; it must stay visible.

        It reaches the operator as `origin_refresh_count`, and a reader who cannot see it cannot tell
        a geometry that moved because the estimate was refreshed from one that moved because the
        mission changed.
        """

        self.assertIn("origin_refresh_count",
                      source(PX4_DIR / "src" / "modules" / "mavlink" / "mavlink"
                             / "message_definitions" / "v1.0" / "development.xml"))
        self.assertIn("origin_refresh_count", source(ROS_TRANSPORT))


if __name__ == "__main__":
    unittest.main()

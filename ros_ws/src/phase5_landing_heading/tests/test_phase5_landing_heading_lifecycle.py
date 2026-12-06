#!/usr/bin/env python3
"""Behavioural tests for the Phase 5 bridge's send lifecycle.

The other suites in this package read the node as text. This one *runs* the
decision, because the two properties it pins are about what happens between two
sends and cannot be seen in any single call:

  * **A retained target is re-numbered.** The adapter that produces the target is
    also the thing that retains it across a high-edge-risk frame, and the request
    it hands back was built for an earlier transmission -- with that
    transmission's sequence on it. Sending it verbatim puts one sequence on the
    wire twice, and PX4 refuses a repeat, so an authorized retained target is
    discarded as a replay. The sequence therefore belongs to the send.

  * **The window boundary is settled wherever the status is read.** A disarm, a
    mode exit or a go-around arrives on the status the timer polls, not on a
    guidance frame. If only the send path pays attention, the adapter keeps the
    target for the whole gap and the next landing re-sends it under a new flight
    session.

Both are exercised against the real ``px4_interface`` ``SemanticAdapter``, so the
retention and its timeout are the production ones: what this suite pins is where
the boundary of that retention is enforced, not a re-implementation of it.

No ROS runtime is needed. ``rospy`` and ``std_msgs`` are stubbed before the node
module is imported when they are not already importable, exactly as
``phase5_landing_full_chain_test.py`` does, so the suite cannot bind a socket or
start a node either way.
"""

import importlib
import importlib.util
import json
import math
import shutil
import sys
import tempfile
import types
import unittest
from pathlib import Path


PACKAGE = Path(__file__).resolve().parents[1]
ROS_SRC = PACKAGE.parent
BRIDGE_SCRIPTS = PACKAGE / "scripts"
ADAPTER_SCRIPTS = ROS_SRC / "px4_interface" / "scripts"

# The Phase 5 launch file's own bridge parameters, at the values it sets them,
# so the retention timeout and the correction bound under test are the ones the
# node is deployed with. The one exception is the yaw sign, and it has to be an
# exception: the launch exposes `calibrated_yaw_sign` as an argument defaulting
# to 0, and 0 is the adapter's "uncalibrated" sentinel -- it refuses every
# command with `camera_to_px4_sign_uncalibrated`, by design, until a deployment
# names the verified camera/body-to-PX4-NED sign. A suite that ran with the
# default would exercise a node that sends nothing and would prove nothing about
# what it sends, so the verified sign is named here and every other value is the
# launch's.
ADAPTER_PARAMETERS = dict(
    calibrated_yaw_sign=-1,
    max_visual_correction_deg=12.0,
    heading_status_max_age_sec=0.25,
    cached_advice_timeout_sec=0.60,
    relative_ttl_us=150000,
    aligned_correction_tolerance_deg=1.0,
)

BOOT_NONCE = 0x0000B00700000000
FIRST_FLIGHT = 0x00005E5500000001
SECOND_FLIGHT = 0x00005E5500000002
HEADING_TIMESTAMP = 1_000_000


def _install_ros_stubs():
    """Make ``rospy`` importable, without a ROS environment and without faking one.

    A real ROS installation is used when there is one: a stub standing in for it
    would be this suite testing a node it had just replaced the runtime of. The
    stubs are installed only when ``rospy`` genuinely cannot be imported, and
    ``_import_modules`` takes them back out afterwards, because they are this
    module's business and not the next test module's: an ``unittest discover``
    run shares one interpreter, and a synthetic ``rospy`` left in ``sys.modules``
    makes every later ``importlib.util.find_spec("rospy")`` raise on its missing
    ``__spec__`` -- which is how this suite would otherwise decide for its
    neighbours that ROS is present and half-present at the same time.
    """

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
    """The bridge module and the two it imports, resolved from this tree's source.

    The paths are inserted in the order the node itself inserts them, so the
    modules returned are the ones the node would run.
    """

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
        for name in stubbed:
            sys.modules.pop(name, None)
    return bridge, mavlink, semantic


BRIDGE, MAVLINK, SEMANTIC = _import_modules()


def guidance(correction_deg=3.0, risk="none", edge_recovery_authorized=False):
    return json.dumps({
        "schema_version": 2,
        "available": True,
        "availability_reason": "ok",
        "correction_units": "degrees",
        "positive_correction_convention": "rightward_image_alignment_correction",
        "target": "reduce_runway_heading_error_to_zero",
        "freshness": "fresh",
        "stability": "stable",
        "visual_correction_deg": correction_deg,
        "lateral_edge_risk": risk,
        "edge_recovery_authorized": edge_recovery_authorized,
    })


def status(now, *, armed_session=FIRST_FLIGHT, eligible=True, heading=0.10,
           heading_timestamp=HEADING_TIMESTAMP, boot_nonce=BOOT_NONCE, state=2,
           received=None):
    return MAVLINK.Phase5LandingStatus(
        px4_boot_nonce=boot_nonce,
        armed_session_id=armed_session,
        vehicle_heading_rad_ned=heading,
        vehicle_heading_timestamp=heading_timestamp,
        protocol_version=MAVLINK.PROTOCOL_VERSION,
        state=state,
        landing_eligible=eligible,
        received_monotonic_sec=now if received is None else received,
    )


class RecordingTransport:
    """A transport whose status is scripted and whose sends are recorded."""

    def __init__(self, current=None):
        self.current = current
        self.sent = []

    def poll_status(self, now_monotonic_sec):
        return self.current

    def send_evidence(self, **fields):
        self.sent.append(fields)


class BridgeLifecycleTestCase(unittest.TestCase):
    def build(self, current=None, request_tx_enabled=True):
        adapter = SEMANTIC.SemanticAdapter(SEMANTIC.AdapterConfig(**ADAPTER_PARAMETERS))
        transport = RecordingTransport(current)
        bridge = BRIDGE.Phase5LandingHeadingBridge(
            adapter, transport,
            request_tx_enabled=request_tx_enabled,
            status_max_age_sec=0.5,
        )
        return bridge, adapter, transport


class RetainedTargetNumberingTest(BridgeLifecycleTestCase):
    """The sequence and the heading stamp describe the transmission."""

    def test_a_retained_target_is_sent_with_a_new_sequence_each_time(self):
        """The review's reproduction: the retained request re-used its own number.

        A valid frame produces and sends sequence 1. A high-edge-risk frame has no
        correction of its own to send, so the adapter hands back the request it
        built for the first -- with sequence 1 still on it. Sent verbatim, the
        wire carries 1 twice, PX4 refuses the second as a replay, and the target
        the adapter retained for exactly this situation is the one that never
        arrives.
        """

        now = 10.0
        bridge, _, transport = self.build(status(now))
        bridge.consume_guidance(guidance(), now)
        bridge.consume_guidance(guidance(risk="high"), now + 0.01)

        self.assertEqual(len(transport.sent), 2,
                         "the retained target was not sent at all, so this scenario proves nothing "
                         "about its sequence")
        self.assertEqual([fields["sequence"] for fields in transport.sent], [1, 2],
                         "the retained target was re-sent with the sequence of the message that "
                         "built it, which PX4 refuses as a replay")
        self.assertEqual(bridge.evidence_sent, 2)

    def test_the_retained_target_is_still_the_one_the_adapter_authorized(self):
        """Re-numbering a send must not re-derive the target.

        The point of the retention is that a high-edge-risk frame keeps steering on
        the last target the adapter authorized. A fix that re-derived the target
        from the *current* heading would defeat it while looking like one: the
        target is an absolute ground heading, so it must not follow a heading that
        changed after it was formed.
        """

        now = 20.0
        bridge, _, transport = self.build(status(now, heading=0.10))
        bridge.consume_guidance(guidance(correction_deg=3.0), now)
        first_target = transport.sent[0]["target_ground_heading_rad_ned"]

        # PX4's heading moved on, and the next frame is a high-edge-risk one.
        transport.current = status(now + 0.01, heading=0.60)
        bridge.consume_guidance(guidance(risk="high"), now + 0.01)

        self.assertEqual(len(transport.sent), 2)
        self.assertAlmostEqual(transport.sent[1]["target_ground_heading_rad_ned"], first_target,
                               places=6,
                               msg="the retained target was not the target the adapter authorized")
        self.assertNotAlmostEqual(transport.sent[1]["target_ground_heading_rad_ned"],
                                  first_target + (0.60 - 0.10), places=4,
                                  msg="the retained target tracked the heading change instead of "
                                      "staying the target the adapter authorized")

    def test_the_retained_target_is_stamped_with_the_current_heading_sample(self):
        """PX4 ages the heading sample the decision claims to rest on.

        The claim has to be about the status this node is acting on now. Carrying
        the older one forward states that a decision taken on the current status
        rests on a sample the bridge has stopped looking at.
        """

        now = 30.0
        bridge, _, transport = self.build(status(now, heading=0.10,
                                                 heading_timestamp=HEADING_TIMESTAMP))
        bridge.consume_guidance(guidance(), now)

        transport.current = status(now + 0.01, heading=0.60,
                                   heading_timestamp=HEADING_TIMESTAMP + 500_000)
        bridge.consume_guidance(guidance(risk="high"), now + 0.01)

        self.assertEqual(transport.sent[0]["vehicle_heading_timestamp"], HEADING_TIMESTAMP)
        self.assertEqual(transport.sent[1]["vehicle_heading_timestamp"], HEADING_TIMESTAMP + 500_000,
                         "the retained target claimed to rest on the heading sample of the "
                         "message that built it, not the one being acted on")

    def test_the_adapters_own_retention_timeout_is_unchanged(self):
        """The bridge does not extend what the adapter is willing to retain.

        Retention past the adapter's own timeout is not this node's to grant, and
        handing the sequence back to the sender must not have become one. Once the
        cached advice has aged out, a high-edge-risk frame has nothing to send and
        nothing is sent: there is no second copy of the target being kept here.
        """

        now = 40.0
        bridge, _, transport = self.build(status(now, received=now))
        bridge.consume_guidance(guidance(), now)
        self.assertEqual(len(transport.sent), 1)

        stale = now + ADAPTER_PARAMETERS["cached_advice_timeout_sec"] + 0.01
        transport.current = status(stale, received=stale)
        bridge.consume_guidance(guidance(risk="high"), stale)

        self.assertEqual(len(transport.sent), 1,
                         "a target was sent after the adapter's own retention timeout expired")
        self.assertEqual(bridge.last_reason, "lateral_edge_risk_high_no_cached_advice")


class StatusBoundaryTest(BridgeLifecycleTestCase):
    """The window ends where the status says it does, not where guidance arrives."""

    def _populate(self, bridge, transport, now):
        bridge.consume_guidance(guidance(), now)
        self.assertEqual(len(transport.sent), 1, "the precondition target was never sent")

    def test_the_status_timer_alone_closes_the_window(self):
        """No guidance frame is delivered after the flight leaves eligibility."""

        now = 50.0
        bridge, _, transport = self.build(status(now))
        self._populate(bridge, transport, now)

        transport.current = status(now + 0.1, eligible=False, state=1)
        bridge.status_observation(now + 0.1)  # the 10 Hz timer; no guidance callback

        transport.current = status(now + 0.2, eligible=True)
        bridge.consume_guidance(guidance(risk="high"), now + 0.2)

        self.assertEqual(len(transport.sent), 1,
                         "a target authorized before the window closed was sent after it reopened, "
                         "with no guidance frame in between to notice the boundary")
        self.assertEqual(bridge.last_reason, "lateral_edge_risk_high_no_cached_advice")

    def test_a_disarm_between_frames_does_not_carry_the_target_into_the_next_flight(self):
        """The review's reproduction, through the timer the node actually runs.

        The status goes eligible-flight-A -> disarmed -> eligible-flight-B and not
        one guidance frame is delivered in between. The old target must not be
        presented as flight B's first post-landed evidence.

        A change of armed session is a boundary the send path can also see, so
        this scenario holds whether or not the timer settles it; the case that
        only the timer can catch is the go-around in the same session, which
        ``test_the_status_timer_alone_closes_the_window`` pins, and the mutation
        checks hold each of the two to the scenario that actually needs it.
        """

        now = 60.0
        bridge, _, transport = self.build(status(now, armed_session=FIRST_FLIGHT))
        self._populate(bridge, transport, now)

        disarm = now + 0.1
        transport.current = status(disarm, armed_session=0, eligible=False, state=1)
        bridge.status_observation(disarm)

        rearm = now + 0.5
        transport.current = status(rearm, armed_session=SECOND_FLIGHT, eligible=True)
        bridge.status_observation(rearm)

        bridge.consume_guidance(guidance(risk="high"), now + 0.6)

        self.assertEqual(len(transport.sent), 1,
                         "a target formed for the previous armed session was re-sent under the "
                         "new one")
        self.assertEqual(bridge.last_reason, "lateral_edge_risk_high_no_cached_advice")

    def test_a_new_armed_session_is_a_boundary_even_without_a_disarm_sample(self):
        """A missed status must not be the only thing that closes a window.

        Nothing forces a bridge to observe the disarmed status, and a link that
        was degraded across a re-arm is exactly when one is missed. The session the
        target was authorized under is the boundary, so a status naming a
        different one closes the window on its own.
        """

        now = 70.0
        bridge, _, transport = self.build(status(now, armed_session=FIRST_FLIGHT))
        self._populate(bridge, transport, now)

        transport.current = status(now + 0.1, armed_session=SECOND_FLIGHT, eligible=True)
        observation = bridge.status_observation(now + 0.1)

        self.assertEqual(bridge.last_reason, "px4_flight_session_changed",
                         "a new armed session was not treated as a boundary")
        self.assertEqual(observation["px4_armed_session_id"], SECOND_FLIGHT)

        bridge.consume_guidance(guidance(risk="high"), now + 0.2)

        self.assertEqual(len(transport.sent), 1,
                         "a session change with no disarmed status in between left the previous "
                         "flight's target live")

    def test_a_boot_change_still_restarts_the_sender_session(self):
        """The boundary that was already handled must not have been lost in the merge."""

        now = 80.0
        bridge, _, transport = self.build(status(now))
        self._populate(bridge, transport, now)
        first_session = bridge._session_id

        transport.current = status(now + 0.1, boot_nonce=BOOT_NONCE + 1)
        bridge.status_observation(now + 0.1)

        self.assertNotEqual(bridge._session_id, first_session,
                            "a new PX4 boot kept the previous sender session")
        self.assertEqual(bridge._sequence, 0, "a new PX4 boot kept the previous sequence")
        self.assertEqual(bridge.last_reason, "px4_rebooted")

    def test_the_retained_target_does_not_survive_into_the_next_flight(self):
        """The end-to-end statement the two boundary tests above are halves of.

        Flight A ends, flight B lands, and the first thing flight B hears is a
        high-edge-risk frame -- the frame whose whole purpose is to keep steering
        on a retained target. It must find nothing retained, and it must be
        reported as having found nothing rather than as a send.
        """

        now = 85.0
        bridge, _, transport = self.build(status(now, armed_session=FIRST_FLIGHT))
        self._populate(bridge, transport, now)

        for moment, armed, eligible, state in (
            (now + 0.1, 0, False, 1),                 # disarmed, seen by the timer
            (now + 0.5, SECOND_FLIGHT, False, 1),     # re-armed, still on the ground
            (now + 9.0, SECOND_FLIGHT, True, 2),      # flight B comes back down
        ):
            transport.current = status(moment, armed_session=armed, eligible=eligible, state=state)
            bridge.status_observation(moment)

        bridge.consume_guidance(guidance(risk="high"), now + 9.1)

        self.assertEqual(len(transport.sent), 1,
                         "flight A's target was presented as flight B's first post-landed evidence")
        self.assertEqual(bridge.last_reason, "lateral_edge_risk_high_no_cached_advice")


class BridgeMutationTest(unittest.TestCase):
    """Each scenario above must fail for the change it was written for.

    The suite above says the fixed node behaves. It does not say *why*: a test
    that passes for an unrelated reason looks exactly like a regression test
    until the day it is needed. So each half of this node's fix is reverted in
    turn, in a copy of the file, and the scenario that is supposed to notice the
    reversion has to come out differently. A scenario that survives its own
    mutation was not testing the fix.

    The copies are loaded from a scratch tree shaped like this one, because the
    node resolves its Phase 3 sibling relative to its own location; nothing in
    the repository is written.
    """

    # (name, exact old text, replacement) -- one reverted half each.
    MUTATIONS = (
        (
            "the_wire_sequence_is_the_requests_not_the_sends",
            "        wire_sequence = self._sequence + 1\n",
            "        wire_sequence = result.request.sequence\n",
        ),
        (
            # Anchored past the `sequence=` line so this names the send, not the
            # `Px4HeadingStatus` built for the adapter, which carries the same text.
            "the_heading_stamp_is_the_requests_not_the_statuss",
            "            sequence=wire_sequence,\n"
            "            vehicle_heading_timestamp=status.vehicle_heading_timestamp,\n",
            "            sequence=wire_sequence,\n"
            "            vehicle_heading_timestamp=result.request.vehicle_heading_timestamp,\n",
        ),
        (
            "the_status_timer_reads_without_settling_the_boundary",
            '        status = self._read_status(now_monotonic_sec)\n'
            '        return {\n'
            '            "request_tx_enabled": self._request_tx_enabled,\n',
            '        status = self._transport.poll_status(now_monotonic_sec)\n'
            '        return {\n'
            '            "request_tx_enabled": self._request_tx_enabled,\n',
        ),
        (
            "the_send_path_reads_without_settling_the_boundary",
            "        status = self._read_status(now_monotonic_sec)\n"
            "\n"
            "        if status is None:\n",
            "        status = self._transport.poll_status(now_monotonic_sec)\n"
            "\n"
            "        if status is None:\n",
        ),
        (
            "the_retained_target_is_rederived_from_the_live_heading",
            "            target_ground_heading_rad_ned=result.request.target_ground_heading_rad_ned,\n",
            "            target_ground_heading_rad_ned=status.vehicle_heading_rad_ned,\n",
        ),
    )

    # (mutation name, scenario, the value the scenario returns when the node is whole)
    EXPECTATIONS = (
        ("the_wire_sequence_is_the_requests_not_the_sends", "_second_send_of_a_retained_pair", (1, 2)),
        ("the_heading_stamp_is_the_requests_not_the_statuss", "_stamps_of_a_retained_pair",
         (HEADING_TIMESTAMP, HEADING_TIMESTAMP + 500_000)),
        ("the_status_timer_reads_without_settling_the_boundary", "_sends_after_a_go_around", 1),
        ("the_send_path_reads_without_settling_the_boundary", "_sends_after_a_session_change", 1),
        # Stated as comparisons rather than as angles: the second send must carry the target the
        # first one did, and that target must not be the one the live 0.60 rad heading would give.
        ("the_retained_target_is_rederived_from_the_live_heading", "_retained_target",
         (True, True)),
    )

    BRIDGE_SOURCE = (BRIDGE_SCRIPTS / "phase5_landing_heading_bridge.py").read_text()

    def _load_variant(self, name, source):
        """The node as given, importable, with its scratch tree torn down after."""

        tree = tempfile.mkdtemp(prefix="phase5_bridge_variant_")
        self.addCleanup(shutil.rmtree, tree, True)
        scripts = Path(tree) / "phase5_landing_heading" / "scripts"
        scripts.mkdir(parents=True)
        (Path(tree) / "px4_interface").symlink_to(ROS_SRC / "px4_interface")
        for sibling in ("phase5_landing_mavlink.py", "phase5_heading_gate.py"):
            (scripts / sibling).write_text((BRIDGE_SCRIPTS / sibling).read_text())
        module_path = scripts / "phase5_landing_heading_bridge.py"
        module_path.write_text(source)

        spec = importlib.util.spec_from_file_location(name, module_path)
        module = importlib.util.module_from_spec(spec)
        before = list(sys.path)
        stubbed = _install_ros_stubs()
        try:
            spec.loader.exec_module(module)
        finally:
            sys.path[:] = before
            for stub in stubbed:
                sys.modules.pop(stub, None)
        return module

    def _bridged(self, module, now, heading=0.10, heading_timestamp=HEADING_TIMESTAMP):
        adapter = SEMANTIC.SemanticAdapter(SEMANTIC.AdapterConfig(**ADAPTER_PARAMETERS))
        transport = RecordingTransport(status(now, heading=heading,
                                              heading_timestamp=heading_timestamp))
        bridge = module.Phase5LandingHeadingBridge(
            adapter, transport, request_tx_enabled=True, status_max_age_sec=0.5)
        return bridge, transport

    # -- the scenarios, reduced to the one value that distinguishes the two nodes -----------------

    def _second_send_of_a_retained_pair(self, module):
        bridge, transport = self._bridged(module, 10.0)
        bridge.consume_guidance(guidance(), 10.0)
        bridge.consume_guidance(guidance(risk="high"), 10.01)
        sequences = [fields["sequence"] for fields in transport.sent]
        return tuple(sequences) if len(sequences) == 2 else "not two sends"

    def _stamps_of_a_retained_pair(self, module):
        bridge, transport = self._bridged(module, 30.0)
        bridge.consume_guidance(guidance(), 30.0)
        transport.current = status(30.01, heading_timestamp=HEADING_TIMESTAMP + 500_000)
        bridge.consume_guidance(guidance(risk="high"), 30.01)
        stamps = [fields["vehicle_heading_timestamp"] for fields in transport.sent]
        return tuple(stamps) if len(stamps) == 2 else "not two sends"

    def _sends_after_a_go_around(self, module):
        """Eligibility drops and returns inside one armed session; no guidance in the gap."""

        bridge, transport = self._bridged(module, 50.0)
        bridge.consume_guidance(guidance(), 50.0)
        transport.current = status(50.1, eligible=False, state=1)
        bridge.status_observation(50.1)
        transport.current = status(50.2)
        bridge.consume_guidance(guidance(risk="high"), 50.2)
        return len(transport.sent)

    def _sends_after_a_session_change(self, module):
        """A new armed session, seen for the first time on the send path."""

        bridge, transport = self._bridged(module, 70.0)
        bridge.consume_guidance(guidance(), 70.0)
        transport.current = status(70.1, armed_session=SECOND_FLIGHT)
        bridge.consume_guidance(guidance(risk="high"), 70.1)
        return len(transport.sent)

    def _retained_target(self, module):
        bridge, transport = self._bridged(module, 20.0, heading=0.10)
        bridge.consume_guidance(guidance(correction_deg=3.0), 20.0)
        transport.current = status(20.01, heading=0.60)
        bridge.consume_guidance(guidance(risk="high"), 20.01)
        targets = [fields["target_ground_heading_rad_ned"] for fields in transport.sent]
        if len(targets) != 2:
            return "not two sends"
        live = 0.60 - math.radians(3.0)
        return (targets[1] == targets[0], abs(targets[1] - live) > 1e-6)

    # -- the assertions --------------------------------------------------------------------------

    def test_every_mutation_is_present_exactly_once(self):
        for name, old, new in self.MUTATIONS:
            self.assertEqual(self.BRIDGE_SOURCE.count(old), 1,
                             f"the text {name} reverts is not in the node exactly once; the "
                             f"mutation would test something other than what it names")
            self.assertNotEqual(old, new)

    def test_the_whole_node_satisfies_every_scenario(self):
        whole = self._load_variant("phase5_bridge_whole", self.BRIDGE_SOURCE)
        for name, scenario_name, expected in self.EXPECTATIONS:
            with self.subTest(mutation=name):
                self.assertEqual(
                    getattr(self, scenario_name)(whole), expected,
                    f"{scenario_name} does not report {expected!r} for the node under test, so the "
                    f"mutation that reverts {name} would be checked against the wrong value")

    def test_every_mutation_breaks_the_scenario_that_names_it(self):
        expectations = {name: (scenario, value) for name, scenario, value in self.EXPECTATIONS}
        for name, old, new in self.MUTATIONS:
            scenario_name, expected = expectations[name]
            with self.subTest(mutation=name):
                mutated = self._load_variant(
                    f"phase5_bridge_{name}", self.BRIDGE_SOURCE.replace(old, new))
                self.assertNotEqual(
                    getattr(self, scenario_name)(mutated), expected,
                    f"{name} was reverted and {scenario_name} did not notice: the scenario is not "
                    f"testing that half of the fix")


class SendGateUnchangedTest(BridgeLifecycleTestCase):
    """The fix must not have widened what may be sent."""

    def test_nothing_is_sent_while_the_guidance_gate_is_closed(self):
        now = 100.0
        bridge, _, transport = self.build(status(now))
        bridge.consume_guidance("not json", now)
        bridge.consume_guidance(json.dumps({
            "schema_version": 2, "available": False, "availability_reason": "no_runway",
        }), now + 0.01)
        self.assertEqual(transport.sent, [])
        self.assertEqual(bridge.evidence_sent, 0)

    def test_nothing_is_sent_before_the_flight_is_eligible(self):
        now = 110.0
        bridge, _, transport = self.build(status(now, eligible=False, state=1))
        bridge.consume_guidance(guidance(), now)
        self.assertEqual(transport.sent, [])
        self.assertEqual(bridge.last_reason, "flight_not_eligible_state_1")

    def test_the_static_transmit_switch_still_holds(self):
        now = 120.0
        bridge, _, transport = self.build(status(now), request_tx_enabled=False)
        bridge.consume_guidance(guidance(), now)
        self.assertEqual(transport.sent, [])
        self.assertEqual(bridge.last_reason, "request_tx_disabled")


if __name__ == "__main__":
    unittest.main()

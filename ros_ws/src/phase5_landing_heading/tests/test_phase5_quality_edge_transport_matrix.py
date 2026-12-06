#!/usr/bin/env python3
"""The quality / lateral-edge-risk boundary matrix, run through the real chain.

Quality and edge risk are the two vision fields whose raw values stop at the ROS
boundary. Neither is a field of ``PHASE5_LANDING_EVIDENCE`` (id 42002): the
message carries the eight identity/target fields only. So the only honest way to
say what either field does to the aircraft is to run the whole production chain
and record whether a frame actually left, and what that frame carried.

This suite therefore enters exactly where the production chain enters --

    build_runway_state(VisionObservation, previous, RunwayStateConfig)
      -> build_guidance(state, previous_correction_deg, GuidanceConfig)
      -> the real px4_interface SemanticAdapter, through the real
         Phase5LandingHeadingBridge
      -> the transport, whose sends are recorded

-- and never calls a later stage with a hand-built input, so a case cannot pass
by satisfying a stage the producer would not have fed. (The one exception is
``RawFieldBoundaryTest.test_the_adapter_itself_has_no_quality_gate``, which is
labelled as the boundary probe it is.)

Each of the four cases is run in **both** pre-states, because that is where the
answers part company:

  * no old target to retain, and
  * a retainable old target already sent, still inside the adapter's retention
    window.

Three outcomes are possible and all three are results, not errors: a new target
is sent, a *retained* old target is sent, or nothing is sent at all. The suite
records which one happened per case; it does not assert up front that low
quality or unauthorised high edge risk means "no message". A retained target is
never counted as a fresh visual target: every row records the frame's target,
its sequence, its heading stamp and its session, so the two are distinguishable
in the evidence.

The minimum-quality threshold is a real deployment parameter
(``RunwayStateConfig.min_quality``, also exposed as the node's ``~min_quality``).
Its default is ``0.0`` and the Phase 5 launch does not set it, so with the
deployed configuration a finite confidence can never fall below it. The
below-minimum case is therefore run at an explicitly recorded positive threshold
-- set through the existing config interface, with no production change -- and
the default configuration's own behaviour is recorded separately rather than
quietly assumed to be the same.

No ROS runtime is needed: ``rospy``/``std_msgs`` are stubbed only when they are
genuinely not importable, exactly as ``test_phase5_landing_heading_lifecycle.py``
does, and taken back out afterwards so a shared interpreter is left as it was.
"""

import importlib
import importlib.util
import json
import math
import sys
import types
import unittest
from pathlib import Path


PACKAGE = Path(__file__).resolve().parents[1]
ROS_SRC = PACKAGE.parent
BRIDGE_SCRIPTS = PACKAGE / "scripts"
ADAPTER_SCRIPTS = ROS_SRC / "px4_interface" / "scripts"
STATE_SCRIPTS = ROS_SRC / "runway_state_estimator" / "scripts"
GUIDANCE_SCRIPTS = ROS_SRC / "fixedwing_visual_guidance" / "scripts"

# The Phase 5 launch file's own bridge values, unchanged. `calibrated_yaw_sign`
# is the documented exception: the launch default is 0, the adapter's
# "uncalibrated" sentinel, and a suite running on it would exercise a node that
# refuses everything. The verified deployment sign is named here instead.
ADAPTER_PARAMETERS = dict(
    calibrated_yaw_sign=-1,
    max_visual_correction_deg=12.0,
    heading_status_max_age_sec=0.25,
    cached_advice_timeout_sec=0.60,
    relative_ttl_us=150000,
    aligned_correction_tolerance_deg=1.0,
)
STATUS_MAX_AGE_SEC = 0.5

# The recorded positive threshold for the below-minimum case. Chosen to sit
# strictly above the confidence the case feeds, and inside the producer's own
# accepted range (0.0 <= min_quality <= 1.0).
MIN_QUALITY_UNDER_TEST = 0.5
DEFAULT_MIN_QUALITY = 0.0
BELOW_MINIMUM_CONFIDENCE = 0.3

BOOT_NONCE = 0x0000B00700000000
FLIGHT_SESSION = 0x00005E5500000001
SENDER_SESSION = 0x0000A11CE0000001
HEADING_TIMESTAMP_OLD = 1_000_000
HEADING_TIMESTAMP_NEW = 1_000_500
VEHICLE_HEADING_RAD_NED = 0.10

NOW = 1_000.0
RETENTION_STEP_SEC = 0.10

LATERAL_NONE = 0.10
LATERAL_HIGH = 0.90
HEADING_CENTRE_SEEKING = 3.0
HEADING_CENTRE_OPPOSING = -3.0
# An ordinary heading, used to prime a target that is visibly not the case's own.
HEADING_PRIME = 1.0

SOURCE = "runway"


def _install_ros_stubs():
    """Make ``rospy`` importable only where a real one is not.

    A stub standing in for a present runtime would be this suite testing a node
    it had just replaced the runtime of. The stubs are removed again after the
    import, so a shared ``unittest discover`` interpreter is left as it was.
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
    """The five real modules, resolved from this tree's source.

    Paths are inserted in the order the nodes themselves insert them, so the
    modules returned are the ones the deployed chain would run.
    """

    stubbed = _install_ros_stubs()
    names = (
        "runway_state",
        "takeoff_heading_guidance",
        "semantic_adapter",
        "phase5_landing_mavlink",
        "phase5_landing_heading_bridge",
    )
    for name in names:
        sys.modules.pop(name, None)
    for directory in (
        str(STATE_SCRIPTS),
        str(GUIDANCE_SCRIPTS),
        str(ADAPTER_SCRIPTS),
        str(BRIDGE_SCRIPTS),
    ):
        while directory in sys.path:
            sys.path.remove(directory)
        sys.path.insert(0, directory)
    try:
        state = importlib.import_module("runway_state")
        guidance = importlib.import_module("takeoff_heading_guidance")
        semantic = importlib.import_module("semantic_adapter")
        mavlink = importlib.import_module("phase5_landing_mavlink")
        bridge = importlib.import_module("phase5_landing_heading_bridge")
    finally:
        for name in stubbed:
            sys.modules.pop(name, None)
    return state, guidance, semantic, mavlink, bridge


STATE, GUIDANCE, SEMANTIC, MAVLINK, BRIDGE = _import_modules()


def observation(*, confidence=0.9, heading=HEADING_CENTRE_SEEKING, lateral=LATERAL_NONE,
                age=0.10, interface_valid=True, source=SOURCE):
    return STATE.VisionObservation(
        interface_valid=interface_valid,
        heading_error_deg=heading,
        lateral_error_runway_half_width=lateral,
        confidence=confidence,
        heading_source=source,
        age_sec=age,
    )


def matched_previous(*, confidence=0.9, heading=HEADING_CENTRE_SEEKING,
                     lateral=LATERAL_NONE, age=0.10):
    """A prior observation that makes the current one stable, not a fresh one.

    Heading stability needs two fresh, same-source samples within the heading
    delta; lateral stability needs two fresh, same-sided samples within the
    lateral delta. Both are supplied unchanged, so the only thing each case
    varies is the field it is about.
    """

    return observation(confidence=confidence, heading=heading, lateral=lateral, age=age)


class RecordingTransport:
    """A transport whose status is scripted and whose sends are recorded.

    ``send_evidence`` is called with exactly the eight wire fields, so this
    captures what would leave the node one-for-one; it binds no socket.
    """

    def __init__(self, current=None):
        self.current = current
        self.sent = []

    def poll_status(self, now_monotonic_sec):
        return self.current

    def send_evidence(self, **fields):
        self.sent.append(fields)


class Cycle:
    """One pass through the chain, with everything a row has to record."""

    def __init__(self, state, command, reason, frames):
        self.state = state
        self.command = command
        # The bridge reports the adapter's own reason, so this is the adapter's
        # verdict as it left the chain.
        self.reason = reason
        self.frames = frames

    @property
    def validity_reason(self):
        return self.state.validity_reason

    @property
    def guidance_reason(self):
        return self.command.availability_reason

    @property
    def frame_count(self):
        return len(self.frames)

    @property
    def target(self):
        return self.frames[0]["target_ground_heading_rad_ned"] if self.frames else None


class Harness:
    """The real chain, wired the way the node wires it, over a fresh adapter."""

    def __init__(self):
        self.adapter = SEMANTIC.SemanticAdapter(SEMANTIC.AdapterConfig(**ADAPTER_PARAMETERS))
        self.transport = RecordingTransport()
        self.bridge = BRIDGE.Phase5LandingHeadingBridge(
            self.adapter,
            self.transport,
            request_tx_enabled=True,
            status_max_age_sec=STATUS_MAX_AGE_SEC,
            session_id=SENDER_SESSION,
        )

    @staticmethod
    def status(now, *, heading_timestamp=HEADING_TIMESTAMP_NEW):
        return MAVLINK.Phase5LandingStatus(
            px4_boot_nonce=BOOT_NONCE,
            armed_session_id=FLIGHT_SESSION,
            vehicle_heading_rad_ned=VEHICLE_HEADING_RAD_NED,
            vehicle_heading_timestamp=heading_timestamp,
            protocol_version=MAVLINK.PROTOCOL_VERSION,
            state=2,
            landing_eligible=True,
            received_monotonic_sec=now,
        )

    def cycle(self, obs, *, previous=None, config=None, now=NOW, previous_correction_deg=None,
              heading_timestamp=HEADING_TIMESTAMP_NEW):
        """Producer -> guidance -> adapter -> bridge -> transport, once.

        The adapter is reached the only way production reaches it: through the
        bridge, with the command the guidance module actually built.
        """

        state = STATE.build_runway_state(obs, previous, config or STATE.RunwayStateConfig())
        command = GUIDANCE.build_guidance(
            state.as_dict(), previous_correction_deg, GUIDANCE.GuidanceConfig()
        )
        self.transport.current = self.status(now, heading_timestamp=heading_timestamp)
        before = len(self.transport.sent)
        self.bridge.consume_guidance(json.dumps(command.as_dict()), now)
        frames = list(self.transport.sent[before:])
        return Cycle(state, command, self.bridge.last_reason, frames)

    def prime(self, *, heading=HEADING_PRIME, lateral=LATERAL_NONE, confidence=0.9):
        """Send one ordinary target, so a later case has something to retain.

        The heading is deliberately not a case's own, so a frame that carries
        the primed target is distinguishable from one carrying a freshly built
        target for the case.
        """

        result = self.cycle(
            observation(confidence=confidence, heading=heading, lateral=lateral),
            previous=matched_previous(confidence=confidence, heading=heading, lateral=lateral),
            now=NOW,
            heading_timestamp=HEADING_TIMESTAMP_OLD,
        )
        if result.frame_count != 1:
            raise AssertionError(
                "the pre-state prime must send exactly one frame, got %d (%s)"
                % (result.frame_count, result.reason)
            )
        return result


def target_for(heading_error_deg):
    """The target a freshly built request carries for this heading error."""

    correction = min(
        max(heading_error_deg, -ADAPTER_PARAMETERS["max_visual_correction_deg"]),
        ADAPTER_PARAMETERS["max_visual_correction_deg"],
    )
    return SEMANTIC.wrap_pi(
        VEHICLE_HEADING_RAD_NED
        + ADAPTER_PARAMETERS["calibrated_yaw_sign"] * math.radians(correction)
    )


class Case:
    """One matrix case: the inputs it feeds, and the run that observes them."""

    label = "case"

    def observation(self):
        raise NotImplementedError

    def previous(self):
        return None

    def config(self):
        return STATE.RunwayStateConfig()

    def run(self, with_old_target):
        """The case in one of its two pre-states, always through the real chain."""

        harness = Harness()
        primed = harness.prime() if with_old_target else None
        now = NOW + RETENTION_STEP_SEC if with_old_target else NOW
        result = harness.cycle(
            self.observation(),
            previous=self.previous(),
            config=self.config(),
            now=now,
        )
        return harness, primed, result

    def row(self, with_old_target):
        harness, primed, result = self.run(with_old_target)
        retained = bool(
            result.frame_count
            and primed is not None
            and result.frames[0]["target_ground_heading_rad_ned"]
            == primed.frames[0]["target_ground_heading_rad_ned"]
        )
        frame = result.frames[0] if result.frame_count else {}
        return {
            "case": self.label,
            "pre_state": "retainable_old_target" if with_old_target else "no_old_target",
            "producer_validity_reason": result.validity_reason,
            "guidance_reason": result.guidance_reason,
            "adapter_reason": result.reason,
            "outcome": "retained_old_target" if retained else (
                "new_target" if result.frame_count else "no_frame"
            ),
            "frames": result.frame_count,
            "sequence": frame.get("sequence"),
            "target_rad_ned": frame.get("target_ground_heading_rad_ned"),
            "vehicle_heading_timestamp": frame.get("vehicle_heading_timestamp"),
            "sender_session_id": frame.get("sender_session_id"),
            "flight_session_id": frame.get("flight_session_id"),
            "relative_ttl_us": frame.get("relative_ttl_us"),
            "protocol_version": frame.get("protocol_version"),
        }


class QualityMissing(Case):
    """(a) confidence is not a finite number at all."""

    label = "quality_missing"

    def observation(self):
        return observation(confidence=None, heading=HEADING_CENTRE_SEEKING, lateral=LATERAL_NONE)


class QualityBelowMinimum(Case):
    """(b) confidence is finite but under an explicitly recorded minimum."""

    label = "quality_below_minimum"

    def observation(self):
        return observation(
            confidence=BELOW_MINIMUM_CONFIDENCE,
            heading=HEADING_CENTRE_SEEKING,
            lateral=LATERAL_NONE,
        )

    def previous(self):
        return matched_previous(confidence=BELOW_MINIMUM_CONFIDENCE)

    def config(self):
        return STATE.RunwayStateConfig(min_quality=MIN_QUALITY_UNDER_TEST)


class HighEdgeRiskUnauthorised(Case):
    """(c) high lateral risk whose correction turns *away* from the centre."""

    label = "high_edge_risk_unauthorised"

    def observation(self):
        return observation(
            confidence=0.9, heading=HEADING_CENTRE_OPPOSING, lateral=LATERAL_HIGH
        )

    def previous(self):
        return matched_previous(heading=HEADING_CENTRE_OPPOSING, lateral=LATERAL_HIGH)


class HighEdgeRiskAuthorised(Case):
    """(d) high lateral risk whose correction turns *toward* the centre."""

    label = "high_edge_risk_authorised"

    def observation(self):
        return observation(
            confidence=0.9, heading=HEADING_CENTRE_SEEKING, lateral=LATERAL_HIGH
        )

    def previous(self):
        return matched_previous(heading=HEADING_CENTRE_SEEKING, lateral=LATERAL_HIGH)


CASES = (QualityMissing(), QualityBelowMinimum(), HighEdgeRiskUnauthorised(),
         HighEdgeRiskAuthorised())


def matrix_rows():
    """Every case, in both pre-states, as the row the evidence reports."""

    return [case.row(with_old_target) for case in CASES for with_old_target in (False, True)]


# ---------------------------------------------------------------------------
# (a) quality missing
# ---------------------------------------------------------------------------


class QualityMissingTest(unittest.TestCase):
    case = QualityMissing()

    def test_producer_and_guidance_both_name_the_missing_quality(self):
        for with_old_target in (False, True):
            with self.subTest(old_target=with_old_target):
                _, _, result = self.case.run(with_old_target)
                self.assertEqual(result.validity_reason, "quality_unavailable")
                self.assertFalse(result.state.valid)
                self.assertIsNone(result.state.quality)
                self.assertEqual(result.guidance_reason, "quality_unavailable")
                self.assertFalse(result.command.available)

    def test_no_frame_is_sent_in_either_pre_state(self):
        for with_old_target in (False, True):
            with self.subTest(old_target=with_old_target):
                harness, _, result = self.case.run(with_old_target)
                # The adapter refuses an unavailable command before it ever
                # consults what it was retaining, so an old target cannot
                # rescue this case either.
                self.assertEqual(result.reason, "guidance_unavailable")
                self.assertEqual(result.frame_count, 0)
                self.assertEqual(harness.bridge.evidence_sent, 1 if with_old_target else 0)

    def test_a_retained_old_target_is_not_resurrected_by_a_quality_failure(self):
        harness, primed, result = self.case.run(True)
        self.assertEqual(primed.frame_count, 1)
        self.assertEqual(result.frame_count, 0)
        # Exactly the prime's frame is on the wire, and nothing after it.
        self.assertEqual(len(harness.transport.sent), 1)
        self.assertEqual(harness.transport.sent[0], primed.frames[0])


# ---------------------------------------------------------------------------
# (b) quality below an explicitly recorded minimum
# ---------------------------------------------------------------------------


class QualityBelowMinimumTest(unittest.TestCase):
    case = QualityBelowMinimum()

    def test_the_threshold_used_is_the_recorded_one(self):
        config = self.case.config()
        self.assertEqual(config.min_quality, MIN_QUALITY_UNDER_TEST)
        self.assertGreater(config.min_quality, BELOW_MINIMUM_CONFIDENCE)
        # The producer's own configuration validation accepts this threshold.
        self.assertTrue(STATE.heading_config_is_valid(config))

    def test_producer_and_guidance_both_name_the_below_minimum_quality(self):
        for with_old_target in (False, True):
            with self.subTest(old_target=with_old_target):
                _, _, result = self.case.run(with_old_target)
                self.assertEqual(result.validity_reason, "quality_below_minimum")
                self.assertFalse(result.state.valid)
                self.assertEqual(result.state.quality, BELOW_MINIMUM_CONFIDENCE)
                self.assertEqual(result.guidance_reason, "quality_below_minimum")

    def test_no_frame_is_sent_in_either_pre_state(self):
        for with_old_target in (False, True):
            with self.subTest(old_target=with_old_target):
                harness, _, result = self.case.run(with_old_target)
                self.assertEqual(result.reason, "guidance_unavailable")
                self.assertEqual(result.frame_count, 0)
                self.assertEqual(len(harness.transport.sent), 1 if with_old_target else 0)

    def test_the_deployed_default_would_not_reject_this_confidence(self):
        """The default threshold cannot form this case; recorded, not assumed.

        With ``min_quality`` at its default 0.0 -- which is what the Phase 5
        launch leaves it at -- a confidence of 0.3 is not below the minimum, so
        the producer keeps the state valid. The below-minimum case above is
        reachable only because the threshold was raised explicitly.
        """

        default_config = STATE.RunwayStateConfig()
        self.assertEqual(default_config.min_quality, DEFAULT_MIN_QUALITY)
        state = STATE.build_runway_state(
            self.case.observation(), self.case.previous(), default_config
        )
        self.assertTrue(state.valid)
        self.assertEqual(state.validity_reason, "ok")
        # At the default, only a negative confidence reaches the branch -- which
        # no real confidence can be.
        negative = STATE.build_runway_state(
            observation(confidence=-0.01), self.case.previous(), default_config
        )
        self.assertEqual(negative.validity_reason, "quality_below_minimum")


# ---------------------------------------------------------------------------
# (c) high edge risk, no inward authorisation
# ---------------------------------------------------------------------------


class HighEdgeRiskUnauthorisedTest(unittest.TestCase):
    case = HighEdgeRiskUnauthorised()

    def test_the_producer_marks_high_risk_but_keeps_the_state_valid(self):
        for with_old_target in (False, True):
            with self.subTest(old_target=with_old_target):
                _, _, result = self.case.run(with_old_target)
                self.assertEqual(result.validity_reason, "ok")
                self.assertTrue(result.state.valid)
                self.assertEqual(result.state.lateral_edge_risk, "high")
                # Edge risk annotates; it does not gate heading validity.
                self.assertTrue(result.command.available)

    def test_the_guidance_authorization_is_withheld(self):
        for with_old_target in (False, True):
            with self.subTest(old_target=with_old_target):
                _, _, result = self.case.run(with_old_target)
                self.assertFalse(result.command.edge_recovery_authorized)
                self.assertEqual(result.command.lateral_edge_risk, "high")

    def test_without_a_retainable_target_nothing_is_sent(self):
        harness, _, result = self.case.run(False)
        self.assertEqual(result.reason, "lateral_edge_risk_high_no_cached_advice")
        self.assertEqual(result.frame_count, 0)
        self.assertEqual(harness.bridge.evidence_sent, 0)

    def test_with_a_retainable_target_the_old_target_is_sent_and_is_not_a_new_one(self):
        """A frame *is* produced here -- as the retained target, not a new one.

        The case's own heading error has the opposite sign to the prime's, so a
        newly built request would carry a visibly different target. The frame
        that leaves carries the prime's target, which is what makes it a
        retention rather than fresh visual evidence.
        """

        harness, primed, result = self.case.run(True)
        self.assertEqual(result.reason, "lateral_edge_risk_high_retained_request")
        self.assertEqual(result.frame_count, 1)

        frame = result.frames[0]
        old_target = primed.frames[0]["target_ground_heading_rad_ned"]
        fresh = target_for(HEADING_CENTRE_OPPOSING)
        self.assertNotAlmostEqual(old_target, fresh, places=6)

        self.assertAlmostEqual(frame["target_ground_heading_rad_ned"], old_target, places=12)
        self.assertNotAlmostEqual(frame["target_ground_heading_rad_ned"], fresh, places=6)

        # The retained target is re-numbered and re-stamped for this
        # transmission: it is the same target, presented as a new send.
        self.assertEqual(frame["sequence"], 2)
        self.assertEqual(primed.frames[0]["sequence"], 1)
        self.assertEqual(frame["vehicle_heading_timestamp"], HEADING_TIMESTAMP_NEW)
        self.assertNotEqual(
            frame["vehicle_heading_timestamp"],
            primed.frames[0]["vehicle_heading_timestamp"],
        )
        self.assertEqual(frame["sender_session_id"], SENDER_SESSION)
        self.assertEqual(frame["flight_session_id"], FLIGHT_SESSION)
        self.assertEqual(frame["px4_boot_nonce"], BOOT_NONCE)
        self.assertEqual(frame["relative_ttl_us"], ADAPTER_PARAMETERS["relative_ttl_us"])
        self.assertEqual(frame["protocol_version"], 1)
        self.assertEqual(harness.bridge.evidence_sent, 2)

    def test_the_retention_expires_at_the_adapters_own_timeout(self):
        """Past the timeout the same case sends nothing, with a before and after.

        The retention bound is the adapter's production one; this records where
        it lands from the outside, not a re-implementation of it. The two sample
        points sit well clear of the boundary on either side.
        """

        timeout = ADAPTER_PARAMETERS["cached_advice_timeout_sec"]
        harness = Harness()
        harness.prime()

        inside = harness.cycle(self.case.observation(), previous=self.case.previous(),
                               now=NOW + timeout / 2.0)
        self.assertEqual(inside.frame_count, 1)
        self.assertEqual(inside.reason, "lateral_edge_risk_high_retained_request")

        expired = harness.cycle(self.case.observation(), previous=self.case.previous(),
                                now=NOW + timeout + RETENTION_STEP_SEC)
        self.assertEqual(expired.frame_count, 0)
        self.assertEqual(expired.reason, "lateral_edge_risk_high_no_cached_advice")


# ---------------------------------------------------------------------------
# (d) high edge risk, with inward authorisation
# ---------------------------------------------------------------------------


class HighEdgeRiskAuthorisedTest(unittest.TestCase):
    case = HighEdgeRiskAuthorised()

    def test_the_guidance_grants_the_inward_authorization(self):
        for with_old_target in (False, True):
            with self.subTest(old_target=with_old_target):
                _, _, result = self.case.run(with_old_target)
                self.assertEqual(result.validity_reason, "ok")
                self.assertEqual(result.state.lateral_edge_risk, "high")
                self.assertEqual(result.state.lateral_stability, "stable")
                self.assertTrue(result.command.edge_recovery_authorized)
                self.assertTrue(result.command.available)

    def test_a_fresh_target_is_sent_in_both_pre_states(self):
        for with_old_target in (False, True):
            with self.subTest(old_target=with_old_target):
                harness, _, result = self.case.run(with_old_target)
                self.assertEqual(result.reason, "ok")
                self.assertEqual(result.frame_count, 1)

                frame = result.frames[0]
                expected = SEMANTIC.wrap_pi(
                    VEHICLE_HEADING_RAD_NED
                    + ADAPTER_PARAMETERS["calibrated_yaw_sign"]
                    * math.radians(result.command.visual_correction_deg)
                )
                self.assertAlmostEqual(
                    frame["target_ground_heading_rad_ned"], expected, places=12
                )
                self.assertEqual(frame["sequence"], 2 if with_old_target else 1)
                self.assertEqual(frame["vehicle_heading_timestamp"], HEADING_TIMESTAMP_NEW)
                self.assertEqual(frame["sender_session_id"], SENDER_SESSION)
                self.assertEqual(frame["relative_ttl_us"], ADAPTER_PARAMETERS["relative_ttl_us"])
                self.assertEqual(harness.bridge.evidence_sent, 2 if with_old_target else 1)

    def test_an_authorised_high_risk_frame_does_not_reuse_the_retained_target(self):
        """Authorisation bypasses retention entirely: a new target is built.

        The prime's target was built from a different heading error, so reusing
        it would be detectable; the frame must carry the case's own target.
        """

        harness = Harness()
        primed = harness.prime()
        result = harness.cycle(self.case.observation(), previous=self.case.previous(),
                               now=NOW + RETENTION_STEP_SEC)
        self.assertEqual(result.frame_count, 1)
        self.assertNotAlmostEqual(
            result.frames[0]["target_ground_heading_rad_ned"],
            primed.frames[0]["target_ground_heading_rad_ned"],
            places=6,
        )
        self.assertAlmostEqual(
            result.frames[0]["target_ground_heading_rad_ned"],
            target_for(HEADING_CENTRE_SEEKING),
            places=12,
        )


# ---------------------------------------------------------------------------
# The boundary itself: where the two raw fields stop
# ---------------------------------------------------------------------------


class RawFieldBoundaryTest(unittest.TestCase):
    def test_the_wire_frame_carries_no_quality_or_edge_field(self):
        """The eight fields are the whole message; neither raw field is on it."""

        harness = Harness()
        result = harness.cycle(
            HighEdgeRiskAuthorised().observation(),
            previous=HighEdgeRiskAuthorised().previous(),
        )
        self.assertEqual(result.frame_count, 1)
        self.assertEqual(
            set(result.frames[0]),
            {
                "px4_boot_nonce",
                "flight_session_id",
                "sender_session_id",
                "sequence",
                "vehicle_heading_timestamp",
                "target_ground_heading_rad_ned",
                "relative_ttl_us",
                "protocol_version",
            },
        )

    def test_the_adapter_itself_has_no_quality_gate(self):
        """Quality is not read at the adapter; it acts only upstream.

        A command that is otherwise fully valid is accepted by the real adapter
        whatever its ``quality`` says, because ``_validate_command`` never reads
        the key. Quality changes the outcome only by way of the producer's
        validity and the guidance availability that follows from it -- which is
        what the matrix cases above exercise. This is a deliberate boundary
        probe on hand-built input, not a case entered from the producer.
        """

        harness = Harness()
        harness.transport.current = Harness.status(NOW)
        command = {
            "schema_version": 2,
            "available": True,
            "availability_reason": "ok",
            "correction_units": "degrees",
            "positive_correction_convention": "rightward_image_alignment_correction",
            "target": "reduce_runway_heading_error_to_zero",
            "freshness": "fresh",
            "stability": "stable",
            "visual_correction_deg": HEADING_CENTRE_SEEKING,
            "lateral_edge_risk": "none",
            "edge_recovery_authorized": False,
            "quality": None,
        }
        harness.bridge.consume_guidance(json.dumps(command), NOW)
        self.assertEqual(harness.bridge.last_reason, "ok")
        self.assertEqual(len(harness.transport.sent), 1)


# ---------------------------------------------------------------------------
# The matrix, recorded in one place
# ---------------------------------------------------------------------------


class MatrixRecordingTest(unittest.TestCase):
    def test_every_case_produced_an_observable_outcome(self):
        rows = matrix_rows()
        self.assertEqual(len(rows), 8)
        for row in rows:
            with self.subTest(case=row["case"], pre_state=row["pre_state"]):
                # Every row is a measurement: the chain always names *why* it
                # did what it did, whether or not a frame left.
                self.assertTrue(row["producer_validity_reason"])
                self.assertTrue(row["guidance_reason"])
                self.assertTrue(row["adapter_reason"])
                self.assertIn(row["outcome"], ("new_target", "retained_old_target", "no_frame"))
                self.assertGreaterEqual(row["frames"], 0)
                if row["frames"]:
                    self.assertIsNotNone(row["sequence"])
                    self.assertIsNotNone(row["target_rad_ned"])
                    self.assertIsNotNone(row["vehicle_heading_timestamp"])
                    self.assertEqual(row["sender_session_id"], SENDER_SESSION)
                    self.assertEqual(row["protocol_version"], 1)

    def test_the_matrix_reports_one_row_per_case_and_pre_state(self):
        keys = {(row["case"], row["pre_state"]) for row in matrix_rows()}
        self.assertEqual(len(keys), 8)

    def test_a_retained_row_is_never_reported_as_a_new_target(self):
        """The one row that sends on a retained target is labelled as such."""

        retained = [row for row in matrix_rows() if row["outcome"] == "retained_old_target"]
        self.assertEqual(
            [(row["case"], row["pre_state"]) for row in retained],
            [("high_edge_risk_unauthorised", "retainable_old_target")],
        )

    def test_the_recorded_matrix_is_printed_for_the_evidence(self):
        rows = matrix_rows()
        print("")
        print("quality / edge-risk boundary matrix (real chain, real adapter)")
        print("-" * 122)
        print("%-28s %-24s %-26s %-38s %-22s %s" % (
            "case", "pre_state", "producer_reason", "adapter_reason", "outcome", "frames",
        ))
        for row in rows:
            print("%-28s %-24s %-26s %-38s %-22s %d" % (
                row["case"], row["pre_state"], row["producer_validity_reason"],
                row["adapter_reason"], row["outcome"], row["frames"],
            ))
        print("-" * 122)


if __name__ == "__main__":
    unittest.main()

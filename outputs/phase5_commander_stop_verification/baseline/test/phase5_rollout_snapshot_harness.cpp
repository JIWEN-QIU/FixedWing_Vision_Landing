/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 ****************************************************************************/
//
// Snapshot harness for `runwaytakeoff::Phase5Rollout`, the arbiter that decides which of three
// existing things reaches the unchanged `FixedwingAttitudeControl` wheel controller after the
// vehicle is on the ground, and when PX4 may disarm.
//
// The harness drives the production arbiter through whole rollouts -- touchdown, evidence, loss,
// override, session change, stop -- and asserts what it hands back on each cycle. It deliberately
// tests the *sequence*, not single calls: almost every property here is about what happens on the
// cycle after something, and the failure modes this type exists to prevent (a cached heading that
// keeps actuating, a release that costs zero or two reset cycles, a disarm approved on speed samples
// that were never taken) are all invisible to a one-call test.
//
// Four properties are load-bearing and are checked as properties rather than as examples:
//
//   * **Pre-landed cycles are not the arbiter's.** `authoritative` must be false for every gate
//     failure and for every cycle before `landed`, so the stock landing publish is what reaches the
//     wheel, byte for byte. The harness asserts the wheel fields are the default-constructed ones,
//     so a caller that copies them unconditionally still cannot move the wheel.
//
//   * **A release is a state, held until the wheel controller is seen to read it.** Losing visual
//     authority has to clear the cached wheel heading, and the only field that does that is
//     `wheel_steering_neutral`. The topic is latest-value and the controller runs on a schedule of
//     its own, so one cycle carrying that field can pass unseen -- and the heading it was meant to
//     clear then survives the native NAN publish, which preserves a cached setpoint rather than
//     clearing it. The harness therefore runs a modelled controller and counts over long runs:
//     a release that re-arms every cycle (holding the wheel neutral forever), one that ends before
//     the controller has read it (leaving a stale heading actuating), and one that is never issued
//     at all all fail.
//
//   * **A latch belongs to its session.** A heading latched by one armed session must never actuate
//     in the next one, which means the reset is *owed* rather than cancelled when the session
//     boundary falls on a cycle the arbiter cannot publish a release on.
//
//   * **An unverified stop is not a stop.** The disarm approval is a dwell on continuously valid
//     settled speed; every way of losing validity restarts it. The harness reproduces the paused-
//     dwell case explicitly (a sample goes stale just before the bound) because a policy that merely
//     stops the clock passes every other test here.

#include "Phase5Rollout.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <initializer_list>

using namespace runwaytakeoff;

namespace
{

constexpr uint64_t kCycleUs = 20'000;      // the mode manager's nominal cycle
// How far the wheel controller's heartbeat trails the cycle it lands in. Small -- its own `Run()` is
// shorter than the arbiter's cycle -- but not zero: a heartbeat stamped at the same instant as a
// publish could not be told apart from one that predates it, and the arbiter's whole rule is that it
// counts only heartbeats strictly newer than the reset.
constexpr uint64_t kConsumerLagUs = 5'000;
constexpr uint64_t kSecondUs = 1'000'000;
constexpr uint64_t kSessionKey = 7;
constexpr uint64_t kOtherSessionKey = 8;
constexpr float kHeadingA_rad = 0.35f;
constexpr float kHeadingB_rad = -1.20f;
constexpr float kHeadingC_rad = 2.75f;

int g_checks = 0;
int g_failures = 0;

struct RecordedValue {
	const char *name;
	double value;
};

constexpr int kMaxRecordedValues = 32;
RecordedValue g_values[kMaxRecordedValues]{};
int g_value_count = 0;

void recordValue(const char *name, double value)
{
	if (g_value_count < kMaxRecordedValues) {
		g_values[g_value_count++] = {name, value};
	}
}

void report(const char *name, bool passed, const char *detail)
{
	g_checks++;

	if (passed) {
		std::printf("CHECK %s PASS%s%s\n", name, detail != nullptr ? " " : "", detail != nullptr ? detail : "");

	} else {
		g_failures++;
		std::printf("CHECK %s FAIL %s\n", name, detail != nullptr ? detail : "");
	}

	std::fflush(stdout);
}

// --- scenario construction -------------------------------------------------------------------

// A live, landed Phase 5 session with no evidence in it yet: the state the vehicle is in when the
// native rollout runs untroubled, which is the ordinary case and the one the policy must not alarm on.
Phase5Rollout::Inputs liveSession()
{
	Phase5Rollout::Inputs inputs{};
	inputs.enabled = true;
	inputs.armed = true;
	inputs.auto_enabled = true;
	inputs.landed = true;
	inputs.session_valid = true;
	inputs.session_matches = true;
	inputs.session_key = kSessionKey;
	inputs.speed_valid = true;
	inputs.ground_speed_m_s = 0.0f;
	inputs.stop_dwell_us = Phase5Rollout::kDefaultStopDwellUs;
	return inputs;
}

// A request that arrived this cycle and is fresh, valid, and bound to this session.
void acceptEvidence(Phase5Rollout::Inputs &inputs, float heading_rad_ned, uint64_t session_key = kSessionKey)
{
	inputs.evidence_received = true;
	inputs.evidence_fresh = true;
	inputs.evidence_valid = true;
	inputs.evidence_session_matches = true;
	inputs.evidence_heading_rad_ned = heading_rad_ned;
	inputs.session_key = session_key;
}

// A request that arrived this cycle and was refused: PX4 received it and declined to steer on it.
void refuseEvidence(Phase5Rollout::Inputs &inputs)
{
	inputs.evidence_received = true;
	inputs.evidence_fresh = false;
	inputs.evidence_valid = false;
	inputs.evidence_session_matches = false;
	inputs.evidence_heading_rad_ned = NAN;
}

// A request that arrived this cycle, is inside the lease it declared, and is nevertheless one PX4 did
// not validate. Freshness is a property of the clock and validity is a property of the rules: the two
// are separate inputs precisely so that a request which is current but unproven cannot be read as
// either silence or acceptance. This is the shape the mode manager produces whenever the evidence
// validity predicate is unavailable, so it is exercised rather than left to the type's defaults.
void unvalidatedEvidence(Phase5Rollout::Inputs &inputs)
{
	inputs.evidence_received = true;
	inputs.evidence_fresh = true;
	inputs.evidence_valid = false;
	inputs.evidence_session_matches = true;
	inputs.evidence_heading_rad_ned = kHeadingA_rad;
}

// The bridge went quiet: nothing arrived at all.
void silenceEvidence(Phase5Rollout::Inputs &inputs)
{
	inputs.evidence_received = false;
	inputs.evidence_fresh = false;
	inputs.evidence_valid = false;
	inputs.evidence_session_matches = false;
	inputs.evidence_heading_rad_ned = NAN;
}

// The wheel controller the arbiter is talking to, as far as this harness needs it: it runs on a
// schedule of its own and publishes its own heartbeat when it does. Modelling it is not decoration.
// A release is *held* until that heartbeat shows the controller read the neutral, so a scenario with
// no controller in it is a scenario in which a release never completes -- which is exactly the
// freedom the reviewed defect exploited, where a single neutral cycle passed without being read and
// the cached visual heading went on actuating.
struct Rig {
	Phase5Rollout::Inputs inputs{};
	Phase5Rollout::State state{};
	uint64_t now_us{1'000'000};

	// The controller's heartbeat, as its own clock reports it. While the controller is running it
	// lands inside every step -- its cycle is shorter than the arbiter's -- and the stamp it carries
	// trails the step by the part of the cycle its own `Run()` takes. While it is stopped the stamp
	// simply stops, which is what a controller that has been starved looks like from here.
	uint64_t heartbeat_us{0};
	bool consumer_running{true};

	Phase5Rollout::Verdict step(uint64_t advance_us = kCycleUs)
	{
		now_us += advance_us;

		if (consumer_running) {
			heartbeat_us = now_us - kConsumerLagUs;
		}

		inputs.wheel_consumer_heartbeat_us = heartbeat_us;
		return Phase5Rollout::evaluate(inputs, now_us, state);
	}
};

bool headingIsNaN(float heading_rad)
{
	return std::isnan(heading_rad);
}

// The wheel fields a non-authoritative cycle must leave at their default-constructed values, so that
// a caller which copies them regardless still publishes no wheel content.
bool wheelFieldsAreUntouched(const Phase5Rollout::Verdict &verdict)
{
	return !verdict.wheel_enabled && !verdict.wheel_neutral && headingIsNaN(verdict.wheel_heading_rad);
}

// One reset cycle and nothing else: enabled, neutral, no heading, and flagged as the reset.
bool isNeutralResetCycle(const Phase5Rollout::Verdict &verdict)
{
	return verdict.authoritative && verdict.owner == Phase5Rollout::OWNER_NEUTRAL_RESET
	       && verdict.wheel_enabled && verdict.wheel_neutral && headingIsNaN(verdict.wheel_heading_rad)
	       && verdict.neutral_reset_issued && !verdict.vision_authority;
}

// The native publish that follows a release: NAN heading, which is what captures the current yaw.
bool isNativeNaNpublish(const Phase5Rollout::Verdict &verdict)
{
	return verdict.authoritative && verdict.owner == Phase5Rollout::OWNER_NATIVE
	       && verdict.wheel_enabled && !verdict.wheel_neutral && headingIsNaN(verdict.wheel_heading_rad)
	       && !verdict.neutral_reset_issued && !verdict.vision_authority;
}

// Run the cycles a release is held for and return the first cycle that is not one of them. The hold
// is part of the release rather than a delay around it -- what ends it is the controller being seen
// to read the neutral -- so a scenario that wants the cycle after a release has to run it.
Phase5Rollout::Verdict stepPastTheHold(Rig &rig, int limit = 16)
{
	for (int i = 0; i < limit; ++i) {
		const Phase5Rollout::Verdict verdict = rig.step();

		if (!verdict.reset_pending) {
			return verdict;
		}
	}

	// The hold outlived the limit: no heartbeat ended it. Returning a still-pending cycle lets the
	// scenario's own check fail on the predicate it is about instead of hiding the cause here.
	return rig.step(0);
}

// The cycles a release is held for, counted the way the arbiter publishes them: every one carries
// the neutral, and none of them is a second release. That last part is what keeps `reset_cycles` a
// count of releases rather than of cycles, so it is counted here rather than asserted separately.
struct HoldShape {
	uint32_t cycles{0};
	uint32_t extra_releases{0};
	bool all_neutral{true};
	bool all_enabled{true};
};

HoldShape runHold(Rig &rig, int limit = 16)
{
	HoldShape shape{};

	for (int i = 0; i < limit; ++i) {
		const Phase5Rollout::Verdict verdict = rig.step();

		if (!verdict.reset_pending) {
			// The cycle the hold ended on is the one that follows it; it is not a cycle of the hold
			// and nothing about it belongs in the count.
			return shape;
		}

		shape.cycles++;
		shape.extra_releases += verdict.neutral_reset_issued ? 1 : 0;
		shape.all_neutral = shape.all_neutral && verdict.wheel_neutral && headingIsNaN(verdict.wheel_heading_rad)
				    && verdict.owner == Phase5Rollout::OWNER_NEUTRAL_RESET && !verdict.vision_authority;
		shape.all_enabled = shape.all_enabled && verdict.wheel_enabled;
	}

	return shape;
}

// --- pre-landed ownership --------------------------------------------------------------------

void checkPreLandedOwnership()
{
	{
		Phase5Rollout::Inputs inputs{};
		inputs.enabled = false;
		Rig rig{};
		rig.inputs = inputs;
		const Phase5Rollout::Verdict verdict = rig.step();
		report("rollout_is_inert_while_the_feature_is_off",
		       !verdict.session_active && !verdict.authoritative
		       && verdict.owner == Phase5Rollout::OWNER_NATIVE
		       && verdict.reason == Phase5Rollout::REASON_DISABLED
		       && !verdict.alarm && !verdict.defer_disarm,
		       "a disabled Phase 5 rollout must not touch the stock landing path at all");
	}

	{
		// The whole session is live -- armed, auto, attested -- and the vehicle is still flying. This
		// is the window the overlay requires native PX4 to own the wheel in.
		Rig rig{};
		rig.inputs = liveSession();
		rig.inputs.landed = false;
		acceptEvidence(rig.inputs, kHeadingA_rad);

		bool authoritative_ever = false;
		bool wheel_touched = false;
		bool alarm_ever = false;

		for (int i = 0; i < 50; ++i) {
			const Phase5Rollout::Verdict verdict = rig.step();
			authoritative_ever = authoritative_ever || verdict.authoritative;
			wheel_touched = wheel_touched || !wheelFieldsAreUntouched(verdict);
			alarm_ever = alarm_ever || verdict.alarm;
		}

		report("rollout_is_never_authoritative_before_landed", !authoritative_ever,
		       "50 pre-landed cycles with live evidence must all defer to native PX4");
		report("pre_landed_cycles_publish_no_wheel_content", !wheel_touched,
		       "a caller copying the verdict unconditionally would still publish the stock fields");
		report("pre_landed_evidence_does_not_alarm", !alarm_ever,
		       "evidence arriving before touchdown is not a loss of evidence");
	}

	{
		// The scope of the Commander deferral is the session, and the session is live before touchdown
		// even though the wheel is not the arbiter's yet. Collapsing the two questions into one flag
		// would either defer a disarm that nothing is watching or hand the wheel over early.
		Rig rig{};
		rig.inputs = liveSession();
		rig.inputs.landed = false;
		const Phase5Rollout::Verdict verdict = rig.step();
		report("session_liveness_survives_the_pre_landed_window",
		       verdict.session_active && !verdict.authoritative,
		       "the disarm-deferral scope is the session, not the wheel ownership");
	}

	{
		// Each gate failure has to be nameable on its own, because the operator-facing reason is the
		// only thing that distinguishes "not armed yet" from "the session record is wrong".
		uint8_t reasons[6] = {0};
		int count = 0;

		{
			Phase5Rollout::Inputs base = liveSession();
			base.enabled = false;
			Phase5Rollout::State state{};
			reasons[count++] = Phase5Rollout::evaluate(base, 1'000'000, state).reason;
		}
		{
			Phase5Rollout::Inputs base = liveSession();
			base.armed = false;
			Phase5Rollout::State state{};
			reasons[count++] = Phase5Rollout::evaluate(base, 1'000'000, state).reason;
		}
		{
			Phase5Rollout::Inputs base = liveSession();
			base.auto_enabled = false;
			Phase5Rollout::State state{};
			reasons[count++] = Phase5Rollout::evaluate(base, 1'000'000, state).reason;
		}
		{
			Phase5Rollout::Inputs base = liveSession();
			base.session_valid = false;
			Phase5Rollout::State state{};
			reasons[count++] = Phase5Rollout::evaluate(base, 1'000'000, state).reason;
		}
		{
			Phase5Rollout::Inputs base = liveSession();
			base.session_matches = false;
			Phase5Rollout::State state{};
			reasons[count++] = Phase5Rollout::evaluate(base, 1'000'000, state).reason;
		}
		{
			Phase5Rollout::Inputs base = liveSession();
			base.landed = false;
			Phase5Rollout::State state{};
			reasons[count++] = Phase5Rollout::evaluate(base, 1'000'000, state).reason;
		}

		bool distinct = true;

		for (int i = 0; i < count && distinct; ++i) {
			for (int j = i + 1; j < count; ++j) {
				if (reasons[i] == reasons[j]) {
					distinct = false;
				}
			}
		}

		report("every_session_gate_failure_is_named_separately", distinct && count == 6,
		       "six distinct release reasons are what make the status readable");
	}
}

// --- native rollout, the ordinary case ---------------------------------------------------------

void checkNativeRolloutWithoutEvidence()
{
	Rig rig{};
	rig.inputs = liveSession();

	bool native_every_cycle = true;
	bool nan_every_cycle = true;
	bool alarm_ever = false;
	uint32_t resets = 0;

	for (int i = 0; i < 100; ++i) {
		const Phase5Rollout::Verdict verdict = rig.step();
		native_every_cycle = native_every_cycle && verdict.owner == Phase5Rollout::OWNER_NATIVE;
		nan_every_cycle = nan_every_cycle && isNativeNaNpublish(verdict);
		alarm_ever = alarm_ever || verdict.alarm;
		resets += verdict.neutral_reset_issued ? 1 : 0;
	}

	report("native_rollout_is_the_owner_without_evidence", native_every_cycle,
	       "a post-landing rollout with no evidence is native territory, not a failure");
	report("native_rollout_publishes_a_nan_heading_that_captures_the_current_yaw", nan_every_cycle,
	       "NAN is the field that makes the wheel controller hold the current yaw");
	report("a_rollout_that_never_had_evidence_does_not_alarm", !alarm_ever,
	       "alarming here would make the alarm meaningless for the case that matters");
	report("native_rollout_does_not_issue_a_reset_cycle", resets == 0,
	       "with nothing latched there is nothing to clear");
	report("the_awaiting_evidence_reason_is_reported",
	       rig.state.last_reason == Phase5Rollout::REASON_AWAITING_EVIDENCE,
	       "the operator can tell 'nothing has arrived' from 'something was refused'");

	recordValue("cycles_without_evidence", 100);
}

// --- the visual handoff ------------------------------------------------------------------------

void checkVisualHandoff()
{
	Rig rig{};
	rig.inputs = liveSession();

	for (int i = 0; i < 10; ++i) {
		rig.step();
	}

	acceptEvidence(rig.inputs, kHeadingA_rad);
	const Phase5Rollout::Verdict verdict = rig.step();

	report("fresh_valid_evidence_takes_the_wheel",
	       verdict.authoritative && verdict.owner == Phase5Rollout::OWNER_VISION
	       && verdict.wheel_enabled && !verdict.wheel_neutral
	       && verdict.reason == Phase5Rollout::REASON_VISION_ACTIVE,
	       "fresh valid post-landed evidence must reach the wheel through one owner");
	report("the_evidence_heading_reaches_the_wheel_controller_unchanged",
	       verdict.wheel_heading_rad == kHeadingA_rad && verdict.vision_authority,
	       "the arbiter is not a second steering law and must not transform the heading");

	// The stream keeps arriving: the heading must follow it, not stay where it started.
	bool tracked = true;

	for (const float heading : {kHeadingB_rad, kHeadingC_rad, kHeadingA_rad}) {
		acceptEvidence(rig.inputs, heading);
		const Phase5Rollout::Verdict tracked_verdict = rig.step();
		tracked = tracked && tracked_verdict.owner == Phase5Rollout::OWNER_VISION
			  && tracked_verdict.wheel_heading_rad == heading;
	}

	report("the_wheel_tracks_the_live_evidence", tracked,
	       "a latched first heading that stops following the stream is the cached-heading bug");

	recordValue("vision_cycles_tracked", 3);
}

// --- losing the evidence -----------------------------------------------------------------------

void checkEvidenceRefusals()
{
	// Expiry: the bridge went quiet and the lease the request declared ran out.
	{
		Rig rig{};
		rig.inputs = liveSession();
		acceptEvidence(rig.inputs, kHeadingA_rad);
		rig.step();

		silenceEvidence(rig.inputs);
		const Phase5Rollout::Verdict release = rig.step();

		report("expired_evidence_costs_exactly_one_reset_cycle",
		       isNeutralResetCycle(release)
		       && release.alarm && release.reason == Phase5Rollout::REASON_EVIDENCE_EXPIRED,
		       "NAN alone preserves the cache; only the neutral field clears it");
		report("the_release_is_held_until_the_controller_reads_it",
		       release.reset_pending && !isNativeNaNpublish(release),
		       "a release that stops at one cycle is the one the controller can skip");
		report("the_cycle_after_the_reset_is_a_native_nan_publish",
		       isNativeNaNpublish(stepPastTheHold(rig)),
		       "the native NAN is the first cycle after the hold, never a cycle of it");

		uint32_t extra_resets = 0;
		bool alarm_persisted = true;

		for (int i = 0; i < 100; ++i) {
			const Phase5Rollout::Verdict verdict = rig.step();
			extra_resets += verdict.neutral_reset_issued ? 1 : 0;
			alarm_persisted = alarm_persisted && verdict.alarm;
		}

		report("a_long_silence_does_not_spend_a_second_reset", extra_resets == 0,
		       "re-arming the reset every cycle would hold the wheel neutral forever");
		report("the_alarm_persists_while_the_loss_lasts", alarm_persisted,
		       "the loss lasts until evidence returns, not for one cycle");
		recordValue("reset_cycles_on_expiry", static_cast<double>(rig.state.reset_cycles));
	}

	// Refusal: a request arrived and PX4 declined to steer on it. This is a different operator story
	// from silence, and the reason has to say so.
	{
		Rig rig{};
		rig.inputs = liveSession();
		acceptEvidence(rig.inputs, kHeadingA_rad);
		rig.step();

		refuseEvidence(rig.inputs);
		const Phase5Rollout::Verdict release = rig.step();
		report("a_refused_request_is_not_a_silent_expiry",
		       isNeutralResetCycle(release)
		       && release.reason == Phase5Rollout::REASON_EVIDENCE_INVALID
		       && Phase5Rollout::reasonToken(release.reason)
		       != Phase5Rollout::reasonToken(Phase5Rollout::REASON_EVIDENCE_EXPIRED),
		       "a bridge that is sending and being refused must not read as one that went quiet");
	}

	// Recovery clears it.
	{
		Rig rig{};
		rig.inputs = liveSession();
		acceptEvidence(rig.inputs, kHeadingA_rad);
		rig.step();
		silenceEvidence(rig.inputs);
		rig.step();
		stepPastTheHold(rig);
		acceptEvidence(rig.inputs, kHeadingB_rad);
		const Phase5Rollout::Verdict verdict = rig.step();
		report("the_alarm_clears_when_vision_returns", !verdict.alarm && verdict.vision_authority,
		       "an alarm that outlives its cause trains the operator to ignore it");
	}

	// The heading interval is the Phase 3 rule, applied to the same number.
	{
		const float boundaries[] = {
			-Phase5Rollout::kHeadingLimit_rad,
			Phase5Rollout::kHeadingLimit_rad,
			NAN,
			Phase5Rollout::kHeadingLimit_rad + 0.001f,
		};
		const bool expected[] = {false, true, false, false};
		bool matches = true;

		for (int i = 0; i < 4; ++i) {
			Rig rig{};
			rig.inputs = liveSession();
			acceptEvidence(rig.inputs, boundaries[i]);
			const Phase5Rollout::Verdict verdict = rig.step();
			matches = matches && (verdict.owner == Phase5Rollout::OWNER_VISION) == expected[i];
		}

		report("the_heading_interval_matches_the_phase3_validity_rule", matches,
		       "(-pi, +pi] is what the Phase 3 wire-validity rule accepts; NAN and 2pi are refused");
	}
}

// --- fresh is not the same as validated ---------------------------------------------------------

// The rollout's authority is defined on *validated* evidence, and the plan's recovery limb requires a
// fresh *valid* request before visual steering resumes. `evidence_fresh` and `evidence_valid` are
// separate inputs so that a request which is current but unproven -- the exact shape the mode manager
// produces while the evidence validity predicate is unavailable -- is neither silence (which the
// operator reads as "the bridge went quiet") nor acceptance (which would steer on unvalidated
// evidence). The arbiter must refuse it on every route: taking the wheel, re-taking it after a
// release, and renewing the latch.
void checkEvidenceValidation()
{
	// A request that has not aged out but has not been validated must not take the wheel.
	{
		Rig rig{};
		rig.inputs = liveSession();
		unvalidatedEvidence(rig.inputs);
		const Phase5Rollout::Verdict verdict = rig.step();
		report("fresh_but_unvalidated_evidence_never_takes_the_wheel",
		       verdict.owner == Phase5Rollout::OWNER_NATIVE && !verdict.vision_authority
		       && !verdict.wheel_neutral && headingIsNaN(verdict.wheel_heading_rad)
		       && !rig.state.latched_vision,
		       "a request inside its lease is not the same thing as a request PX4 accepted");
	}

	// The same request, with a valid flag but bound to a session this rollout is not flying.
	{
		Rig rig{};
		rig.inputs = liveSession();
		acceptEvidence(rig.inputs, kHeadingA_rad);
		rig.inputs.evidence_session_matches = false;
		const Phase5Rollout::Verdict verdict = rig.step();
		report("fresh_evidence_from_another_session_never_takes_the_wheel",
		       verdict.owner == Phase5Rollout::OWNER_NATIVE && !verdict.vision_authority
		       && !verdict.wheel_neutral && headingIsNaN(verdict.wheel_heading_rad)
		       && !rig.state.latched_vision,
		       "validity without the session binding is a heading from a flight that is not this one");
	}

	// A stream of such requests must not renew a latch, and must not cost more than the one reset the
	// release already spent: otherwise a permanently unvalidated bridge would hold the wheel neutral.
	{
		Rig rig{};
		rig.inputs = liveSession();
		acceptEvidence(rig.inputs, kHeadingA_rad);
		rig.step();

		unvalidatedEvidence(rig.inputs);
		const Phase5Rollout::Verdict release = rig.step();

		report("unvalidated_evidence_releases_the_cached_heading",
		       isNeutralResetCycle(release) && release.alarm
		       && release.reason == Phase5Rollout::REASON_EVIDENCE_INVALID,
		       "a heading that can no longer be justified must still cost its reset cycle");

		uint32_t extra_resets = 0;
		bool re_took_the_wheel = false;

		for (int i = 0; i < 100; ++i) {
			const Phase5Rollout::Verdict verdict = rig.step();
			extra_resets += verdict.neutral_reset_issued ? 1 : 0;
			re_took_the_wheel = re_took_the_wheel || verdict.vision_authority;
		}

		report("a_permanent_unvalidated_stream_costs_one_reset_in_total",
		       extra_resets == 0 && !re_took_the_wheel,
		       "re-arming the reset every cycle would hold the wheel neutral for the whole rollout");
		recordValue("reset_cycles_on_unvalidated_stream",
			    static_cast<double>(rig.state.reset_cycles));
	}

	// Recovery. After a release, only a request that is both fresh and validated may resume visual
	// steering -- the plan's recovery limb, stated as a sequence rather than as one call.
	{
		Rig rig{};
		rig.inputs = liveSession();
		acceptEvidence(rig.inputs, kHeadingA_rad);
		rig.step();
		silenceEvidence(rig.inputs);
		rig.step();
		stepPastTheHold(rig);

		unvalidatedEvidence(rig.inputs);
		const Phase5Rollout::Verdict refused = rig.step();

		acceptEvidence(rig.inputs, kHeadingB_rad);
		const Phase5Rollout::Verdict recovered = rig.step();

		report("recovery_requires_a_validated_request_and_not_merely_a_fresh_one",
		       !refused.vision_authority && refused.owner == Phase5Rollout::OWNER_NATIVE
		       && recovered.owner == Phase5Rollout::OWNER_VISION && recovered.vision_authority
		       && recovered.wheel_heading_rad == kHeadingB_rad && !recovered.alarm,
		       "resuming on a fresh-but-unvalidated request is the blocked predicate shipping as a "
		       "silent visual handoff");
	}
}

// --- what the wheel controller does with the release ---------------------------------------------
//
// The reviewed defect lived here and nowhere else. The arbiter published one cycle carrying
// `wheel_steering_neutral`, and the attitude controller -- which reads a latest-value topic on a
// schedule of its own -- could cross that cycle without reading it. The cached visual heading then
// went on actuating, and the native NAN publish that followed preserved it, because NAN is defined
// to preserve a cached setpoint rather than clear it. Every scenario above drives a controller that
// keeps up; the ones below drive one that does not.

void checkConsumerConsumption()
{
	// The reproduction, as a sequence: the controller does not run at all between the release and the
	// cycle that would hand the wheel back. The wheel must not be handed back.
	{
		Rig rig{};
		rig.inputs = liveSession();
		acceptEvidence(rig.inputs, kHeadingA_rad);
		rig.step();

		silenceEvidence(rig.inputs);
		const Phase5Rollout::Verdict release = rig.step();

		// The controller stops the instant the release is published, which is the worst case for the
		// defect and the best case for the stale heading it leaves behind.
		rig.consumer_running = false;

		bool wheel_taken_back = false;
		bool ever_native_nan = false;
		bool ever_not_neutral = false;

		// Half the bound, and the reason the loop is no longer unbounded is the bound itself: a
		// release the controller never reads used to hold the wheel neutral for as long as the
		// controller stayed away, which is unbounded sending on evidence that is not converging. The
		// rule now caps an obligation at `kMaxNeutralFrames` actual neutral frames, so "the wheel is
		// never handed back" is a statement about the bound and is checked inside it here. What
		// happens at the bound is its own scenario, below -- it is a different outcome, not more of
		// this one.
		for (uint32_t i = 0; i < Phase5Rollout::kMaxNeutralFrames / 2; ++i) {
			const Phase5Rollout::Verdict verdict = rig.step();
			wheel_taken_back = wheel_taken_back || !verdict.reset_pending;
			ever_native_nan = ever_native_nan || isNativeNaNpublish(verdict);
			ever_not_neutral = ever_not_neutral || !verdict.wheel_neutral;
		}

		report("a_release_the_controller_never_reads_is_never_handed_back",
		       isNeutralResetCycle(release) && !wheel_taken_back,
		       "the reviewed defect: a skipped neutral cycle leaving the cached heading actuating");
		report("a_skipped_reset_never_becomes_a_native_nan_cycle",
		       !ever_native_nan && !ever_not_neutral,
		       "NAN preserves a cached setpoint, so the cycle that captures the yaw is the one that leaks it");
		report("a_controller_that_stopped_costs_one_release_and_no_more",
		       rig.state.reset_cycles == 1,
		       "re-arming the reset would hold the wheel neutral forever instead of until it is read");

		// And when the controller comes back, it reads the neutral -- which is what the hold kept on
		// the topic -- and only then is the wheel handed back.
		rig.consumer_running = true;
		const Phase5Rollout::Verdict after = stepPastTheHold(rig);
		report("the_hold_ends_when_the_controller_runs_again",
		       isNativeNaNpublish(after) && rig.state.reset_cycles == 1,
		       "the wheel is released by the consumer reading the reset, not by a count of cycles");
	}

	// How many reads it takes, stated as a measurement rather than as a claim. One is not enough: a
	// heartbeat published after the reset is not a *read* after it, because the controller may have
	// read the previous content and published the heartbeat afterwards. Two is the point at which the
	// second read necessarily began after the first was published, and the first after the reset.
	{
		Rig rig{};
		rig.inputs = liveSession();
		acceptEvidence(rig.inputs, kHeadingA_rad);
		rig.step();
		silenceEvidence(rig.inputs);
		rig.step();

		const HoldShape shape = runHold(rig);
		// One more than the hold: the release cycle itself carries the neutral too, and it is the one
		// the hold begins on. That total is the number of reads the rule asks for, which is the point
		// of measuring it here rather than restating the constant.
		const uint32_t neutral_cycles = shape.cycles + 1;

		report("the_wheel_carries_the_neutral_for_exactly_the_reads_it_needs",
		       neutral_cycles == Phase5Rollout::kResetAcksNeeded && shape.all_neutral && shape.all_enabled,
		       "one read cannot be told from a read of the previous content; more than two is a delay");
		report("every_cycle_of_the_hold_carries_the_neutral_again",
		       shape.all_neutral && shape.all_enabled && shape.extra_releases == 0
		       && rig.state.reset_cycles == 1,
		       "a hold that stopped publishing the neutral would let the topic be read without the clear");
		recordValue("neutral_cycles_per_release", static_cast<double>(neutral_cycles));
	}

	// A heartbeat that predates the reset proves nothing about it. This is the shape of a controller
	// that ran before the release and then stopped: on every cycle the arbiter sees the same stamp,
	// and the hold has to survive it however long it lasts.
	{
		Rig rig{};
		rig.inputs = liveSession();
		acceptEvidence(rig.inputs, kHeadingA_rad);
		rig.step();

		// The controller's last run, before the release is published. Everything below happens with it
		// stopped, so the arbiter goes on seeing this one stamp.
		rig.consumer_running = false;
		const uint64_t stale = rig.heartbeat_us;
		silenceEvidence(rig.inputs);
		rig.step();

		bool held = true;

		// Up to the bound and not past it: the release published on the line above is the first of the
		// frames the obligation is allowed to cost, so the hold may still be running when it is spent.
		for (uint32_t i = 1; i < Phase5Rollout::kMaxNeutralFrames; ++i) {
			const Phase5Rollout::Verdict verdict = rig.step();
			held = held && verdict.reset_pending && verdict.wheel_neutral;
		}

		report("a_heartbeat_from_before_the_release_does_not_end_the_hold",
		       held && stale < rig.state.reset_started_us,
		       "the controller has to read the reset, not merely to have run at some point");
	}

	// The bound, as its own scenario rather than as more of the one above. A release the controller
	// never reads used to be held for as long as the controller stayed away; it is now allowed
	// `kMaxNeutralFrames` actual neutral frames, and when they are spent with the cache still
	// unproven the arbiter stops sending and latches the fault. Continuing would be sending on
	// evidence that has already failed, and handing the wheel silently back would be a claim about
	// the controller's cache that it cannot make -- so neither happens, and the operator is told.
	{
		Rig rig{};
		rig.inputs = liveSession();
		acceptEvidence(rig.inputs, kHeadingA_rad);
		rig.step();

		// The controller stops before the release and never runs again, which is the shape that costs
		// the whole bound without ever producing a proof.
		rig.consumer_running = false;
		silenceEvidence(rig.inputs);
		const Phase5Rollout::Verdict release = rig.step();

		uint32_t neutral_frames = isNeutralResetCycle(release) ? 1u : 0u;

		for (uint32_t i = 1; i < Phase5Rollout::kMaxNeutralFrames && !rig.state.cleanup_fault; ++i) {
			const Phase5Rollout::Verdict verdict = rig.step();
			neutral_frames += (verdict.reset_pending && verdict.wheel_neutral) ? 1u : 0u;
		}

		const Phase5Rollout::Verdict faulted = rig.step();

		report("the_bound_stops_a_release_the_controller_never_reads",
		       neutral_frames == Phase5Rollout::kMaxNeutralFrames && rig.state.cleanup_fault
		       && faulted.cleanup_fault && faulted.cache_unconfirmed && !faulted.cleanup_suspended
		       && !faulted.reset_pending
		       && faulted.neutral_frames_sent == Phase5Rollout::kMaxNeutralFrames
		       && faulted.reason == Phase5Rollout::REASON_CACHE_UNCONFIRMED,
		       "the bound is the whole point of it: at the cap the sending stops and the fault is "
		       "latched rather than the release being held open or quietly dropped");
		recordValue("neutral_frames_at_the_bound", static_cast<double>(neutral_frames));

		// The fault is a refusal, not a release. Fresh valid evidence arrives and is not admitted: the
		// controller may still be holding the heading the arbiter could not talk it out of, and
		// putting a second one on top of it is the failure the whole cleanup exists to prevent.
		acceptEvidence(rig.inputs, kHeadingB_rad);
		bool ever_released_or_steered = false;
		bool ever_vision = false;

		for (int i = 0; i < 50; ++i) {
			const Phase5Rollout::Verdict verdict = rig.step();
			ever_released_or_steered = ever_released_or_steered
						   || verdict.owner == Phase5Rollout::OWNER_NEUTRAL_RESET
						   || verdict.vision_authority;
			ever_vision = ever_vision || verdict.vision_authority;
		}

		report("a_faulted_cleanup_refuses_new_visual_authority",
		       !ever_released_or_steered && !ever_vision && rig.state.cleanup_fault,
		       "a cached heading that could not be cleared is not a licence to write another one");
	}

	// The delayed controller: it runs, but at a rate that lets cycles of the arbiter go by between its
	// own. Those cycles are what the defect needed, and the hold is what makes them harmless.
	{
		Rig rig{};
		rig.inputs = liveSession();
		acceptEvidence(rig.inputs, kHeadingA_rad);
		rig.step();
		silenceEvidence(rig.inputs);
		rig.step();

		// Five arbiter cycles pass between two runs of the controller, and it has already run once
		// before the release, so its next run is not a read of it either.
		rig.consumer_running = false;
		uint32_t hold_cycles = 0;
		bool neutral_throughout = true;

		for (int i = 0; i < 5; ++i) {
			const Phase5Rollout::Verdict verdict = rig.step();
			hold_cycles += verdict.reset_pending ? 1 : 0;
			neutral_throughout = neutral_throughout && verdict.wheel_neutral && !verdict.vision_authority;
		}

		rig.consumer_running = true;
		const Phase5Rollout::Verdict resumed = stepPastTheHold(rig);

		report("a_slow_controller_is_held_for_and_never_steered_past",
		       hold_cycles == 5 && neutral_throughout && isNativeNaNpublish(resumed),
		       "the release waits for the controller; it does not assume the controller keeps up");
	}

	// Fresh evidence arriving during the hold does not shorten it. The reset clears the integrator as
	// well as the cached heading, and a finite heading replaces only the cache.
	{
		Rig rig{};
		rig.inputs = liveSession();
		acceptEvidence(rig.inputs, kHeadingA_rad);
		rig.step();
		silenceEvidence(rig.inputs);
		rig.step();

		rig.consumer_running = false;
		acceptEvidence(rig.inputs, kHeadingC_rad);
		bool vision_during_hold = false;
		bool neutral_during_hold = true;

		for (int i = 0; i < 10; ++i) {
			const Phase5Rollout::Verdict verdict = rig.step();
			vision_during_hold = vision_during_hold || verdict.vision_authority;
			neutral_during_hold = neutral_during_hold && verdict.wheel_neutral;
		}

		rig.consumer_running = true;
		const Phase5Rollout::Verdict after = stepPastTheHold(rig);

		report("fresh_evidence_cannot_shorten_the_hold",
		       !vision_during_hold && neutral_during_hold
		       && after.owner == Phase5Rollout::OWNER_VISION
		       && after.wheel_heading_rad == kHeadingC_rad
		       && rig.state.reset_cycles == 1,
		       "the evidence takes the wheel the cycle after the hold, and not one cycle sooner");
	}

	// The session boundary in the middle of a hold. The new session cannot finish the old one's hold
	// -- what ends it is the consumer, which outlives both -- so the obligation has to survive the
	// boundary rather than be dropped with the state that was holding it.
	{
		Rig rig{};
		rig.inputs = liveSession();
		acceptEvidence(rig.inputs, kHeadingA_rad);
		rig.step();
		silenceEvidence(rig.inputs);
		rig.step();

		// The hold is running and the controller has not read it. Now the flight ends.
		rig.consumer_running = false;
		rig.step();
		rig.inputs.session_key = kOtherSessionKey;
		rig.consumer_running = true;
		acceptEvidence(rig.inputs, kHeadingB_rad, kOtherSessionKey);
		const Phase5Rollout::Verdict owed = rig.step();

		report("a_hold_that_outlives_its_session_is_owed_to_the_next_one",
		       isNeutralResetCycle(owed) && owed.reason == Phase5Rollout::REASON_CLEANUP_OWED
		       && rig.state.reset_cycles == 1,
		       "dropping a hold at the session boundary strands the cached heading it was holding out");

		const Phase5Rollout::Verdict next = stepPastTheHold(rig);
		report("the_new_session_steers_once_the_old_hold_is_read",
		       next.owner == Phase5Rollout::OWNER_VISION && next.wheel_heading_rad == kHeadingB_rad
		       && rig.state.reset_cycles == 1,
		       "the new session owes one release, and its evidence takes the wheel after that one");
	}
}

// --- the operator takes the yaw axis -----------------------------------------------------------

void checkManualOverride()
{
	Rig rig{};
	rig.inputs = liveSession();
	acceptEvidence(rig.inputs, kHeadingA_rad);
	rig.step();

	rig.inputs.manual_override = true;
	const Phase5Rollout::Verdict release = rig.step();

	report("manual_override_releases_the_cached_heading",
	       isNeutralResetCycle(release) && release.alarm
	       && release.reason == Phase5Rollout::REASON_MANUAL_OVERRIDE,
	       "an override that leaves a visual heading cached is not an override");
	report("the_rollout_is_still_arbitrated_under_override",
	       release.session_active && release.authoritative && rig.step().session_active,
	       "overriding the yaw axis is not an exit from the landing session");
	report("the_override_outranks_the_evidence_reason", release.reason == Phase5Rollout::REASON_MANUAL_OVERRIDE,
	       "the reason names the decision the operator made, not the evidence they interrupted");

	// Evidence keeps arriving while the stick is held. It must not re-take the wheel. The hold runs
	// first: while it lasts the wheel is the reset's, and what this scenario is about starts after it.
	stepPastTheHold(rig);
	acceptEvidence(rig.inputs, kHeadingB_rad);
	uint32_t resets = 0;
	bool held = true;

	for (int i = 0; i < 50; ++i) {
		const Phase5Rollout::Verdict verdict = rig.step();
		held = held && verdict.owner == Phase5Rollout::OWNER_NATIVE && !verdict.vision_authority;
		resets += verdict.neutral_reset_issued ? 1 : 0;
	}

	report("evidence_arriving_under_override_does_not_re_take_the_wheel", held,
	       "the heading is still fresh; the operator's decision is what stops it actuating");
	report("holding_the_override_does_not_repeat_the_reset", resets == 0,
	       "the reset is owed once per release, not once per cycle");

	// Released: the next fresh request is the recovery, and it costs no reset.
	rig.inputs.manual_override = false;
	const Phase5Rollout::Verdict recovery = rig.step();
	report("releasing_the_override_restores_vision_without_a_second_reset",
	       recovery.owner == Phase5Rollout::OWNER_VISION && !recovery.neutral_reset_issued
	       && recovery.wheel_heading_rad == kHeadingB_rad,
	       "a fresh finite heading replaces the cache outright; the reset is for the empty case");
}

// --- the session boundary ----------------------------------------------------------------------

void checkSessionReset()
{
	Rig rig{};
	rig.inputs = liveSession();
	acceptEvidence(rig.inputs, kHeadingA_rad);
	rig.step();

	// The next flight. The latch belonged to the previous armed session and the heading it wrote is
	// still sitting in the wheel controller.
	rig.inputs.session_key = kOtherSessionKey;
	silenceEvidence(rig.inputs);
	const Phase5Rollout::Verdict first = rig.step();

	report("a_session_change_does_not_transfer_the_latch",
	       first.owner != Phase5Rollout::OWNER_VISION && !first.vision_authority,
	       "a heading latched by one flight must never actuate in the next");
	report("a_session_change_owes_and_spends_one_reset", isNeutralResetCycle(first),
	       "clearing the latch is not enough: the cached heading it wrote has to be cleared too");
	report("a_heading_from_the_previous_session_never_actuates",
	       isNativeNaNpublish(stepPastTheHold(rig)) && rig.state.latched_vision == false,
	       "the cycle after the owed reset is native NAN, so nothing from the old session survives");

	// A bounce off the ground, with no session boundary anywhere near it: the wheel went visual, the
	// nose came up, and the bridge went quiet while it was up. This is the case that makes the
	// obligation *carried* rather than merely set: nothing can be published pre-landed, so if the
	// latch is simply dropped on the way up, the vehicle lands with the previous heading still cached
	// and the native NAN publish preserves it.
	{
		Rig bounce{};
		bounce.inputs = liveSession();
		acceptEvidence(bounce.inputs, kHeadingA_rad);
		bounce.step();

		bounce.inputs.landed = false;
		silenceEvidence(bounce.inputs);

		uint32_t pre_landed_resets = 0;
		bool pre_landed_wheel = false;

		for (int i = 0; i < 20; ++i) {
			const Phase5Rollout::Verdict verdict = bounce.step();
			pre_landed_resets += verdict.neutral_reset_issued ? 1 : 0;
			pre_landed_wheel = pre_landed_wheel || verdict.authoritative;
		}

		bounce.inputs.landed = true;
		const Phase5Rollout::Verdict after = bounce.step();

		report("a_landed_bounce_does_not_strand_the_cached_heading",
		       pre_landed_resets == 0 && !pre_landed_wheel && isNeutralResetCycle(after),
		       "the reset cannot be spent pre-landed, but dropping it strands the heading it clears");
		report("the_stray_heading_is_cleared_before_native_resumes",
		       isNativeNaNpublish(stepPastTheHold(bounce)) && !bounce.state.latched_vision,
		       "the cycle after the owed reset is the native NAN that captures the current yaw");
	}

	// A fresh session whose first landed cycle already carries fresh evidence for that session. The
	// previous session's latch is still owed a reset, and taking the new heading would replace only
	// the cached setpoint -- the wheel controller clears its integrator on the neutral field alone,
	// never on a heading. So the reset is not optional here and the evidence must not skip it.
	{
		Rig fresh{};
		fresh.inputs = liveSession();
		acceptEvidence(fresh.inputs, kHeadingA_rad);
		fresh.step();
		fresh.inputs.session_key = kOtherSessionKey;
		acceptEvidence(fresh.inputs, kHeadingC_rad, kOtherSessionKey);
		const Phase5Rollout::Verdict owed = fresh.step();
		report("new_evidence_does_not_skip_the_cleanup_the_last_session_owed",
		       isNeutralResetCycle(owed) && owed.reason == Phase5Rollout::REASON_CLEANUP_OWED
		       && fresh.state.reset_cycles == 1,
		       "a finite heading replaces the cache but leaves the integrator, so the reset cannot be skipped");

		const Phase5Rollout::Verdict next = stepPastTheHold(fresh);
		report("the_new_session_heading_takes_the_wheel_the_cycle_after_the_cleanup",
		       next.owner == Phase5Rollout::OWNER_VISION && next.wheel_heading_rad == kHeadingC_rad
		       && fresh.state.reset_cycles == 1,
		       "the cleanup costs one release; it must not also cost the session its evidence");
	}

	// The same obligation reached down the other road: a bounce off the ground, with the bridge
	// still producing fresh evidence for this session the whole time. The nose came up while the
	// wheel was visual, so the integrator the visual cycle wrote is still there when the vehicle
	// reports itself down again -- even though the evidence never stopped being usable.
	{
		Rig rebound{};
		rebound.inputs = liveSession();
		acceptEvidence(rebound.inputs, kHeadingA_rad);
		rebound.step();

		rebound.inputs.landed = false;

		for (int i = 0; i < 20; ++i) {
			acceptEvidence(rebound.inputs, kHeadingA_rad);
			rebound.step();
		}

		rebound.inputs.landed = true;
		acceptEvidence(rebound.inputs, kHeadingB_rad);
		const Phase5Rollout::Verdict owed = rebound.step();
		report("a_bounce_with_live_evidence_still_owes_its_cleanup",
		       isNeutralResetCycle(owed) && owed.reason == Phase5Rollout::REASON_CLEANUP_OWED
		       && rebound.state.reset_cycles == 1,
		       "the heading was armed on the way through touchdown; live evidence does not clear it");

		const Phase5Rollout::Verdict next = stepPastTheHold(rebound);
		report("the_rebounded_session_tracks_its_evidence_after_the_cleanup",
		       next.owner == Phase5Rollout::OWNER_VISION && next.wheel_heading_rad == kHeadingB_rad
		       && rebound.state.reset_cycles == 1,
		       "the bounce costs one reset, not the session's steering");
	}

	// The dwell is part of the session, not an independent clock.
	{
		Rig dwell{};
		dwell.inputs = liveSession();
		dwell.step(kSecondUs);

		for (int i = 0; i < 5; ++i) {
			dwell.step(kSecondUs);
		}

		const bool ready_before = dwell.step().disarm_ready;
		dwell.inputs.session_key = kOtherSessionKey;
		const Phase5Rollout::Verdict after_change = dwell.step();
		report("the_dwell_restarts_across_a_session_change",
		       ready_before && !after_change.disarm_ready,
		       "a restarted dwell is what keeps one flight's stop from approving the next one's");
	}

	// An exit followed by a session change -- a pilot who leaves the rollout mode and then disarms,
	// which is the order the two arrive in during a rollout. The exit has no window to spend the clear
	// on and records it as owed; the session change then has to carry that record, because `neutral_owed`
	// is the same obligation in its third position and a carry that reads only the latch and the hold
	// drops it here. That is the drop the exit path exists to prevent, moved one transition later: the
	// vehicle re-arms with the previous vision heading still in a controller that no session boundary
	// restarts.
	{
		Rig handedOver{};
		handedOver.inputs = liveSession();
		acceptEvidence(handedOver.inputs, kHeadingA_rad);
		const Phase5Rollout::Verdict armed = handedOver.step();
		report("the_case_begins_with_a_heading_in_the_controller",
		       armed.vision_authority && handedOver.state.latched_vision,
		       "the scenario is about a cached heading, so one has to have been written");

		handedOver.inputs.auto_enabled = false;
		silenceEvidence(handedOver.inputs);
		const Phase5Rollout::Verdict out = handedOver.step();
		report("the_exit_owes_the_clear_rather_than_publishing_it",
		       !out.authoritative && out.cleanup_suspended && handedOver.state.neutral_owed
		       && !handedOver.state.reset_pending,
		       "no window on the way out means the clear is owed, not spent and not cancelled");

		// Disarm. The controller is not restarted by it, so the heading the vision cycle wrote is
		// still cached and the obligation is still real.
		handedOver.inputs.armed = false;
		handedOver.inputs.session_key = kOtherSessionKey;
		handedOver.step();
		report("the_obligation_survives_the_disarm_after_the_exit",
		       handedOver.state.neutral_owed,
		       "the three fields are one obligation, so the carry is their disjunction and not the hold alone");

		handedOver.inputs.armed = true;
		handedOver.inputs.auto_enabled = true;
		silenceEvidence(handedOver.inputs);
		const Phase5Rollout::Verdict spent = handedOver.step();
		report("the_session_that_inherited_the_obligation_spends_it",
		       isNeutralResetCycle(spent),
		       "the new session clears the heading it did not write before it does anything else");
		report("the_inherited_heading_is_gone_the_cycle_after",
		       isNativeNaNpublish(stepPastTheHold(handedOver)) && !handedOver.state.latched_vision,
		       "the cycle after the release is the native NAN that captures the current yaw");
	}

	// The send budget is kept per obligation, not per reset epoch. The obligation is the cached
	// heading; a release, an exit and a session change are all the same one being worked on, so a
	// carry that started the allowance over -- or a `beginReset` that rewound it -- would let a
	// rollout that keeps being interrupted send without end, which is the sending
	// `kMaxNeutralFrames` exists to stop. The count has to be non-zero before the boundary for the
	// scenario to be about anything, so the release is held across a cycle first.
	{
		Rig carried{};
		carried.inputs = liveSession();
		acceptEvidence(carried.inputs, kHeadingA_rad);
		carried.step();

		silenceEvidence(carried.inputs);
		const Phase5Rollout::Verdict release = carried.step();
		carried.step();
		const uint32_t before = carried.state.reset_frames;
		report("the_boundary_scenario_starts_from_a_non_zero_count",
		       release.reset_pending && carried.state.reset_pending && before >= 2,
		       "a count of zero cannot tell a continued allowance from a restarted one");

		carried.inputs.session_key = kOtherSessionKey;
		const Phase5Rollout::Verdict across = carried.step();
		report("the_budget_follows_the_obligation_across_the_boundary",
		       isNeutralResetCycle(across) && carried.state.reset_frames == before + 1,
		       "the reset the new session spends is the same obligation, so it draws on the same allowance");
	}
}

// --- the stop, and the disarm it approves ------------------------------------------------------

void checkStopDwell()
{
	Rig rig{};
	rig.inputs = liveSession();

	// Settled from the first cycle. The approval may not arrive early, and the elapsed time it is
	// granted on has to be the real one rather than the bound it was compared against.
	uint64_t approval_elapsed_us = 0;
	const Phase5Rollout::Verdict first = rig.step(kSecondUs);
	const Phase5Rollout::Verdict second = rig.step(kSecondUs);
	const Phase5Rollout::Verdict third = rig.step(kSecondUs);
	const Phase5Rollout::Verdict fourth = rig.step(kSecondUs);

	if (fourth.disarm_ready && approval_elapsed_us == 0) {
		approval_elapsed_us = fourth.stop_dwell_elapsed_us;
	}

	report("the_dwell_approves_only_after_continuously_valid_settled_speed",
	       !first.disarm_ready && !second.disarm_ready && !third.disarm_ready && fourth.disarm_ready
	       && approval_elapsed_us >= Phase5Rollout::kDefaultStopDwellUs
	       && approval_elapsed_us < Phase5Rollout::kDefaultStopDwellUs + kSecondUs,
	       "three continuous seconds means three, and the reported elapsed time is the measured one");
	recordValue("approval_elapsed_us", static_cast<double>(approval_elapsed_us));

	// The paused-dwell case: a sample goes stale just before the bound. A policy that merely stopped
	// the clock here would approve within the next cycle or two.
	{
		Rig paused{};
		paused.inputs = liveSession();
		paused.step(kSecondUs);
		paused.step(kSecondUs);
		paused.step(kSecondUs - 3 * kCycleUs);   // 2.94 s in: valid, still short of the bound
		paused.inputs.speed_valid = false;       // the estimator drops a sample
		paused.inputs.ground_speed_m_s = NAN;
		const Phase5Rollout::Verdict stale = paused.step(kCycleUs);
		paused.inputs.speed_valid = true;
		paused.inputs.ground_speed_m_s = 0.0f;
		const Phase5Rollout::Verdict resumed = paused.step(kCycleUs);
		report("a_stale_speed_sample_restarts_the_dwell",
		       !stale.disarm_ready && stale.stop_dwell_elapsed_us == 0 && !resumed.disarm_ready,
		       "a paused dwell approves a stop on measurements that were never taken");
	}

	// A speed rise, which is the vehicle still rolling. The threshold is strict: at exactly the stop
	// speed the vehicle is still moving, so the approval has to be withheld there too.
	{
		Rig rolling{};
		rolling.inputs = liveSession();
		rolling.step(kSecondUs);
		rolling.step(kSecondUs);
		rolling.step(kSecondUs);
		const bool ready = rolling.step(kSecondUs).disarm_ready;

		rolling.inputs.ground_speed_m_s = Phase5Rollout::kStopSpeedM_s;
		const Phase5Rollout::Verdict at_threshold = rolling.step();

		rolling.inputs.ground_speed_m_s = Phase5Rollout::kStopSpeedM_s + 0.01f;
		const Phase5Rollout::Verdict risen = rolling.step();

		report("a_speed_rise_restarts_the_dwell",
		       ready && !at_threshold.disarm_ready && at_threshold.stop_dwell_elapsed_us == 0
		       && !risen.disarm_ready && risen.stop_dwell_elapsed_us == 0,
		       "the boundary is strict: 0.3 m/s is rolling, and either side of it restarts the dwell");
	}

	// Leaving the ground.
	{
		Rig airborne{};
		airborne.inputs = liveSession();
		airborne.step(kSecondUs);
		airborne.step(kSecondUs);
		airborne.step(kSecondUs);
		airborne.inputs.landed = false;
		const Phase5Rollout::Verdict gone = airborne.step();
		airborne.inputs.landed = true;
		const Phase5Rollout::Verdict back = airborne.step();
		report("leaving_the_ground_clears_the_dwell",
		       !gone.disarm_ready && !gone.defer_disarm && !back.disarm_ready,
		       "the approval is bound to the ground; the authority boundary is PX4's own estimate");
	}

	// The deferral tracks the approval, and only while landed.
	{
		Rig deferral{};
		deferral.inputs = liveSession();
		const Phase5Rollout::Verdict early = deferral.step(kSecondUs);
		deferral.step(kSecondUs);
		deferral.step(kSecondUs);
		const Phase5Rollout::Verdict late = deferral.step(kSecondUs);
		deferral.inputs.landed = false;
		const Phase5Rollout::Verdict airborne = deferral.step();
		report("the_disarm_deferral_tracks_the_approval",
		       early.defer_disarm && !early.disarm_ready && !late.defer_disarm && late.disarm_ready
		       && !airborne.defer_disarm,
		       "the suppression must not outlive the ground, and it ends exactly when it is approved");
	}

	// Pre-landed, the dwell has to be not merely unapproved but unstarted: an approval that was left
	// running through the airborne part of a bounce would be granted on the far side of it.
	{
		Rig bouncing{};
		bouncing.inputs = liveSession();
		bouncing.inputs.landed = false;
		const Phase5Rollout::Verdict flying = bouncing.step(kSecondUs);
		bouncing.inputs.landed = true;
		const Phase5Rollout::Verdict touched_down = bouncing.step(kSecondUs);
		report("the_dwell_does_not_run_while_airborne",
		       !flying.disarm_ready && !flying.defer_disarm && flying.stop_dwell_elapsed_us == 0
		       && !touched_down.disarm_ready,
		       "the approval has to be false the moment the vehicle is not on the ground");
	}
}

void checkStopEvidenceAlarm()
{
	// The deferral suppresses Commander's own landing auto-disarm. While the sample the only route out
	// of that suppression is measured on is invalid, the suppression has no way to end, and nothing
	// else in the stack says so. Spec criterion 6 requires this state to reach the operator, so the
	// arbiter has to name it rather than stay silent.
	{
		Rig stuck{};
		stuck.inputs = liveSession();
		stuck.inputs.speed_valid = false;
		stuck.inputs.ground_speed_m_s = NAN;
		const Phase5Rollout::Verdict first = stuck.step(kSecondUs);
		const Phase5Rollout::Verdict second = stuck.step(kSecondUs);
		const Phase5Rollout::Verdict third = stuck.step(kSecondUs);

		report("invalid_speed_while_the_deferral_is_held_alarms",
		       first.stop_evidence_alarm && second.stop_evidence_alarm && third.stop_evidence_alarm,
		       "an unmeasurable stop is a condition the operator has to be told about, not a silence");

		// And naming it must not become an escape route. A timer here would approve nothing, but
		// releasing the deferral would hand the decision to Commander's landed-only fallback, which
		// disarms on the landing estimate alone -- an aircraft whose stop was never measured.
		report("the_stop_alarm_does_not_release_the_deferral",
		       first.defer_disarm && second.defer_disarm && third.defer_disarm
		       && !first.disarm_ready && !second.disarm_ready && !third.disarm_ready
		       && first.stop_dwell_elapsed_us == 0 && third.stop_dwell_elapsed_us == 0,
		       "the alarm reports the state; it does not end it and it does not approve a stop");

		// The first valid sample ends the episode, and the dwell then runs normally to the approval.
		stuck.inputs.speed_valid = true;
		stuck.inputs.ground_speed_m_s = 0.0f;
		const Phase5Rollout::Verdict recovered = stuck.step(kSecondUs);
		const Phase5Rollout::Verdict settled = stuck.step(Phase5Rollout::kDefaultStopDwellUs);
		report("the_stop_alarm_clears_when_a_valid_sample_returns",
		       !recovered.stop_evidence_alarm && recovered.defer_disarm && !recovered.disarm_ready
		       && !settled.stop_evidence_alarm && !settled.defer_disarm && settled.disarm_ready,
		       "the alarm lasts exactly as long as the measurement is missing, and then the stop is verified");
	}

	// The two alarms are different subjects and must not be collapsed into one field: an operator
	// told only "alarm" could not tell whether to look at the wheel or at the vehicle's speed.
	{
		Rig vision_loss{};
		vision_loss.inputs = liveSession();
		acceptEvidence(vision_loss.inputs, kHeadingA_rad);
		vision_loss.step();
		silenceEvidence(vision_loss.inputs);
		const Phase5Rollout::Verdict lost = vision_loss.step();
		const Phase5Rollout::Verdict native = vision_loss.step();

		Rig no_speed{};
		no_speed.inputs = liveSession();
		silenceEvidence(no_speed.inputs);
		no_speed.inputs.speed_valid = false;
		no_speed.inputs.ground_speed_m_s = NAN;
		const Phase5Rollout::Verdict unmeasured = no_speed.step();

		report("the_stop_alarm_is_separate_from_the_evidence_alarm",
		       lost.alarm && !lost.stop_evidence_alarm && native.alarm && !native.stop_evidence_alarm
		       && unmeasured.stop_evidence_alarm && !unmeasured.alarm,
		       "losing the heading and losing the speed are two different faults with two different remedies");
	}

	// The alarm must not fire on the ordinary rollout. A vehicle still rolling above the threshold is
	// being measured and is simply not a stop yet; alarming on it would make the alarm meaningless for
	// the case that matters, and would fire on every flight.
	{
		Rig rolling{};
		rolling.inputs = liveSession();
		rolling.inputs.ground_speed_m_s = 5.0f;
		const Phase5Rollout::Verdict fast = rolling.step(kSecondUs);
		rolling.inputs.ground_speed_m_s = Phase5Rollout::kStopSpeedM_s;
		const Phase5Rollout::Verdict at_threshold = rolling.step();

		Rig airborne{};
		airborne.inputs = liveSession();
		airborne.inputs.landed = false;
		airborne.inputs.speed_valid = false;
		airborne.inputs.ground_speed_m_s = NAN;
		const Phase5Rollout::Verdict flying = airborne.step();

		Rig approved{};
		approved.inputs = liveSession();
		approved.step(kSecondUs);
		approved.step(kSecondUs);
		approved.step(kSecondUs);
		const Phase5Rollout::Verdict stopped = approved.step(kSecondUs);

		report("a_measured_rollout_never_raises_the_stop_alarm",
		       !fast.stop_evidence_alarm && !at_threshold.stop_evidence_alarm && fast.defer_disarm
		       && !flying.stop_evidence_alarm && !flying.defer_disarm
		       && !stopped.stop_evidence_alarm && stopped.disarm_ready,
		       "a rolling vehicle is being measured: not a stop yet is not the same as unmeasurable");
	}
}

void checkStopDwellBound()
{
	const uint64_t default_bound = Phase5Rollout::stopDwellBound(0);
	const uint64_t absurd_bound = Phase5Rollout::stopDwellBound(Phase5Rollout::kMaxStopDwellUs + 1);
	const uint64_t shortened_bound = Phase5Rollout::stopDwellBound(Phase5Rollout::kDefaultStopDwellUs - 1);
	const uint64_t requested_bound = Phase5Rollout::stopDwellBound(5'000'000);

	report("an_unset_dwell_parameter_falls_back_to_the_default",
	       default_bound == Phase5Rollout::kDefaultStopDwellUs,
	       "zero is an unset parameter, not 'disarm immediately'");
	report("an_out_of_range_dwell_parameter_falls_back_to_the_default",
	       absurd_bound == Phase5Rollout::kDefaultStopDwellUs,
	       "an absurd bound would make the approval a rubber stamp");
	// The knob is monotone: a window shorter than the plan's own would approve a stop on less
	// observation than the plan requires, so it is refused rather than honoured.
	report("a_shortened_dwell_parameter_is_not_trusted",
	       shortened_bound == Phase5Rollout::kDefaultStopDwellUs,
	       "the dwell may only be lengthened; a safety window that can be shortened is not one");
	report("a_requested_dwell_parameter_is_applied", requested_bound == 5'000'000,
	       "the parameter has to actually do something");

	recordValue("default_dwell_bound_us", static_cast<double>(default_bound));
}

// The other half of the same monotone rule. The dwell is measured in seconds and can only be made
// longer; the threshold is measured in m/s and can only be made lower. Both are checked at the bound
// *and* through `evaluate`, because a bound that is computed and then not used would pass the first
// kind of check and change nothing.
void checkStopSpeedBound()
{
	const float unset_speed = Phase5Rollout::stopSpeedBound(0.f);
	const float negative_speed = Phase5Rollout::stopSpeedBound(-0.2f);
	const float nan_speed = Phase5Rollout::stopSpeedBound(NAN);
	const float infinite_speed = Phase5Rollout::stopSpeedBound(INFINITY);
	const float loosened_speed = Phase5Rollout::stopSpeedBound(Phase5Rollout::kStopSpeedM_s + 0.2f);
	const float stricter_speed = Phase5Rollout::stopSpeedBound(0.1f);

	report("an_unset_or_negative_stop_speed_falls_back_to_the_plan_value",
	       unset_speed == Phase5Rollout::kStopSpeedM_s && negative_speed == Phase5Rollout::kStopSpeedM_s,
	       "an unset threshold is not 'the vehicle is stopped'");
	// Sharper than the dwell's version of the same rule: `ground_speed < NaN` is false, so an unset
	// threshold would stop the dwell from ever *starting*, which hides the criterion instead of
	// withholding the approval.
	report("a_non_finite_stop_speed_falls_back_to_the_plan_value",
	       nan_speed == Phase5Rollout::kStopSpeedM_s && infinite_speed == Phase5Rollout::kStopSpeedM_s,
	       "a NaN threshold would silently disable the dwell rather than tighten it");
	report("an_out_of_range_stop_speed_falls_back_to_the_plan_value",
	       loosened_speed == Phase5Rollout::kStopSpeedM_s,
	       "a threshold above 0.3 m/s would count motion as a stop");
	report("a_stricter_stop_speed_is_applied", stricter_speed == 0.1f,
	       "tightening the criterion is the one direction the parameter may move in");

	// End to end: the same rollout, moving at 0.2 m/s, approves against the plan's own threshold and
	// is withheld against a stricter one. Without this the parameter could be clamped correctly and
	// still be ignored by the decision.
	{
		Rig plan_default{};
		plan_default.inputs = liveSession();
		plan_default.inputs.ground_speed_m_s = 0.2f;
		Phase5Rollout::Verdict approving{};

		for (int i = 0; i < 4; ++i) {
			approving = plan_default.step(kSecondUs);
		}

		Rig strict{};
		strict.inputs = liveSession();
		strict.inputs.ground_speed_m_s = 0.2f;
		strict.inputs.stop_speed_m_s = 0.1f;
		Phase5Rollout::Verdict holding{};

		for (int i = 0; i < 4; ++i) {
			holding = strict.step(kSecondUs);
		}

		report("a_stricter_stop_speed_actually_withholds_the_approval",
		       approving.disarm_ready && !holding.disarm_ready,
		       "a parameter that is stored and not consulted changes nothing");
	}

	// And the loosening direction is refused by the decision, not only by the helper: 0.35 m/s is
	// rolling under the plan's 0.3 m/s and would be a stop under a requested 0.5 m/s.
	{
		Rig loosened{};
		loosened.inputs = liveSession();
		loosened.inputs.ground_speed_m_s = 0.35f;
		loosened.inputs.stop_speed_m_s = 0.5f;
		Phase5Rollout::Verdict ridged{};

		for (int i = 0; i < 4; ++i) {
			ridged = loosened.step(kSecondUs);
		}

		report("a_loosened_stop_speed_cannot_relax_the_stop_criterion",
		       !ridged.disarm_ready && ridged.stop_dwell_elapsed_us == 0,
		       "0.35 m/s is motion; no parameter may report it as a stop");
	}

	recordValue("stop_speed_bound_m_s", static_cast<double>(loosened_speed));
}

// The gate that lets the arbiter publish the wheel fields from the mode manager's own cycle. It is
// the one place where Phase 5 can become a second writer of `fixed_wing_runway_control`, so it is
// executed here rather than only read out of the mode manager.
//
// Every case below is driven through `evaluate` instead of a hand-built `Verdict`, because the whole
// point of the gate is the pair of facts `evaluate` produces -- in particular the takeoff ground roll,
// where the land detector *forces* `landed` true and the verdict is therefore authoritative while a
// takeoff controller is the one publishing. A gate checked only against verdicts written by hand
// would not exercise that case at all.
void checkWheelPublishGate()
{
	// The plan's window: landed inside a live session, no controller left to publish. The gate has to
	// be open here or the arbiter reaches no actuator at exactly the moment it exists for.
	Rig landed{};
	landed.inputs = liveSession();
	Phase5Rollout::Verdict landed_verdict{};

	for (int i = 0; i < 3; ++i) {
		landed_verdict = landed.step(kSecondUs);
	}

	report("the_unowned_landed_cycle_is_the_one_the_arbiter_may_publish",
	       landed_verdict.authoritative
	       && Phase5Rollout::wheelPublishAllowed(landed_verdict, Phase5Rollout::PUBLISHER_NONE),
	       "the rollout publish path is the only publisher left once LAND completes");

	// The takeoff ground roll. `FixedwingLandDetector` forces `landed` true while
	// `runway_takeoff_state < CLIMBOUT` and the topic is fresh, so the verdict IS authoritative here
	// -- which is why the gate cannot be the verdict alone. A publish on this cycle would restamp the
	// topic the land detector is reading, and the roll would be republished with the arbiter's fields
	// instead of the state machine's.
	Rig rolling{};
	rolling.inputs = liveSession();
	rolling.inputs.speed_valid = true;
	rolling.inputs.ground_speed_m_s = 12.f;
	Phase5Rollout::Verdict rolling_verdict{};

	for (int i = 0; i < 3; ++i) {
		rolling_verdict = rolling.step(kSecondUs);
	}

	report("a_takeoff_ground_roll_is_authoritative_but_is_never_republished",
	       rolling_verdict.authoritative
	       && !Phase5Rollout::wheelPublishAllowed(rolling_verdict, Phase5Rollout::PUBLISHER_TAKEOFF)
	       && !Phase5Rollout::wheelPublishAllowed(rolling_verdict, Phase5Rollout::PUBLISHER_LANDING),
	       "an authoritative verdict over a cycle another controller published is not this arbiter's");

	// The three publisher values are the whole input space of the second condition, so all three are
	// driven: one that permits and two that refuse. A gate that answered `true` for every publisher
	// would otherwise pass the two checks above on the strength of the open case alone.
	report("a_controller_that_already_published_is_never_overwritten",
	       !Phase5Rollout::wheelPublishAllowed(landed_verdict, Phase5Rollout::PUBLISHER_TAKEOFF)
	       && !Phase5Rollout::wheelPublishAllowed(landed_verdict, Phase5Rollout::PUBLISHER_LANDING),
	       "two writers of one topic in one cycle, with the arbiter winning, is the failure mode");

	// `PUBLISHER_ELSEWHERE` is a mode with no publisher that is still not the rollout window, and it
	// is the value the mode manager's `default` returns. It has to be refused even on a fully
	// authoritative cycle: the difference between it and `PUBLISHER_NONE` is the whole reason the
	// caller's default can be an explicit refusal instead of an accidental permission, so a gate that
	// waved it through would silently make every unenumerated mode publishable.
	report("a_mode_outside_the_rollout_window_is_never_published",
	       !Phase5Rollout::wheelPublishAllowed(landed_verdict, Phase5Rollout::PUBLISHER_ELSEWHERE),
	       "the window is one mode, not 'any mode whose controller happened not to publish'");

	// Pre-landed: the verdict is not authoritative, so nothing may be published even on a cycle no
	// controller owned. This is the condition that keeps the gate from being "publish whenever the
	// topic is free", which would put the arbiter in charge of the flare.
	Phase5Rollout::Inputs airborne = liveSession();
	airborne.landed = false;
	Rig flying{};
	flying.inputs = airborne;
	Phase5Rollout::Verdict flying_verdict{};

	for (int i = 0; i < 3; ++i) {
		flying_verdict = flying.step(kSecondUs);
	}

	report("a_non_authoritative_cycle_publishes_nothing",
	       !flying_verdict.authoritative
	       && !Phase5Rollout::wheelPublishAllowed(flying_verdict, Phase5Rollout::PUBLISHER_NONE),
	       "native PX4 owns the wheel until PX4's own landed estimate says otherwise");

	// The ownership an operator is shown. Same publisher input as the gate above, different question:
	// `wheelPublishAllowed` asks whether the mode manager's own publisher may add a frame, this asks
	// whether the frame that *was* published carries the verdict. The two disagree in exactly one
	// place, and the takeoff roll is the one that matters for telemetry -- the verdict claims the
	// window while the frame on the topic is the takeoff controller's heading, so a status copied from
	// the verdict would report an ownership and a heading that are not in force.
	report("the_takeoff_ground_roll_owns_no_published_wheel_content",
	       !Phase5Rollout::arbiterOwnsWheelContent(rolling_verdict, Phase5Rollout::PUBLISHER_TAKEOFF)
	       && !Phase5Rollout::arbiterOwnsWheelContent(rolling_verdict, Phase5Rollout::PUBLISHER_ELSEWHERE),
	       "the verdict claims this window while another controller writes the frame on it");

	// The cycle the two questions answer differently: the stock landing controllers apply the verdict
	// into their own publish, so the arbiter's content is what the wheel controller is handed -- and
	// the caller's own publisher must still stay out of the cycle, or the cycle has two writers.
	report("the_landing_publish_carries_the_verdict_without_a_second_writer",
	       Phase5Rollout::arbiterOwnsWheelContent(landed_verdict, Phase5Rollout::PUBLISHER_LANDING)
	       && !Phase5Rollout::wheelPublishAllowed(landed_verdict, Phase5Rollout::PUBLISHER_LANDING),
	       "the landing controller applies the verdict itself; the rollout publisher must not add a "
	       "second frame over it");

	// In the window the two questions are one question, and they have to stay one: the caller's own
	// publisher writes the verdict, so an ownership disagreeing with the gate here would be a status
	// describing a frame the caller did not write.
	report("the_rollout_window_owns_exactly_the_cycles_it_may_publish",
	       Phase5Rollout::arbiterOwnsWheelContent(landed_verdict, Phase5Rollout::PUBLISHER_NONE)
	       == Phase5Rollout::wheelPublishAllowed(landed_verdict, Phase5Rollout::PUBLISHER_NONE)
	       && Phase5Rollout::arbiterOwnsWheelContent(rolling_verdict, Phase5Rollout::PUBLISHER_NONE)
	       == Phase5Rollout::wheelPublishAllowed(rolling_verdict, Phase5Rollout::PUBLISHER_NONE)
	       && Phase5Rollout::arbiterOwnsWheelContent(flying_verdict, Phase5Rollout::PUBLISHER_NONE)
	       == Phase5Rollout::wheelPublishAllowed(flying_verdict, Phase5Rollout::PUBLISHER_NONE),
	       "the gate and the reported ownership are the same condition in the only window either "
	       "applies to");
}

// --- the operator-facing surface ---------------------------------------------------------------

void checkReasonSurface()
{
	// Every reason the verdicts can carry has to be nameable, and the tokens have to be distinct so a
	// log line or a status topic can be matched on rather than parsed.
	const uint8_t reasons[] = {
		Phase5Rollout::REASON_NONE,
		Phase5Rollout::REASON_DISABLED,
		Phase5Rollout::REASON_NOT_ARMED,
		Phase5Rollout::REASON_AUTO_DISABLED,
		Phase5Rollout::REASON_SESSION_INVALID,
		Phase5Rollout::REASON_SESSION_MISMATCH,
		Phase5Rollout::REASON_NOT_LANDED,
		Phase5Rollout::REASON_VISION_ACTIVE,
		Phase5Rollout::REASON_MANUAL_OVERRIDE,
		Phase5Rollout::REASON_EVIDENCE_INVALID,
		Phase5Rollout::REASON_EVIDENCE_EXPIRED,
		Phase5Rollout::REASON_AWAITING_EVIDENCE,
		Phase5Rollout::REASON_CLEANUP_OWED,
	};
	const int count = static_cast<int>(sizeof(reasons) / sizeof(reasons[0]));

	bool tokens_distinct = true;
	bool tokens_known = true;
	bool texts_present = true;

	for (int i = 0; i < count; ++i) {
		const char *token = Phase5Rollout::reasonToken(reasons[i]);
		const char *text = Phase5Rollout::reasonText(reasons[i]);

		if (token == nullptr || text == nullptr || text[0] == '\0') {
			texts_present = false;
			continue;
		}

		if (std::strcmp(token, "unknown") == 0) {
			tokens_known = false;
		}

		for (int j = i + 1; j < count; ++j) {
			if (std::strcmp(token, Phase5Rollout::reasonToken(reasons[j])) == 0) {
				tokens_distinct = false;
			}

			if (std::strcmp(text, Phase5Rollout::reasonText(reasons[j])) == 0) {
				texts_present = false;   // two conditions sharing a sentence is the same defect
			}
		}
	}

	report("every_reason_has_a_distinct_token", tokens_distinct, nullptr);
	report("every_reason_token_is_known", tokens_known, nullptr);
	report("every_reason_has_its_own_non_empty_sentence", texts_present,
	       "the text is what an operator reads; a duplicate makes two conditions one");

	const char *owners[] = {
		Phase5Rollout::ownerToken(Phase5Rollout::OWNER_NATIVE),
		Phase5Rollout::ownerToken(Phase5Rollout::OWNER_VISION),
		Phase5Rollout::ownerToken(Phase5Rollout::OWNER_NEUTRAL_RESET),
	};
	const bool owners_distinct = std::strcmp(owners[0], owners[1]) != 0
				     && std::strcmp(owners[1], owners[2]) != 0
				     && std::strcmp(owners[0], owners[2]) != 0;
	report("the_owner_tokens_are_distinct", owners_distinct,
	       "a release reported as native steering would hide the reset from the log");

	report("an_unknown_code_does_not_assert_a_condition",
	       std::strcmp(Phase5Rollout::reasonToken(200), "unknown") == 0
	       && std::strcmp(Phase5Rollout::ownerToken(static_cast<Phase5Rollout::Owner>(9)), "unknown") == 0,
	       nullptr);
}

// --- the Commander's side: reading the request off the status topic ----------------------------

Phase5Rollout::StatusView liveStatus()
{
	Phase5Rollout::StatusView status{};
	status.received = true;
	status.timestamp = 1'000'000;
	status.protocol_version = Phase5Rollout::kStatusProtocolVersion;
	status.session_active = true;
	status.disarm_ready = false;
	status.defer_disarm = true;
	return status;
}

void checkDisarmDeferral()
{
	const uint64_t now_us = 1'000'000;

	{
		const Phase5Rollout::StatusView status = liveStatus();
		report("a_live_session_that_is_asking_holds_the_disarm",
		       Phase5Rollout::deferLandingDisarm(status, now_us),
		       "the one case that switches the suppression on");
	}

	{
		// Every way of not knowing is a "no". The deferral suppresses a safety behaviour, so the
		// failure that matters is holding it on the strength of a message that is not a live request.
		const uint16_t good_version = Phase5Rollout::kStatusProtocolVersion;
		const uint16_t wrong_version = static_cast<uint16_t>(good_version + 1);

		struct Case {
			const char *name;
			bool received;
			uint16_t protocol_version;
			uint64_t timestamp;
			bool session_active;
			bool disarm_ready;
			bool defer_disarm;
		};

		const Case cases[] = {
			{"no message was read", true == false, good_version, 1'000'000, true, false, true},
			{"the protocol field is unset", true, 0, 1'000'000, true, false, true},
			{"the protocol is not this build's", true, wrong_version, 1'000'000, true, false, true},
			{"the timestamp is unset", true, good_version, 0, true, false, true},
			{"the timestamp is ahead of this clock", true, good_version, 2'000'000, true, false, true},
			{"the session is not live", true, good_version, 1'000'000, false, false, true},
			{"the stop has already been approved", true, good_version, 1'000'000, true, true, true},
			{"the session is not asking", true, good_version, 1'000'000, true, false, false},
		};

		bool all_refused = true;
		const char *first_refusal_that_held = nullptr;

		for (const Case &c : cases) {
			Phase5Rollout::StatusView status{};
			status.received = c.received;
			status.protocol_version = c.protocol_version;
			status.timestamp = c.timestamp;
			status.session_active = c.session_active;
			status.disarm_ready = c.disarm_ready;
			status.defer_disarm = c.defer_disarm;

			if (Phase5Rollout::deferLandingDisarm(status, now_us)) {
				all_refused = false;
				first_refusal_that_held = c.name;
			}
		}

		// The stopped publisher is a case about the clock rather than the message, so it is driven
		// through the age instead of a field.
		if (Phase5Rollout::deferLandingDisarm(liveStatus(), now_us + Phase5Rollout::kStatusMaxAgeUs + 1)) {
			all_refused = false;
			first_refusal_that_held = "the publisher stopped";
		}

		report("an_unaccountable_status_never_holds_the_disarm", all_refused,
		       first_refusal_that_held != nullptr ? first_refusal_that_held
		       : "every way of not knowing answers no, including a stopped publisher");
	}

	{
		// The bound itself is the boundary: at the bound the request still stands, one cycle past it
		// does not. A deferral that outlived its publisher is the failure that matters.
		const Phase5Rollout::StatusView status = liveStatus();
		report("the_deferral_expires_at_the_bound_and_not_before",
		       Phase5Rollout::deferLandingDisarm(status, now_us + Phase5Rollout::kStatusMaxAgeUs)
		       && !Phase5Rollout::deferLandingDisarm(status, now_us + Phase5Rollout::kStatusMaxAgeUs + 1),
		       "the suppression may not outlive the flight it belongs to");
	}

	{
		// A caller that shortens the bound gets the shorter bound; a zero bound is not a free pass to
		// defer, it means only the exact instant of the message counts.
		const Phase5Rollout::StatusView status = liveStatus();
		report("an_explicit_bound_is_applied",
		       Phase5Rollout::deferLandingDisarm(status, now_us, 0)
		       && !Phase5Rollout::deferLandingDisarm(status, now_us + 1, 0),
		       "the bound argument is honoured rather than ignored");
	}

	{
		// The mirrored protocol constant is the publisher's own `PROTOCOL_VERSION`. The header cannot
		// read the message, so the two are pinned against each other by the Python suite; what this
		// asserts is the property the pin depends on -- that the mirror is a real agreement and not
		// the value an unset field carries.
		report("the_protocol_version_mirror_is_not_the_unset_value",
		       Phase5Rollout::kStatusProtocolVersion != 0,
		       "version zero is what an unset message field carries, so it cannot be the agreement");
	}
}

} // namespace

int main()
{
	checkPreLandedOwnership();
	checkNativeRolloutWithoutEvidence();
	checkVisualHandoff();
	checkEvidenceRefusals();
	checkEvidenceValidation();
	checkConsumerConsumption();
	checkManualOverride();
	checkSessionReset();
	checkStopDwell();
	checkStopEvidenceAlarm();
	checkStopDwellBound();
	checkStopSpeedBound();
	checkWheelPublishGate();
	checkDisarmDeferral();
	checkReasonSurface();

	std::printf("VALUES begin\n");

	for (int i = 0; i < g_value_count; ++i) {
		std::printf("VALUE %s %.9g\n", g_values[i].name, g_values[i].value);
	}

	std::printf("VALUES end\n");
	std::printf("SUMMARY checks=%d failures=%d\n", g_checks, g_failures);
	std::fflush(stdout);
	return g_failures == 0 ? 0 : 1;
}

/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 ****************************************************************************/
#include "Phase5Rollout.h"

namespace runwaytakeoff
{

namespace
{
// The wheel fields every reset cycle carries, held or released. `wheel_steering_neutral` is the only
// clearing mechanism in the tree -- a NAN heading preserves the cached setpoint rather than clearing
// it -- so a cycle that means to clear the wheel has to set it, and a cycle that is holding a clear
// that has not been read yet has to set it again.
void applyNeutralWheel(Phase5Rollout::Verdict &verdict)
{
	verdict.wheel_enabled = true;
	verdict.wheel_neutral = true;
	verdict.wheel_heading_rad = NAN;
}
} // namespace

void Phase5Rollout::beginReset(State &state, const uint64_t now_us, const uint8_t reason, const bool alarm)
{
	state.latched_vision = false;
	state.neutral_owed = false;
	state.reset_pending = true;
	state.reset_started_us = now_us;
	state.reset_ack_us = 0;
	state.reset_acks = 0;
	state.reset_alarm = alarm;
	state.last_reason = reason;
	state.reset_cycles++;
	// The send budget is deliberately *not* rewound here. A reset epoch is not an obligation: the
	// obligation is the cached heading, it outlives any number of epochs -- an exit, a session change,
	// a stretch with no publish window -- and the budget is a measurement of how much has been sent
	// against it. Rewinding on each epoch would hand every window the full allowance, which is the
	// unbounded sending `kMaxNeutralFrames` exists to stop, and it would make "one obligation, one
	// logical reset" untrue of the one field that is kept per obligation. `countNeutralFrame` starts
	// the window from the obligation's first actual frame, so a genuinely fresh obligation needs no
	// help here: it arrives with both fields already zero. See `State::obligation_started_us`.
}

void Phase5Rollout::countNeutralFrame(State &state, const uint64_t now_us)
{
	// The first frame the obligation actually spends is the one the window is measured from. A cycle
	// the arbiter could not publish on never reaches here, which is what keeps an unpublishable
	// evaluation cycle from costing the controller anything or eating the budget.
	if (state.reset_frames == 0) {
		state.obligation_started_us = now_us;
	}

	if (state.reset_frames < kMaxNeutralFrames) {
		state.reset_frames++;
	}
}

bool Phase5Rollout::neutralWouldBeSent(const WheelPublisher publisher)
{
	return publisher == PUBLISHER_NONE || publisher == PUBLISHER_LANDING;
}

bool Phase5Rollout::advanceResetAcks(const Inputs &inputs, State &state,
				     const bool authoritative)
{
	const uint64_t heartbeat = inputs.wheel_consumer_heartbeat_us;

	// The publish-free proof, and the reason an obligation is not unprovable just because there is no
	// window to publish on. The consumer takes its disabled branch whenever `fixed_wing_runway_control`
	// is older than its own freshness bound -- that branch resets the integrator and clears the cached
	// setpoint without reading anything this arbiter wrote. So a read that *began* when the newest
	// frame on the topic was already older than that bound is proof the cached visual heading is gone,
	// whether or not a neutral was ever delivered.
	//
	// "Began" is the whole difficulty, and it is why this takes two heartbeats rather than one. A
	// heartbeat is stamped at the end of the consumer's cycle; the read it stands for happened at or
	// before that stamp, so a heartbeat that is a second past the topic's newest frame does not prove
	// the *read* was. It arms the proof. A strictly later heartbeat proves a second read happened, and
	// that one began after the first was stamped -- after the bound had already passed -- so that read
	// took the disabled branch. This is the same two-sample argument the acknowledged hold uses, for
	// the same reason: `fixed_wing_runway_control` is latest-value, and a publish is not a read.
	//
	// Evaluated before the hold, and on every cycle rather than only the ones the arbiter owns: the
	// question is about the topic's age, not its content, so an inactive cycle answers it just as well.
	// It is the recovery route for an obligation that has no publish window at all.
	//
	// A zero `last_wheel_publish_us` does *not* arm it. Zero means this module has no record of any
	// frame it published, and the topic's newest frame is then unknown to the only thing asking the
	// question -- a fresh restart, or a manager that has not published since boot. Reading that as
	// "maximally stale" would let a restart manufacture a clearance proof out of nothing, which is the
	// one direction this must never fail in. The proof is simply unavailable, and the obligation is
	// carried or the bound ends it.
	const bool heartbeat_is_stale = heartbeat != 0 && inputs.last_wheel_publish_us != 0
					&& heartbeat > inputs.last_wheel_publish_us
					&& heartbeat - inputs.last_wheel_publish_us >= kRunwayControlFreshnessUs;

	if (heartbeat_is_stale) {
		if (state.stale_heartbeat_us == 0) {
			// Armed, not discharged, and deliberately *held* rather than refreshed. Once the topic is
			// a bound past its newest frame every later heartbeat satisfies the same test, so a branch
			// that stored the newest one each cycle would never leave a heartbeat for the strictly
			// later comparison below to be later than -- the proof would arm forever and never
			// complete. Held, the next distinct heartbeat is by construction a second read.
			state.stale_heartbeat_us = heartbeat;

		} else if (heartbeat > state.stale_heartbeat_us) {
			state.latched_vision = false;
			state.neutral_owed = false;
			state.reset_pending = false;
			state.reset_started_us = 0;
			state.reset_ack_us = 0;
			state.reset_acks = 0;
			state.reset_alarm = false;
			state.obligation_started_us = 0;
			state.reset_frames = 0;
			state.stale_heartbeat_us = 0;
			return true;
		}

	} else if (state.stale_heartbeat_us != 0) {
		// The topic is fresh again, so someone published a frame and the interval the arm was
		// accumulated over is over: a read of a topic that is no longer stale is not the read this
		// proof is about. Disarmed rather than kept, so the next stretch of staleness has to earn its
		// own two heartbeats.
		state.stale_heartbeat_us = 0;
	}

	if (!authoritative || !state.reset_pending) {
		return false;
	}

	// Strictly newer than the stamp the reset was published under, and strictly newer than the last
	// heartbeat counted. The second condition is what stops a caller that reads the same sample on
	// two consecutive cycles from spending one read as two.
	if (heartbeat <= state.reset_started_us || heartbeat <= state.reset_ack_us) {
		return false;
	}

	state.reset_ack_us = heartbeat;

	if (++state.reset_acks < kResetAcksNeeded) {
		return false;
	}

	// Consumed. The heading the release was holding out of the controller is gone from it, so the
	// next cycle may hand the wheel back to native or to fresh evidence.
	state.reset_pending = false;
	state.reset_started_us = 0;
	state.reset_ack_us = 0;
	state.reset_acks = 0;
	state.reset_alarm = false;
	state.obligation_started_us = 0;
	state.reset_frames = 0;
	state.stale_heartbeat_us = 0;
	return true;
}

void Phase5Rollout::invalidateResetEpoch(State &state)
{
	// The epoch ends. What it was accumulating is no longer evidence about one continuous neutral:
	// the topic was overwritten, the wheel was taken by someone else, the vehicle left the ground, or
	// the arbiter had no window. The obligation is not discharged by any of that -- it is a fact about
	// the controller's cache, and none of these change the cache -- so the hold resumes on the next
	// safe window, and the next window's proof starts again from a *new* actual neutral publish
	// rather than inheriting reads of an interval that was never continuous.
	state.reset_started_us = 0;
	state.reset_ack_us = 0;
	state.reset_acks = 0;
}

uint64_t Phase5Rollout::stopDwellBound(const uint64_t requested)
{
	// The parameter may only lengthen the verification, never shorten it. Zero is not "disarm
	// immediately", it is an unset parameter; a value below the plan's own 3 s is an attempt to
	// approve a stop on less observation than the plan requires; and an absurd bound is a typo. All
	// three resolve to the plan's value.
	if (requested < kDefaultStopDwellUs || requested > kMaxStopDwellUs) {
		return kDefaultStopDwellUs;
	}

	return requested;
}

float Phase5Rollout::stopSpeedBound(const float requested)
{
	// Same rule as the dwell, in the other direction: a threshold above 0.3 m/s would count motion as
	// a stop. Non-finite and non-positive values are refused for a sharper reason -- the comparison in
	// `evaluate` is `speed < threshold`, which is false against NaN, so an unset threshold would make
	// the dwell never start rather than never approve. Failing towards "not approved" would be
	// acceptable; failing towards "no dwell at all" is not, because it hides the criterion entirely.
	if (!std::isfinite(requested) || requested <= 0.f || requested > kStopSpeedM_s) {
		return kStopSpeedM_s;
	}

	return requested;
}

uint8_t Phase5Rollout::releaseReason(const Inputs &inputs, const bool usable_ever_seen)
{
	// Ordered by what the operator would want to hear first: an override is a decision they made, a
	// refusal is the bridge's, and a silence is nobody's.
	if (inputs.manual_override) {
		return REASON_MANUAL_OVERRIDE;
	}

	if (inputs.evidence_received) {
		return REASON_EVIDENCE_INVALID;
	}

	// A rollout that never had usable evidence at all has not *lost* anything, and reporting it as an
	// expiry would send the operator looking for a bridge that was never there in the first place.
	if (!usable_ever_seen) {
		return REASON_AWAITING_EVIDENCE;
	}

	return REASON_EVIDENCE_EXPIRED;
}

Phase5Rollout::Verdict Phase5Rollout::evaluate(const Inputs &inputs, const uint64_t now_us, State &state)
{
	// A latch belongs to the session that produced it, and so does the heading it may have left
	// cached in the wheel controller: clearing the latch is not enough, because the cache outlives
	// the decision that wrote it. A session change therefore converts the latch into a reset that is
	// owed, which is spent on the next cycle this arbiter may publish a release on. Detected here
	// rather than demanded of the caller so that a session change cannot be handled correctly in one
	// call site and not another.
	//
	// A reset that is still being held converts the same way, and for a sharper reason: the new
	// session has no way to finish a hold the old one started, because the hold is ended by the
	// consumer's heartbeat and that outlives the session. Dropping it here would carry the old
	// session's cached heading into the new one un-cleared, which is the failure the hold exists to
	// prevent -- so it becomes an obligation the new session owes and spends on its own first
	// publishable cycle.
	//
	// `neutral_owed` is part of that obligation and not a second one, so it is read here with the
	// other two. It is how a cycle that had no window records what it could not spend, and a session
	// change on the cycle after one is an ordinary disarm during the rollout -- reading only the latch
	// and the hold would drop exactly the obligation the exit path exists to preserve, on the one
	// transition that is guaranteed to follow it. The three are one obligation in three positions, so
	// the carry is the disjunction.
	//
	// A latched fault is the one field that survives the transition, and it survives for the reason
	// it exists: disarm and rearm do not restart `FixedwingAttitudeControl`, so the cache the arbiter
	// could not clear is still there in the next session, and the evidence that it could not be
	// cleared is still the newest evidence there is. Forgetting it here would let the next session
	// re-arm visual steering over a heading this one already failed to clear.
	if (inputs.session_key != state.session_key) {
		const bool owed = state.latched_vision || state.neutral_owed || state.reset_pending;
		const bool faulted = state.cleanup_fault;
		// The spend travels with the obligation, for the reason `State::obligation_started_us` gives:
		// how much the controller has already been sent is a fact about the obligation and not about
		// the session that was sending it, and a session boundary is not a reason to hand the arbiter
		// the allowance over again. Disarm does not restart `FixedwingAttitudeControl`, so this is the
		// same cache and the same obligation, still partly kept.
		const uint64_t obligation_started_us = state.obligation_started_us;
		const uint32_t frames = state.reset_frames;
		state = State{};
		state.session_key = inputs.session_key;
		state.cleanup_fault = faulted;
		state.neutral_owed = owed;

		if (owed) {
			state.obligation_started_us = obligation_started_us;
			state.reset_frames = frames;
		}
	}

	Verdict verdict{};

	const bool session_active = inputs.enabled && inputs.armed && inputs.auto_enabled
				    && inputs.session_valid && inputs.session_matches;
	verdict.session_active = session_active;

	// Whether anything is owed to the wheel controller at all. `latched_vision` counts: a visual
	// heading that was applied may still be sitting in the controller, and nothing has been shown
	// about it yet -- so it is an obligation whether or not a cycle has been found to spend it on.
	const bool obligation_outstanding = state.latched_vision || state.neutral_owed || state.reset_pending;

	// The send bound, measured on the obligation rather than on the epoch. It counts frames that
	// actually became the topic's content, and time since the first of them, so an evaluation cycle
	// the arbiter had no window on costs neither. `reset_frames > 0` guards the window: an obligation
	// that has never been published has no first publish to measure two seconds from.
	const bool bound_spent = obligation_outstanding
				 && (state.reset_frames >= kMaxNeutralFrames
				     || (state.reset_frames > 0 && now_us > state.obligation_started_us
					 && now_us - state.obligation_started_us >= kMaxNeutralWindowUs));

	if (obligation_outstanding && bound_spent) {
		// The bound is gone with the cache still unproven. Publishing stops here rather than
		// continuing: every further neutral would be sent on the same evidence that has already
		// failed, and a wheel held neutral for the rest of the flight is a failure of its own, not a
		// wait. What is left is the truth -- the arbiter does not know whether a visual heading is
		// still in the controller, and it may not hand the wheel a new one on top of a heading it
		// could not clear.
		//
		// The hold and the owed reset are retired with it, because both are statements that a neutral
		// is on its way to the controller and that is no longer true: there is no neutral coming, and
		// a reader told the wheel is neutral-and-owed would be told the one thing that is not the case
		// here, which is that the clear is in progress. What remains is the fault, which is the whole
		// of the truth. `reset_frames` is deliberately left standing: how much was sent before giving
		// up is the measurement the fault is audited by.
		state.cleanup_fault = true;
		state.latched_vision = false;
		state.neutral_owed = false;
		state.reset_pending = false;
		state.reset_alarm = false;
		invalidateResetEpoch(state);
	}

	if (!session_active) {
		// The obligation is carried, not dropped, and this is the whole of the correction: leaving a
		// session is not evidence that the wheel controller cleared itself. It used to be treated as
		// if it were, on the reasoning that the controller clears its own cache when the wheel is not
		// enabled for it -- but that branch needs `fixed_wing_runway_control` to have gone *stale*,
		// and a mode that keeps publishing a heading of NAN keeps it fresh. So the obligation stays
		// until something proves the cache is gone, and the proof is sought first: the publish-free
		// disabled-branch proof below needs no window at all.
		//
		// The latch becomes an obligation rather than disappearing with the session it belonged to.
		// The heading it stands for was written into the wheel controller, and the controller does not
		// have sessions. Cleared either way, because it is a statement about this session's visual
		// authority and that has ended -- a later cycle must not read it back as authority to steer.
		const bool was_latched = state.latched_vision;
		state.latched_vision = false;

		if (was_latched && !state.reset_pending) {
			state.neutral_owed = true;
		}

		state.evidence_usable_seen = false;
		state.dwell_active = false;
		state.dwell_start_us = 0;

		// A cycle that published nothing is not part of any interval a consumption proof could be
		// defined over, so whatever the hold had accumulated stops counting here. The obligation and
		// its frame budget are untouched: neither is a fact about this interval.
		invalidateResetEpoch(state);

		advanceResetAcks(inputs, state, false);

		verdict.owner = OWNER_NATIVE;
		verdict.cleanup_suspended = state.neutral_owed || state.reset_pending;
		verdict.cache_unconfirmed = verdict.cleanup_suspended;
		verdict.cleanup_fault = state.cleanup_fault;
		verdict.neutral_frames_sent = state.reset_frames;
		verdict.reset_pending = state.reset_pending;
		verdict.alarm = state.reset_alarm;
		verdict.reason = state.cleanup_fault ? REASON_CACHE_UNCONFIRMED :
				 verdict.cleanup_suspended ? REASON_CLEANUP_SUSPENDED :
				 !inputs.enabled ? REASON_DISABLED :
				 !inputs.armed ? REASON_NOT_ARMED :
				 !inputs.auto_enabled ? REASON_AUTO_DISABLED :
				 !inputs.session_valid ? REASON_SESSION_INVALID : REASON_SESSION_MISMATCH;
		state.last_reason = verdict.reason;
		return verdict;
	}

	// The stop dwell runs on every authoritative cycle, landed or not, because the disarm approval
	// has to be false the moment the vehicle is not on the ground.
	const uint64_t bound = stopDwellBound(inputs.stop_dwell_us);
	const float stop_speed = stopSpeedBound(inputs.stop_speed_m_s);
	// The measurement the dwell is defined on, named once so that the alarm below and the dwell
	// cannot drift apart: both have to mean the same thing by "the evidence is not there".
	const bool speed_measured = inputs.speed_valid && std::isfinite(inputs.ground_speed_m_s);
	const bool speed_settled = inputs.landed && speed_measured && inputs.ground_speed_m_s < stop_speed;

	if (speed_settled) {
		if (!state.dwell_active) {
			state.dwell_active = true;
			state.dwell_start_us = now_us;
		}

	} else {
		// Every way of losing a valid settled sample restarts the dwell rather than pausing it: a
		// stale sample, a rise above the threshold, leaving the ground. A paused dwell would approve
		// a stop on the strength of measurements that were never taken.
		state.dwell_active = false;
		state.dwell_start_us = 0;
	}

	const uint64_t dwell_elapsed = state.dwell_active ? (now_us - state.dwell_start_us) : 0;
	verdict.stop_dwell_elapsed_us = dwell_elapsed;
	verdict.disarm_ready = state.dwell_active && dwell_elapsed >= bound;
	verdict.defer_disarm = inputs.landed && !verdict.disarm_ready;

	// The deferral above suppresses Commander's own landing auto-disarm. While the sample that the
	// only route out of that suppression is measured on is invalid, the suppression has no way to
	// end, and nothing else in the flight stack says so -- the status topic is a log field, and
	// Commander reads the deferral and drops everything else. Spec criterion 6 requires this case to
	// reach the operator, so it is a condition of the verdict rather than a silence.
	//
	// Keyed on the *loss of the measurement*, not on the criterion being unmet. A rollout still
	// rolling above the threshold is being measured and is simply not a stop yet; alarming on that
	// would fire on every ordinary rollout and make the alarm meaningless. Invalid here means the
	// sample is absent or unusable, which is a state no amount of waiting resolves.
	//
	// Deliberately does not release the deferral: see the header. The remedy is the operator, not a
	// timer.
	verdict.stop_evidence_alarm = verdict.defer_disarm && !speed_measured;

	if (!inputs.landed) {
		verdict.authoritative = false;
		// Pre-landed is native territory: the arbiter is not the authority, and the stock landing
		// publish is left exactly as it was. Dropping the latch here is not the same as clearing the
		// cache it may have written -- `landed` bounces, and a heading latched on the way through
		// touchdown would still be sitting in the wheel controller the next time the vehicle reports
		// itself down. The obligation is carried instead, and spent on the first cycle this arbiter
		// is allowed to publish a release on.
		const bool was_latched = state.latched_vision;
		state.latched_vision = false;

		if (was_latched && !state.reset_pending) {
			state.neutral_owed = true;
		}

		// Leaving the ground ends the interval a hold was accumulating over: a proof that the
		// controller read the neutral has to be about one continuous stretch of the wheel controller
		// seeing it, and this cycle is not part of that stretch. The obligation survives. So does the
		// budget -- see `kMaxNeutralFrames` -- because a rollout that keeps being interrupted has not
		// thereby earned more attempts.
		invalidateResetEpoch(state);
		advanceResetAcks(inputs, state, false);

		state.last_reason = REASON_NOT_LANDED;
		verdict.owner = OWNER_NATIVE;
		verdict.reason = REASON_NOT_LANDED;
		verdict.cleanup_suspended = state.neutral_owed || state.reset_pending;
		verdict.cache_unconfirmed = verdict.cleanup_suspended;
		verdict.cleanup_fault = state.cleanup_fault;
		verdict.neutral_frames_sent = state.reset_frames;
		verdict.reset_pending = state.reset_pending;
		verdict.alarm = state.reset_alarm;
		return verdict;
	}

	// Landed inside a live session: this cycle's wheel-control content is the arbiter's to decide.
	verdict.authoritative = true;

	// Spend the consumer's heartbeat, if there is one, before anything is decided. The heartbeat
	// count runs only on an authoritative cycle: it is evidence that a *read* happened, and a read
	// only says something about the reset if the reset is what the topic carried -- which is what
	// this branch is, since this is the one the arbiter's content is published on. Counting it on a
	// cycle this arbiter does not own would let a landing controller's own publish stand in for the
	// reset. The publish-free disabled-branch proof inside it is spent on every cycle regardless,
	// because that one is about the topic's age rather than its content.
	advanceResetAcks(inputs, state, true);

	// A latched send-bound fault outranks every decision below. The arbiter has spent its whole
	// budget failing to establish that the cached heading is gone, so it publishes the stock native
	// frame and nothing else -- no neutral (the budget for it is gone), no visual heading (there is no
	// evidence that the last one was cleared), and no re-attempt. Everything below is skipped, the
	// disarm approval included: that one is a statement about the vehicle's motion, and continuing to
	// arbitrate a wheel the arbiter can no longer reason about would put a heading back on a
	// controller whose state is unknown.
	if (state.cleanup_fault) {
		state.last_reason = REASON_CACHE_UNCONFIRMED;
		verdict.owner = OWNER_NATIVE;
		verdict.reason = REASON_CACHE_UNCONFIRMED;
		verdict.wheel_enabled = true;
		verdict.wheel_neutral = false;
		verdict.wheel_heading_rad = NAN;
		// Not suspended: suspension is "owed, and waiting for a window to publish on", and there is no
		// longer anything waiting. Reporting both would tell an operator the arbiter is still trying.
		verdict.cleanup_suspended = false;
		verdict.cache_unconfirmed = true;
		verdict.cleanup_fault = true;
		verdict.neutral_frames_sent = state.reset_frames;
		verdict.reset_pending = false;
		verdict.alarm = state.reset_alarm;
		return verdict;
	}

	// Whether a neutral issued on this cycle would actually reach the wheel. The hold below is
	// defined on what the controller was *handed*, so a cycle whose publisher carries its own wheel
	// fields cannot continue the hold -- the interval it was proving is over, and the topic now holds
	// someone else's frame. The obligation is not discharged by that; it is re-attempted on the next
	// cycle that can carry it, and its proof starts again from a new actual publish. The budget is
	// spent either way, so a mode that keeps publishing its own frame cannot buy the arbiter more
	// attempts.
	const bool neutral_sent = neutralWouldBeSent(inputs.publisher);

	if (state.reset_pending && !neutral_sent) {
		invalidateResetEpoch(state);
	}

	// The hold outranks everything below, including a reset that another cycle owed and including
	// fresh evidence. While it lasts the wheel stays neutral -- which is where the reset put it -- so
	// the topic cannot be read without carrying the clear, and the controller cannot be handed a
	// heading it has not yet been talked out of. It is a hold rather than a wait: nothing here
	// measures time, and no rate of the consumer's can end it early. See `kResetAcksNeeded`.
	if (state.reset_pending) {
		verdict.owner = OWNER_NEUTRAL_RESET;
		verdict.reason = state.last_reason;
		applyNeutralWheel(verdict);
		verdict.reset_pending = true;
		verdict.cache_unconfirmed = true;
		verdict.cleanup_suspended = !neutral_sent;
		verdict.neutral_frames_sent = state.reset_frames;
		// The alarm the release was published with, reported for as long as the release lasts. A
		// carried cleanup never alarmed, and a lost heading keeps alarming until the wheel is free.
		verdict.alarm = state.reset_alarm;
		// A hold that could not be published this cycle is a suspension, not a hold: the wheel was
		// handed someone else's frame, so it is not neutral right now and the operator has to be able
		// to see that the clear is in abeyance rather than in progress.
		if (neutral_sent) {
			countNeutralFrame(state, now_us);
		}

		return verdict;
	}

	const bool evidence_usable = inputs.evidence_fresh && inputs.evidence_valid
				     && inputs.evidence_session_matches
				     && std::isfinite(inputs.evidence_heading_rad_ned)
				     && inputs.evidence_heading_rad_ned > -kHeadingLimit_rad
				     && inputs.evidence_heading_rad_ned <= kHeadingLimit_rad;

	if (evidence_usable) {
		state.evidence_usable_seen = true;
	}

	// A reset carried out of an earlier cycle outranks this cycle's evidence. The reset clears a
	// cached heading *and* the wheel controller's integrator, both written by a previous visual
	// cycle; a fresh heading would replace the cache but leave the integrator, so admitting the
	// evidence here would skip the very cleanup the obligation exists to perform. The plan says new
	// evidence must not skip an unfinished cleanup, so the obligation is spent on its own cycle --
	// and, like every reset, held until the controller is seen to have read it -- before the evidence
	// takes the wheel. Reached only when the evidence is usable and the operator has not taken the
	// yaw axis: in every other case the release below already spends it, because there the cycle is a
	// release whether or not anything was owed.
	//
	// The alarm is left clear. It is documented as "usable evidence was lost", and here nothing was
	// lost -- fresh evidence is in hand and actuates one cycle later; the reason token is what tells
	// the operator a carried reset was spent.
	if (evidence_usable && !inputs.manual_override && state.neutral_owed) {
		beginReset(state, now_us, REASON_CLEANUP_OWED, false);
		verdict.owner = OWNER_NEUTRAL_RESET;
		verdict.reason = REASON_CLEANUP_OWED;
		applyNeutralWheel(verdict);
		verdict.neutral_reset_issued = true;
		verdict.reset_pending = true;
		verdict.cache_unconfirmed = true;
		// One obligation, one logical reset -- counted here and on no later cycle. A neutral that did
		// not reach the wheel spends none of the send budget and continues nothing; the reset it began
		// is re-published on the next cycle that can carry it.
		if (neutral_sent) {
			countNeutralFrame(state, now_us);
		}

		verdict.neutral_frames_sent = state.reset_frames;
		verdict.cleanup_suspended = !neutral_sent;
		verdict.alarm = false;
		return verdict;
	}

	if (evidence_usable && !inputs.manual_override) {
		state.latched_vision = true;
		// A finite heading is going back into the controller's cache, so whatever the disabled-branch
		// proof had armed is about a cache that is no longer the one in question. Left set, it would
		// discharge the *new* obligation on a read that happened before this heading existed.
		state.stale_heartbeat_us = 0;
		// And this is where an obligation is *born*, which is why the send budget is started here and
		// not in `beginReset`. A heading that goes into the cache is the thing that has to come out
		// again; the epochs that follow -- releases, exits, session changes -- are all the same
		// obligation being worked on, and they share the one allowance. A heading applied over one
		// that was never cleared is a new entry, so it gets a new allowance, which is the reading that
		// keeps the budget a bound on sending rather than on elapsed flight.
		state.obligation_started_us = 0;
		state.reset_frames = 0;
		state.last_reason = REASON_VISION_ACTIVE;
		verdict.owner = OWNER_VISION;
		verdict.reason = REASON_VISION_ACTIVE;
		verdict.wheel_enabled = true;
		verdict.wheel_neutral = false;
		verdict.wheel_heading_rad = inputs.evidence_heading_rad_ned;
		verdict.vision_authority = true;
		verdict.alarm = false;
		return verdict;
	}

	if (state.latched_vision || state.neutral_owed) {
		// The release. Publishing NAN here instead would preserve the cached visual heading, so this
		// cycle carries the one field that clears it -- and so does every cycle until the controller
		// has been seen to read it, which is what the hold above does. The native NAN publish that
		// captures the current yaw is the first cycle after the hold ends.
		beginReset(state, now_us, releaseReason(inputs, state.evidence_usable_seen), true);
		verdict.owner = OWNER_NEUTRAL_RESET;
		verdict.reason = state.last_reason;
		applyNeutralWheel(verdict);
		verdict.neutral_reset_issued = true;
		verdict.reset_pending = true;
		verdict.cache_unconfirmed = true;

		if (neutral_sent) {
			countNeutralFrame(state, now_us);
		}

		verdict.neutral_frames_sent = state.reset_frames;
		verdict.cleanup_suspended = !neutral_sent;
		verdict.alarm = true;
		return verdict;
	}

	// Native rollout. Native is not a failure, so a rollout that never had usable evidence is not an
	// alarm; one that had it and lost it is, for as long as the loss lasts.
	state.last_reason = releaseReason(inputs, state.evidence_usable_seen);
	verdict.owner = OWNER_NATIVE;
	verdict.reason = state.last_reason;
	verdict.wheel_enabled = true;
	verdict.wheel_neutral = false;
	verdict.wheel_heading_rad = NAN;
	verdict.alarm = state.evidence_usable_seen;
	return verdict;
}

bool Phase5Rollout::arbiterOwnsWheelContent(const Verdict &verdict, const WheelPublisher publisher)
{
	// The verdict's own willingness, qualified by whether the controller about to publish carries it.
	// The two are one question only in the rollout window; the landing controllers apply the verdict
	// into their own frame, so for them the answer is the verdict's, and the takeoff controllers
	// publish wheel fields of their own without ever reading it, so for them the answer is no
	// whatever the verdict says. `PUBLISHER_ELSEWHERE` publishes nothing at all.
	//
	// Spelled as the two publishers that do carry it rather than as the two that do not, so a
	// publisher added later is refused until it is deliberately taught to apply the verdict.
	return verdict.authoritative
	       && (publisher == PUBLISHER_NONE || publisher == PUBLISHER_LANDING);
}

bool Phase5Rollout::wheelPublishAllowed(const Verdict &verdict, const WheelPublisher publisher)
{
	// "Nobody else published" and "the arbiter is the authority" are both required, and neither
	// implies the other: pre-landed the verdict is not authoritative while a controller still
	// publishes, and through a takeoff ground roll the verdict *is* authoritative because the land
	// detector forces `landed` true, while the takeoff controller is the one publishing.
	//
	// Written as ownership plus the window: in the window the two are the same condition, and stating
	// it that way is what keeps this gate and the ownership the caller reports from drifting apart.
	return publisher == PUBLISHER_NONE && arbiterOwnsWheelContent(verdict, publisher);
}

const char *Phase5Rollout::ownerToken(const Owner owner)
{
	switch (owner) {
	case OWNER_NATIVE:
		return "native";

	case OWNER_VISION:
		return "vision";

	case OWNER_NEUTRAL_RESET:
		return "neutral_reset";
	}

	return "unknown";
}

const char *Phase5Rollout::reasonToken(const uint8_t reason)
{
	switch (reason) {
	case REASON_NONE:
		return "none";

	case REASON_DISABLED:
		return "disabled";

	case REASON_NOT_ARMED:
		return "not_armed";

	case REASON_AUTO_DISABLED:
		return "auto_disabled";

	case REASON_SESSION_INVALID:
		return "session_invalid";

	case REASON_SESSION_MISMATCH:
		return "session_mismatch";

	case REASON_NOT_LANDED:
		return "not_landed";

	case REASON_VISION_ACTIVE:
		return "vision_active";

	case REASON_MANUAL_OVERRIDE:
		return "manual_override";

	case REASON_EVIDENCE_INVALID:
		return "evidence_invalid";

	case REASON_EVIDENCE_EXPIRED:
		return "evidence_expired";

	case REASON_AWAITING_EVIDENCE:
		return "awaiting_evidence";

	case REASON_CLEANUP_OWED:
		return "cleanup_owed";

	case REASON_CLEANUP_SUSPENDED:
		return "cleanup_suspended";

	case REASON_CACHE_UNCONFIRMED:
		return "cache_unconfirmed";
	}

	return "unknown";
}

const char *Phase5Rollout::reasonText(const uint8_t reason)
{
	switch (reason) {
	case REASON_NONE:
		return "no Phase 5 rollout condition";

	case REASON_DISABLED:
		return "Phase 5 rollout arbitration is disabled; native landing steering is in force";

	case REASON_NOT_ARMED:
		return "the vehicle is not armed; nothing is arbitrated";

	case REASON_AUTO_DISABLED:
		return "no automatic landing controller is running; nothing is arbitrated";

	case REASON_SESSION_INVALID:
		return "the landing session record no longer attests this flight; native steering is in force";

	case REASON_SESSION_MISMATCH:
		return "the landing session is not the one the visual evidence is bound to; native steering is in force";

	case REASON_NOT_LANDED:
		return "the vehicle is not landed; native PX4 owns the wheel";

	case REASON_VISION_ACTIVE:
		return "fresh valid visual heading evidence is steering the rollout";

	case REASON_MANUAL_OVERRIDE:
		return "the operator took the yaw axis; the cached visual heading was released";

	case REASON_EVIDENCE_INVALID:
		return "post-landing heading evidence was rejected; the cached visual heading was released";

	case REASON_EVIDENCE_EXPIRED:
		return "post-landing heading evidence expired; the cached visual heading was released";

	case REASON_AWAITING_EVIDENCE:
		return "post-landing: no usable heading evidence has arrived; native rollout steering is in force";

	case REASON_CLEANUP_OWED:
		return "a wheel reset owed by an earlier visual cycle was spent before new evidence could take the wheel";

	case REASON_CLEANUP_SUSPENDED:
		return "a cached visual heading has not been cleared and this cycle had no window to clear it on; "
		       "native steering is in force and the cleanup is still owed";

	case REASON_CACHE_UNCONFIRMED:
		return "a cached visual heading could not be proven cleared; visual steering is refused until an "
		       "operator resolves it";
	}

	return "unknown Phase 5 rollout condition";
}

} // namespace runwaytakeoff

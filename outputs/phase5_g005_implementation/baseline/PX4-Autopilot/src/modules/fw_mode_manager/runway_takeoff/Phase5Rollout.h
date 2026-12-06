/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 ****************************************************************************/
#pragma once

// Phase 5 landing rollout: who steers the nose wheel after the vehicle is on the ground, and when
// PX4 is allowed to disarm.
//
// Phase 3 owns the nose wheel from the ground-alignment gate through the takeoff handoff, and the
// native landing controller owns it from the flare until touchdown. Nothing owns it *after*
// touchdown: `control_auto_landing_straight()` / `control_auto_landing_circular()` publish
// `wheel_steering_enabled = true` with `wheel_steering_heading_rad = NAN`, and NAN is defined to
// preserve the attitude controller's cached setpoint rather than clear it. A visual heading that was
// latched before or during the approach therefore keeps driving the wheel through the whole rollout,
// with no freshness check, no session check, and no way for the operator to see that it is happening.
//
// This type is the arbiter for that window. It is deliberately *not* a second steering law: it does
// not compute a heading. It decides which of three existing things is allowed to reach the unchanged
// `FixedwingAttitudeControl` wheel controller, and it expresses that decision in the fields that
// controller already reads.
//
// Four properties are load-bearing, and each is a place where a plausible simplification is unsafe:
//
//   * **The authority boundary is PX4's own landed estimate, not wheel contact.** `landed` comes from
//     `vehicle_land_detected`; the policy is written against what PX4 believes, because that is what
//     the rest of the flight stack acts on. Treating it as a physical contact measurement would mean
//     inventing a sensor this policy does not have.
//
//   * **A release is a state, not a pulse, and it ends on evidence of consumption.** `wheel_steering_
//     heading_rad = NAN` alone preserves whatever was cached, so dropping visual authority by
//     publishing NAN would leave the cached visual heading actuating. The only clearing mechanism in
//     the tree is `wheel_steering_neutral = true`, which resets the controller integrator and clears
//     the cached setpoint. But `fixed_wing_runway_control` is a latest-value topic and the wheel
//     controller reads it on a schedule of its own, so a single cycle carrying that field can pass
//     without ever being read -- and the heading it exists to clear then survives into the native NAN
//     publish, which preserves a cached setpoint rather than clearing it. So the reset is held: every
//     cycle until the controller has been *seen* to read it carries the neutral again, and nothing
//     else -- not the native NAN publish, not fresh evidence -- may take the wheel before that. The
//     verdict separates the two facts a caller needs: `neutral_reset_issued` is true on the release
//     itself and on no later cycle (a release is counted once), while `reset_pending` is true for
//     every cycle the hold lasts, the release included.
//
//   * **Native fallback is not a failure.** A rollout that never had usable visual evidence is the
//     ordinary case, and it is reported as `OWNER_NATIVE` with no alarm: alarming on it would make
//     the alarm meaningless for the case that does matter, which is losing evidence that was working.
//
//   * **An unverified stop is not a stop.** The disarm approval is a dwell on *valid* PX4 ground
//     speed, and every way of losing that validity -- a stale sample, a rise back above the
//     threshold, leaving the ground, a session change -- restarts the dwell rather than pausing it.
//     A policy that merely stopped the clock when the sample went stale would approve a disarm on the
//     strength of measurements that were never taken.
//
// The type is deliberately free of PX4 headers, like its neighbours: the whole policy above is
// executed on the host by `test/phase5_rollout_snapshot_test.py` rather than only read out of the
// mode manager that drives it. `FixedWingModeManager` adapts uORB topics to `Inputs`, owns a `State`,
// and publishes the fields of the returned `Verdict`; nothing else decides any of it.

#include <cmath>
#include <cstdint>

namespace runwaytakeoff
{

class Phase5Rollout
{
public:
	// Who is steering the nose wheel this cycle. `OWNER_NEUTRAL_RESET` is not a steady state: it is
	// the reset that clears the cached wheel heading, held until the controller is seen to read it,
	// and it exists as a named owner so a caller that logs the owner cannot report a release as if it
	// were native steering.
	enum Owner : uint8_t {
		OWNER_NATIVE = 0,         // native PX4 landing/rollout steering, exactly as before Phase 5
		OWNER_VISION = 1,         // fresh Phase 3-style heading evidence is actuating
		OWNER_NEUTRAL_RESET = 2,  // the reset holding the cleared wheel heading out of the controller
	};

	enum Reason : uint8_t {
		REASON_NONE = 0,
		REASON_DISABLED = 1,             // P5R_EN off: the stock landing path is untouched
		REASON_NOT_ARMED = 2,
		REASON_AUTO_DISABLED = 3,        // not in a mode that runs the landing controller
		REASON_SESSION_INVALID = 4,      // the session record does not attest this flight
		REASON_SESSION_MISMATCH = 5,     // the record is not the one the evidence is bound to
		REASON_NOT_LANDED = 6,           // pre-landed: native PX4 owns the wheel
		REASON_VISION_ACTIVE = 7,        // fresh valid evidence is actuating
		REASON_MANUAL_OVERRIDE = 8,      // the operator took the yaw axis
		REASON_EVIDENCE_INVALID = 9,     // post-landed, the request that arrived was rejected
		REASON_EVIDENCE_EXPIRED = 10,    // post-landed, valid evidence went stale
		REASON_AWAITING_EVIDENCE = 11,   // post-landed, nothing usable has arrived yet
		REASON_CLEANUP_OWED = 12,        // a carried reset was spent before evidence could take the wheel
		REASON_CLEANUP_SUSPENDED = 13,   // a reset is owed and this cycle had no window to publish it on
		REASON_CACHE_UNCONFIRMED = 14,   // the cached heading could not be proven gone; vision is refused
	};

	// Which existing controller published `fixed_wing_runway_control` on a cycle. The topic has
	// exactly one publisher -- `fw_mode_manager` -- and every one of its publish sites lives inside a
	// controller reached through the mode dispatch, so exactly one of them runs per cycle and a second
	// publish from the arbiter's own path would make two writers in the same cycle. Naming the fact
	// once is what lets the gate below and its caller agree about which cycles are still unowned.
	//
	// `PUBLISHER_NONE` is not "a controller is missing": it is the post-landing rollout window, the
	// one mode in which no controller publishes and the arbiter is therefore the thing that owns the
	// wheel. `PUBLISHER_ELSEWHERE` is the value that keeps the gate fail-closed -- a mode with no
	// publisher that is nonetheless *not* this arbiter's window. Collapsing the two would make every
	// unenumerated mode publishable by default, which is the same as having no gate at all.
	enum WheelPublisher : uint8_t {
		PUBLISHER_NONE = 0,       // the post-landing rollout window: no controller published this cycle
		PUBLISHER_TAKEOFF = 1,    // control_auto_takeoff() / control_auto_takeoff_no_nav()
		PUBLISHER_LANDING = 2,    // control_auto_landing_straight() / control_auto_landing_circular()
		PUBLISHER_ELSEWHERE = 3,  // a mode with no publisher that is not the rollout window
	};

	// The stop speed and dwell the disarm approval is measured against. Both are parameters
	// (`P5R_STOP_SPD`, `P5R_STOP_DWELL`) and both are *monotone*: the parameter may only make the
	// stop criterion stricter, never looser. A threshold raised above 0.3 m/s or a window shortened
	// below 3 s would approve a disarm on motion the plan requires to be observed as a stop, so those
	// values are replaced by the plan's own rather than trusted. A safety knob that can be turned
	// down is not a safety knob.
	static constexpr float kStopSpeedM_s = 0.3f;
	static constexpr uint64_t kDefaultStopDwellUs = 3'000'000;
	static constexpr uint64_t kMaxStopDwellUs = 600'000'000;

	// The closed heading interval the evidence has to land in. Spelled out rather than taken from
	// `M_PI`, because this file is compiled by the host suites as well as by the firmware and must
	// not depend on a platform's math header exposing the macro.
	static constexpr float kHeadingLimit_rad = 3.14159265358979323846f;

	// How many consumer heartbeats, each strictly newer than the last and than the reset's own
	// publish, end a reset. Two, and not one, because the topic is latest-value: a heartbeat published
	// after the reset is not the same fact as a *read* after it, since the controller may have read
	// the previous content and published the heartbeat afterwards. The second heartbeat's read begins
	// after the first heartbeat was published, and the first was published after the reset was stamped;
	// so the second read saw the neutral. That is a proof of consumption rather than a bet on the
	// consumer's rate, which is the difference between this and a timeout.
	static constexpr uint8_t kResetAcksNeeded = 2;

	// The bound on active sending, per logical cleanup obligation: at most this many *actual final*
	// neutral frames, or this long from the obligation's first actual publish, whichever comes first.
	// A hold that is still going after either bound is not waiting for a read, it is waiting for a
	// controller that is not going to read -- and a wheel held neutral forever is its own failure.
	// Evaluation cycles the arbiter could not publish on are not counted: they send nothing, so they
	// cost the controller nothing.
	static constexpr uint32_t kMaxNeutralFrames = 100;
	static constexpr uint64_t kMaxNeutralWindowUs = 2'000'000;

	// The attitude controller's own freshness bound on `fixed_wing_runway_control`
	// (`hrt_elapsed_time(&runway_control.timestamp) < 1_s`). It is the second, publish-free route to
	// proving the cached heading is gone: once the topic has been stale for this long, the consumer's
	// *disabled* branch is the only one it can take, and that branch resets the integrator and clears
	// the cached setpoint itself. Mirrored here rather than taken from the consumer, because the
	// arbiter is compiled without PX4 headers and because this is a contract between the two, not a
	// private constant of the reader.
	static constexpr uint64_t kRunwayControlFreshnessUs = 1'000'000;

	struct Inputs {
		bool enabled{false};       // P5R_EN
		bool armed{false};
		bool auto_enabled{false};  // the mode that runs the landing controller is selected

		// PX4's own authority boundary. Never a substitute for a contact measurement.
		bool landed{false};

		// The landing-session record. `session_valid` is the record attesting this flight at all;
		// `session_matches` is it being the session the evidence is bound to. Kept separate so the
		// verdict can name which one failed.
		bool session_valid{false};
		bool session_matches{false};

		// `session_key` is the identity the latch belongs to (the armed-session id). A change clears
		// everything the previous session latched: a latch is not transferable between flights.
		uint64_t session_key{0};

		// Fresh Phase 3-style heading evidence, already converted to a PX4 NED ground heading by the
		// unchanged Phase 3 path. `evidence_received` is "a request arrived this cycle", which is what
		// separates "the bridge went quiet" from "the bridge is sending and being refused" in the
		// operator-facing reason.
		bool evidence_received{false};
		bool evidence_fresh{false};
		bool evidence_valid{false};
		bool evidence_session_matches{false};
		float evidence_heading_rad_ned{NAN};

		// The operator has taken the yaw axis. Not an exit from the session: the rollout keeps being
		// arbitrated, but visual authority is released.
		bool manual_override{false};

		// Post-landing ground speed, PX4-estimated. `speed_valid` is the estimator's own validity.
		bool speed_valid{false};
		float ground_speed_m_s{NAN};

		// The stop criterion. Each is clamped to the plan's own value by `stopSpeedBound` /
		// `stopDwellBound` inside `evaluate`, so a caller cannot loosen either one by passing a value.
		float stop_speed_m_s{kStopSpeedM_s};
		uint64_t stop_dwell_us{kDefaultStopDwellUs};

		// The wheel controller's own heartbeat: the timestamp of the newest `landing_gear_wheel`
		// publication the caller has seen, zero when it has seen none. That topic has exactly one
		// publisher -- `FixedwingAttitudeControl` -- which writes it once per one of its own cycles, so
		// a strictly newer stamp is a completed read of whatever `fixed_wing_runway_control` held when
		// that cycle began. It is the only evidence this arbiter can have that a reset it published
		// was actually consumed; see `kResetAcksNeeded`.
		//
		// Zero means "never seen", and it holds the reset rather than ending it. That is the direction
		// that fails closed: a hold is the wheel neutral, which is the state the reset exists to reach
		// anyway, while a reset ended on no evidence is the stale cached heading this whole type is
		// here to prevent.
		uint64_t wheel_consumer_heartbeat_us{0};

		// Which controller is publishing `fixed_wing_runway_control` on the cycle being evaluated.
		// Only two of the four values carry the verdict into the topic -- the rollout window, where
		// the caller publishes the verdict itself, and the landing controllers, which apply it into
		// their own frame. On the other two the arbiter's content never reaches the wheel, so a
		// neutral it "issued" there was not sent and must not be counted against the send bound.
		//
		// Defaulted to the rollout window, which is the only cycle on which `evaluate` is the whole
		// story and the only one a caller with no mode dispatch can be modelling. The manager never
		// relies on the default: `phase5_rollout_wheel_publisher()` is exhaustive and answers
		// `PUBLISHER_ELSEWHERE` for anything it does not recognise.
		WheelPublisher publisher{PUBLISHER_NONE};

		// The stamp of the newest `fixed_wing_runway_control` frame this manager has published, from
		// any of its publish sites, or zero when it has published none. It is what the consumer's own
		// freshness test is measured against, so the arbiter can tell when the topic has gone stale
		// enough that the consumer must have taken its disabled branch. See
		// `kRunwayControlFreshnessUs`.
		uint64_t last_wheel_publish_us{0};
	};

	// The caller-owned latch. Everything in it is set by `evaluate()` and survives between cycles;
	// the caller assigns a default one exactly when it wants the rollout forgotten. A session change
	// is detected from `Inputs::session_key` and clears it without the caller having to remember.
	struct State {
		uint64_t session_key{0};
		bool latched_vision{false};      // a visual heading has been applied and may be cached
		// A reset cycle is owed but could not be spent yet, because the cycle it was owed on was not
		// one this arbiter was allowed to publish a release on. Carried rather than dropped: the
		// cached heading it exists to clear does not go away by being ignored, and discharging it on
		// the next publishable cycle is what keeps a heading from one session from surviving into
		// the next one.
		bool neutral_owed{false};
		// The reset the release published has not been seen to be consumed yet, so it is being held.
		// The whole hold is these four fields: when it started (which is also the stamp the reset was
		// published with), how many heartbeats have counted towards it, the newest of them, and the
		// alarm the release was published with, which the hold reports unchanged.
		bool reset_pending{false};
		uint64_t reset_started_us{0};
		uint64_t reset_ack_us{0};
		uint8_t reset_acks{0};
		bool reset_alarm{false};

		// The send bound, per obligation rather than per epoch. `obligation_started_us` is the stamp
		// of the obligation's *first* actual neutral publish and `reset_frames` counts the actual
		// final neutral frames since. Neither is rewound when an epoch is invalidated -- how much the
		// controller has already been sent is a fact about the obligation, and restarting the count
		// on the next safe window is exactly the unbounded sending the bound exists to stop.
		uint64_t obligation_started_us{0};
		uint32_t reset_frames{0};

		// The send bound ran out without the cache being proven gone. Latched, and the one state the
		// arbiter does not leave on its own: cleanup publishing stops, new visual authority is refused
		// and the operator is told. It is deliberately not cleared by the disabled-branch proof either
		// -- once the arbiter has spent its whole budget failing to talk to the wheel controller,
		// handing the wheel back on a later observation is a claim about a controller whose behaviour
		// over the interval is not accounted for. See `kMaxNeutralFrames`.
		bool cleanup_fault{false};

		// The publish-free proof's arm. A heartbeat stamped when the topic was already past the
		// consumer's freshness bound does not by itself prove anything -- the read behind a heartbeat
		// began before the heartbeat was stamped, so that read could still have been inside the bound.
		// It is the *next* heartbeat, strictly later, that proves a read began after the topic had
		// gone stale, and that read is the one that takes the disabled branch. Held per obligation
		// like the send budget, and cleared with it.
		uint64_t stale_heartbeat_us{0};

		bool evidence_usable_seen{false};// usable evidence was actuated at least once this session
		bool dwell_active{false};
		uint64_t dwell_start_us{0};
		uint32_t reset_cycles{0};        // diagnostic: how many releases this rollout has cost
		uint8_t last_reason{REASON_NONE};
	};

	struct Verdict {
		// The rollout arbitration is in force for this flight: the feature is on, the vehicle is armed
		// in an automatic mode, and the session record attests it. This is the scope the Commander
		// disarm deferral is bound to, and it is *not* the same question as who owns the wheel --
		// pre-landed, the session is live while native PX4 still owns the wheel.
		bool session_active{false};

		// True when this arbiter owns the content of the wheel-control publish this cycle. When it is
		// false the caller must publish its stock landing fields, byte for byte, unchanged.
		//
		// It says "this arbiter is willing to own the cycle", not "this arbiter's content reached the
		// topic": the arbiter is asked before the controller for the cycle has published, so it cannot
		// know which one ran. `arbiterOwnsWheelContent()` composes this flag with that publisher, and
		// it -- not this field -- is what a status topic may report as the ownership.
		bool authoritative{false};

		Owner owner{OWNER_NATIVE};
		uint8_t reason{REASON_NONE};

		// The fields the caller copies into `fixed_wing_runway_control`. Only meaningful when
		// `authoritative` is true.
		bool wheel_enabled{false};
		bool wheel_neutral{false};
		float wheel_heading_rad{NAN};

		bool vision_authority{false};     // evidence is actuating on this cycle

		// This cycle is the release: the first cycle of a reset, and the only one a release is counted
		// on. `reset_cycles` counts these, so a release that then has to be held still counts once.
		bool neutral_reset_issued{false};

		// The release is being held because the wheel controller has not yet been seen to read it.
		// True on the release cycle too, and on every cycle after it until `kResetAcksNeeded`
		// heartbeats newer than the release have been observed. A caller asking whether the wheel may
		// take a heading again has to ask this rather than `neutral_reset_issued`: while it is true the
		// cached visual heading may still be in the controller, and a NAN publish would preserve it.
		bool reset_pending{false};

		// A cleanup obligation exists and this cycle had no window to publish it on -- the arbiter is
		// not the authority, the mode is one that publishes its own wheel fields, or the operator has
		// the yaw stick. The obligation is *carried*, not dropped: nothing has been proven about the
		// cached heading, and pretending otherwise is how a heading from one flight survives into the
		// next. Reported so a reader can tell "the release is holding" from "the release is stuck".
		bool cleanup_suspended{false};

		// The cached visual heading is not proven gone. True for every cycle an obligation is
		// outstanding, published or not, and while the send-bound fault is latched. New visual
		// authority is refused for as long as it holds: the arbiter may not hand the wheel a fresh
		// heading while it cannot show that the previous one was cleared.
		bool cache_unconfirmed{false};

		// The send bound ran out with the cache still unproven, so cleanup publishing has stopped and
		// the state will not clear itself. Severe, and separate from `alarm`: that one is about losing
		// evidence, this one is about a wheel controller the arbiter can no longer talk to. Only an
		// operator can end it, and the acceptance criteria are not met while it stands.
		bool cleanup_fault{false};

		// How many actual final neutral frames this obligation has cost so far. Reported so the bound
		// is auditable rather than trusted; it counts frames that reached the wheel, so an evaluation
		// cycle with no window does not advance it.
		uint32_t neutral_frames_sent{0};

		bool alarm{false};                // usable evidence was lost: report it to the operator

		// The stop criterion cannot be measured this cycle: a live session is holding the disarm
		// deferral below, and the ground-speed sample the only way out of that deferral is defined on
		// is not valid. Its own field rather than folded into `alarm` above, because the two are
		// different subjects with different remedies -- `alarm` is about visual heading evidence, and
		// an operator told only "alarm" could not tell which of the two to go and look at.
		//
		// It reports a condition, not a remedy. It does not release the deferral and it is not a
		// timeout: handing the decision back to Commander's landed-only timer would disarm an aircraft
		// whose stop was never measured, which is the outcome the plan's "never timer-only Phase5
		// disarm" forbids. Raising it to the operator is the caller's job; this field is the condition
		// the caller raises on.
		bool stop_evidence_alarm{false};

		// The disarm approval. `defer_disarm` is the request to Commander to hold its landing
		// auto-disarm; `disarm_ready` is the approval, and is only ever true after the dwell has run
		// out on continuously valid speed samples.
		bool defer_disarm{false};
		bool disarm_ready{false};
		uint64_t stop_dwell_elapsed_us{0};
	};

	// Evaluate one cycle. `state` carries the latch across cycles and is updated in place.
	static Verdict evaluate(const Inputs &inputs, uint64_t now_us, State &state);

	// True when this cycle's wheel-control content is the arbiter's -- the question a published
	// ownership has to answer, and the one `authoritative` alone cannot. Of the four publishers, two
	// carry the verdict into `fixed_wing_runway_control` and two do not:
	//
	//   * `PUBLISHER_NONE` (the rollout window): the caller publishes the verdict itself, so the
	//     arbiter's content is what reaches the controller whenever `authoritative` holds.
	//
	//   * `PUBLISHER_LANDING`: the landing controllers apply the verdict into their own frame before
	//     publishing it, so the content is the arbiter's here too, even though the caller's own
	//     publisher must stay out of the cycle.
	//
	//   * `PUBLISHER_TAKEOFF`: the takeoff controllers publish their own wheel fields and never
	//     consult the verdict. `landed` is *forced* true through the early takeoff phase by
	//     `FixedwingLandDetector`, so the arbiter is `authoritative` there while its content is
	//     nevertheless not what the wheel controller was handed.
	//
	//   * `PUBLISHER_ELSEWHERE`: no controller published this topic and the caller's publisher is
	//     refused, so nothing of the arbiter's reached the wheel either.
	//
	// Separate from `wheelPublishAllowed` because the two answer different questions about the same
	// cycle -- "may the caller publish" and "did the arbiter's content reach the controller" -- and
	// they disagree in exactly the landing mode, where the caller must not publish and the arbiter's
	// content is nonetheless the one actuating.
	static bool arbiterOwnsWheelContent(const Verdict &verdict, WheelPublisher publisher);

	// True when this cycle is one the arbiter may publish the wheel fields on. Two conditions, each
	// a way a plausible simplification would be unsafe:
	//
	//   * `authoritative` must hold. It already carries P5R_EN, armed, an automatic mode, a live
	//     session and PX4's own landed estimate, so this is not a second copy of that decision.
	//
	//   * No other controller may have published this cycle, *and* the mode must be the rollout
	//     window. This is the condition that keeps a takeoff ground roll safe, and it is not
	//     redundant with the one above: `landed` is *forced* true through the early takeoff phase by
	//     `FixedwingLandDetector`, so `authoritative` is true there too, and a publisher gated on the
	//     verdict alone would overwrite the takeoff state machine's own frame. It is keyed on who
	//     published rather than on a list of forbidden modes so that a mode added later cannot
	//     silently become a second writer -- and `PUBLISHER_ELSEWHERE` is what makes that true for a
	//     mode the caller does not know about, rather than only for the modes it thought of.
	//
	// Written in terms of `arbiterOwnsWheelContent` plus the window, so that what this gate permits
	// and what the caller reports as its ownership cannot come apart.
	static bool wheelPublishAllowed(const Verdict &verdict, WheelPublisher publisher);

	static const char *ownerToken(Owner owner);
	static const char *reasonToken(uint8_t reason);
	static const char *reasonText(uint8_t reason);

	// The dwell the approval is measured against, with an out-of-range parameter replaced by the
	// default rather than trusted. Public so the published status can report the bound that was
	// actually applied rather than the raw parameter, which is not the same number when the
	// parameter is unset.
	static uint64_t stopDwellBound(uint64_t requested);

	// The stop speed, with a value that would loosen the criterion replaced by the plan's own. Non-
	// finite and non-positive values are clamped for the same reason: `ground_speed < NaN` is false,
	// so an unset threshold would silently stop the dwell from ever running.
	static float stopSpeedBound(float requested);

	// --- the Commander's side of the same contract -------------------------------------------
	//
	// Commander holds the landing auto-disarm while a Phase 5 session is asking for it, and the
	// asking happens over the status topic. That makes the *reading* of the request part of this
	// contract, not the reader's private business: whether a stale topic, a foreign protocol or a
	// missing publisher counts as "still asking" has to be decided in one place, and the answer has
	// to be "no" for all three. It lives here rather than in Commander so that it can be executed on
	// the host instead of only read, which is where every other Phase 5 policy is verified.
	//
	// `kStatusProtocolVersion` mirrors `Phase5RolloutStatus.msg`'s `PROTOCOL_VERSION`; the snapshot
	// suite asserts the two are equal, because a mismatch would silently stop the deferral.
	static constexpr uint16_t kStatusProtocolVersion = 1;
	static constexpr uint64_t kStatusMaxAgeUs = 500'000;

	// The fields of the published status the deferral decision needs. A view rather than the message,
	// so this stays free of uORB and the caller does the copying.
	struct StatusView {
		bool received{false};        // a message was actually read this cycle
		uint64_t timestamp{0};       // the publisher's own timestamp, in the same epoch as `now_us`
		uint16_t protocol_version{0};
		bool session_active{false};
		bool disarm_ready{false};
		bool defer_disarm{false};
	};

	// True while an accepted Phase 5 session is asking for the landing auto-disarm to be held.
	// Fails closed on every way of not knowing: no topic, a publisher that stopped, a message from a
	// build that speaks a different contract.
	//
	// The freshness bound catches a publisher that *stopped* and nothing else. It is not a bound on
	// how long a live session may hold the suppression: the publisher is the mode manager, which
	// re-stamps the topic every cycle, so a reader sees the age of one cycle rather than of the
	// request. A session that is alive and asking holds the suppression for as long as it asks, which
	// is why the condition that can make it ask forever -- a stop criterion with no valid speed to
	// measure -- has to reach the operator rather than rely on a timeout. See
	// `Verdict::stop_evidence_alarm`.
	//
	// Defined in the header rather than in the .cpp, so that reading the request costs its reader
	// nothing but this include. Commander has no other use for the runway_takeoff library, and the
	// reason it can take this header without taking that library is the same reason the rest of this
	// type is verifiable on the host: no PX4 headers, no uORB, no state.
	static constexpr bool deferLandingDisarm(const StatusView &status, const uint64_t now_us,
			const uint64_t max_age_us = kStatusMaxAgeUs)
	{
		// Every branch here is a "no". The deferral suppresses a safety behaviour the vehicle would
		// otherwise perform, so the only thing that may switch it on is a request this build can fully
		// account for. Anything else -- a topic nobody published, a publisher that stopped, a protocol
		// from a different build -- is indistinguishable from "nothing is asking".
		if (!status.received || status.protocol_version != kStatusProtocolVersion) {
			return false;
		}

		// A timestamp in the future is not freshness: it means the publisher's clock and this one are
		// not the same clock, and no age can be inferred from it.
		if (status.timestamp == 0 || now_us < status.timestamp
		    || now_us - status.timestamp > max_age_us) {
			return false;
		}

		// The session's own verdict decides the rest. A session that has approved the disarm is no
		// longer asking for it to be held, and a session that is not live has no standing to ask.
		if (!status.session_active || status.disarm_ready) {
			return false;
		}

		return status.defer_disarm;
	}

private:
	// The release reason, in the order the operator would want to hear it. `usable_ever_seen` is the
	// state's own record of whether this session ever actuated on evidence, and it is what separates
	// "the bridge went quiet" from "no bridge was ever heard from" -- two conditions with the same
	// empty inputs and completely different causes.
	static uint8_t releaseReason(const Inputs &inputs, bool usable_ever_seen);

	// Publish a reset: clear the latch, record the obligation as one being held, and count the
	// release. `now_us` is the stamp the caller publishes the reset under, which is what the
	// heartbeats that end the hold are compared against.
	static void beginReset(State &state, uint64_t now_us, uint8_t reason, bool alarm);

	// Charge one actual final neutral frame to the obligation in progress, stamping the window's
	// start on the first of them. Called only where the neutral really reached the wheel.
	static void countNeutralFrame(State &state, uint64_t now_us);

	// Drop the accumulated consumption evidence without discharging the obligation. Used on every
	// cycle that breaks the continuity the proof is defined over: a foreign publish, a mode or landed
	// change, the arbiter losing its window, the operator taking the stick.
	static void invalidateResetEpoch(State &state);

	// Spend one heartbeat towards the pending reset, and end the hold on the last one it needs. A
	// heartbeat that is not strictly newer than the reset, or not strictly newer than the last one
	// counted, is not spent: the caller may read the same sample on two of its cycles, and one read
	// of the neutral is not two.
	//
	// Also recognises the second, publish-free proof: a heartbeat taken while `fixed_wing_runway_
	// control` had already gone stale past the consumer's own freshness bound, which forces the
	// consumer down its disabled branch -- the one that resets the integrator and clears the cached
	// setpoint without any help from this arbiter. That proof does not depend on what the topic
	// carried, so it is spent on every cycle; the heartbeat count above is spent only on a cycle the
	// arbiter owns, because a read only says something about the reset when the reset is what the
	// topic held. Returns true when the cache is proven clear.
	static bool advanceResetAcks(const Inputs &inputs, State &state, bool authoritative);

	// True when a neutral issued on this cycle would actually become the final content of
	// `fixed_wing_runway_control`. The two publishers that carry the verdict do; the takeoff
	// controllers publish wheel fields of their own and never read it, and a mode with no publisher
	// that is not the rollout window leaves the caller's publisher refused, so on both of those the
	// neutral is issued and never sent.
	static bool neutralWouldBeSent(WheelPublisher publisher);
};

} // namespace runwaytakeoff

#!/usr/bin/env python3
"""Two questions the six earlier rounds did not ask: *ordered* samples, and a *readable* stop.

The seventh review names two gaps, and they are on opposite sides of the same handshake. The rollout
decides the dwell; the Commander decides whether to act on it. Rounds 1-6 pinned the boundary between
them -- the continuity of the interval the dwell is charged for, and the re-validation of the stop the
approval rests on -- and both of those turned out to be statements about a *set* of samples rather than
an ordered sequence of them, and about a stop the publisher had described rather than one this side
could read. Each finding is measured here by removing its correction and naming the checks that have to
notice.

  26. **A sample stamp that walks backwards (finding R2).** `sample_time_regressed` is removed and the
      chain test goes back to round 6's shape -- activity and the coverage bound, with nothing about
      the order of the stamps. A dwell then keeps its start across a stamp that moved back, and the
      following cycles are charged against an interval that never existed: `disarm_ready = 1`,
      `stop_dwell_elapsed_us = 3000000` on a sample the dwell had already consumed 100 ms *later*.
      The three rollout checks written for the rule and the Commander check that feeds a regressed
      readiness through the production acceptance policy have to go red. The *equal*-stamp check has
      to stay green, and that is the point of running it under this mutation rather than trusting the
      spelling: the rule is about strictly regressed stamps, and a mutation that also reddened the
      ordinary republish would be a mutation of the wrong rule.

  27. **A deferral over a stop this side cannot read (finding R1).** The independent re-read of the
      stop evidence is removed from `Phase5DisarmAcceptance.h`: the readability locals are deleted, the
      fault conjunction loses its fourth term, and the state test goes back to its own three. A fresh,
      in-protocol, identity-matched status that defers the decision, carries no ready stop and no
      readable sample underneath it is then held with `alarm = 0` -- the finding's own `suppress = 1,
      alarm = 0` -- for as long as the publisher keeps publishing. The four Commander checks written for
      the rule have to go red, and the two that guard the other side of the line -- a sample above the
      bound, and a settled sample that has not yet run the dwell out -- have to stay green, because an
      alarm that fires on an ordinary rollout is the failure mode the rule was drawn to avoid.

The two findings are measured separately rather than together, and their mutations touch different
translation units, so each one's failure list is a statement about that rule alone. Both suites are run
for mutation 26 because the property spans two executables -- the rollout harness owns the dwell and the
Commander harness owns what the dwell protects, and it compiles the production `Phase5Rollout.cpp` from
source so the same mutated unit is under both. Mutation 27 touches only the acceptance header, so it is
measured on the Commander harness, which is the only executable that includes it.

This is a separate record from round 6's rather than an edit to it, for round 6's own reason: round 6's
stdout is the evidence that revision produced. Round 3's helpers are imported rather than copied, so the
restore, the SHA-256 verification, the `did_not_run` guard and the failure-name parser are literally the
same code the earlier records were produced with.

Each mutation is applied to the production file, the checks it names are run, and the file is restored.
The restore is verified by SHA-256 against the hash taken before the mutation, in a `finally` block, so
an interrupted run cannot leave the tree mutated. The suites are run again at the end, so what is left
on disk is the delivered revision and it is green on it.
"""

import sys
from pathlib import Path

EVIDENCE_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(EVIDENCE_DIR))

import mutation_evidence_rework_round3 as r3  # noqa: E402  (the helpers, not the mutations)


ROLLOUT = "src/modules/fw_mode_manager/runway_takeoff/Phase5Rollout.cpp"
ACCEPTANCE = "src/modules/commander/Phase5DisarmAcceptance.h"

ROLLOUT_SUITE = "test/phase5_rollout_snapshot_test.py"
ROLLOUT_CHECK = "Phase5RolloutSnapshotTest.test_every_rollout_check_passed"

COMMANDER_SUITE = r3.COMMANDER_HARNESS_SUITE
COMMANDER_CHECK = r3.COMMANDER_HARNESS_CHECK

# The ordering rule, as delivered: the stamp the dwell is about to consume may not be *below* the one
# it consumed last, because a sample from before the interval is not the next sample in it.
ORDER_REQUIRED = (
    "\tconst bool sample_time_regressed = state.dwell_active\n"
    "\t\t\t\t\t   && inputs.speed_sample_us < state.dwell_sample_us;\n"
    "\tconst bool chain_holds = state.dwell_active && !sample_time_regressed\n"
    "\t\t\t\t && inputs.speed_sample_us <= state.dwell_sample_us + kSpeedSampleMaxAgeUs;\n"
)

# Round 6's shape, which is what it was before the correction: activity and the coverage bound, with
# nothing said about which of the two stamps came first.
ORDER_NOT_REQUIRED = (
    "\tconst bool chain_holds = state.dwell_active /* MUTATION */\n"
    "\t\t\t\t && inputs.speed_sample_us <= state.dwell_sample_us + kSpeedSampleMaxAgeUs;\n"
)

# The re-read of the stop evidence, as delivered.
READABLE_DEFINED = (
    "\t\tconst bool stop_evidence_readable = status.speed_valid\n"
    "\t\t\t\t\t\t    && status.ground_speed_m_s >= 0.f\n"
    "\t\t\t\t\t\t    && speedSampleFresh(status.speed_sample_us, now_us);\n"
    "\t\tconst bool stop_evidence_unreadable = status.landed && !stop_evidence_readable;\n"
    "\n"
)

FAULT_REQUIRED = (
    "\t\tconst bool evidence_fault = !status_accountable || approval_refused\n"
    "\t\t\t\t\t    || handed_back_without_a_stop || stop_evidence_unreadable;\n"
)

FAULT_NOT_REQUIRED = (
    "\t\tconst bool evidence_fault = !status_accountable || approval_refused\n"
    "\t\t\t\t\t    || handed_back_without_a_stop; /* MUTATION */\n"
)

STATE_REQUIRED = "\t\t} else if (evidence_fault) {\n"

STATE_NOT_REQUIRED = (
    "\t\t} else if (!status_accountable || approval_refused || handed_back_without_a_stop) { "
    "/* MUTATION */\n"
)

MUTATIONS = (
    {
        "label": "mutation_26_a_dwell_kept_across_a_stamp_that_walked_backwards",
        "finding": "R2",
        "edits": [(ROLLOUT, ORDER_REQUIRED, ORDER_NOT_REQUIRED)],
        "suites": (
            (ROLLOUT_SUITE, ROLLOUT_CHECK),
            (COMMANDER_SUITE, COMMANDER_CHECK),
        ),
        "must_fail": (
            # The rule itself, on the case the finding states.
            "a_sample_stamp_that_goes_backwards_restarts_the_dwell",
            "the_bound_runs_again_after_a_stamp_that_went_backwards",
            # The same sample seen from the policy: the regression is refused for the age of the
            # interval rather than for the age of the stamp, so this check stays a statement about
            # order and not about freshness.
            "a_regressed_stamp_is_refused_for_its_order_and_not_for_its_age",
            # And the consumer end: a readiness carried on a regressed sample reaching the disarm.
            "a_readiness_a_regressed_sample_cannot_carry_never_reaches_the_disarm",
        ),
        "must_stay_green": (
            # The equal-stamp case, which is the reason the rule is spelled `<` and not `!=`. An
            # estimator that republishes a cached sample has not moved backwards, and a rule that
            # restarted on it would fail this check rather than this one passing.
            "a_republished_sample_keeps_the_dwell_it_already_holds",
            "the_ordering_scenario_starts_from_an_earned_approval",
            # The interval rules from earlier rounds, which order does not replace.
            "the_dwell_approves_only_after_continuously_valid_settled_speed",
            "a_paused_schedule_is_not_settled_time",
            "the_bound_runs_again_from_the_resumption",
            "a_cadence_slower_than_the_bound_approves_nothing",
            "a_stale_speed_sample_restarts_the_dwell",
            "a_speed_rise_restarts_the_dwell",
            "leaving_the_ground_clears_the_dwell",
            "a_clock_that_goes_backwards_restarts_the_dwell_rather_than_approving_it",
            "a_clock_that_steps_back_inside_the_dwell_restarts_it",
            # The Commander checks that read an earned approval, and the ones about the stop evidence
            # being *unreadable*, which is the other finding and must not be caught up in this one.
            "a_matched_approval_is_the_only_authorization",
            "the_same_approval_is_read_once_the_sample_is_current",
            "a_deferral_over_an_expired_sample_holds_the_disarm_and_alarms",
            "every_way_a_stop_sample_can_be_unreadable_is_held_and_alarmed",
            "a_foreign_boot_never_ends_a_live_session",
        ),
        "means": (
            "the dwell's rule is about a set of samples rather than an ordered one, so a stamp below "
            "the one the dwell consumed is consumed anyway and `dwell_sample_us` walks backwards with "
            "it; the following cycles are then charged against an interval that begins after the "
            "evidence for it -- a stamp of 12.9 s consumed, then 12.8 s, and the arbiter reports "
            "`disarm_ready = 1` with `stop_dwell_elapsed_us = 3000000`, which is the dwell the "
            "regression was supposed to have cost"
        ),
    },
    {
        "label": "mutation_27_a_deferral_over_a_stop_this_side_cannot_read",
        "finding": "R1",
        "edits": (
            (ACCEPTANCE, READABLE_DEFINED,
             "\t\t/* MUTATION (finding R1): the independent re-read of the stop evidence is removed.\n"
             "\t\t   The publisher's own claims are taken as the answer, which is the pre-correction\n"
             "\t\t   shape. */\n"),
            (ACCEPTANCE, FAULT_REQUIRED, FAULT_NOT_REQUIRED),
            (ACCEPTANCE, STATE_REQUIRED, STATE_NOT_REQUIRED),
        ),
        "suites": (
            (COMMANDER_SUITE, COMMANDER_CHECK),
        ),
        "must_fail": (
            # The reviewed case, in the shape the review states it: current status, deferral up, no
            # ready stop, and a sample that expired half a second ago.
            "a_deferral_over_an_expired_sample_holds_the_disarm_and_alarms",
            # The same fault over every way the sample can be unreadable.
            "every_way_a_stop_sample_can_be_unreadable_is_held_and_alarmed",
            # And that the fault is a statement about this cycle, so a recurrence is reported again.
            "a_current_sample_lifts_the_fault_without_approving_anything",
        ),
        "must_stay_green": (
            # The other side of the line the rule draws: a measurement that is being taken, and one
            # that has not finished. Both are holds, and an alarm on either is the failure the rule
            # was drawn to avoid -- so a mutation that reddened them would not be measuring this rule.
            "a_speed_still_above_the_bound_is_a_hold_and_not_a_fault",
            "a_settled_sample_short_of_the_dwell_is_a_hold_and_not_a_fault",
            # The fault that already existed, which must keep its own route rather than being folded
            # into the new one.
            "a_withdrawn_deferral_on_an_unmeasurable_stop_is_held_and_alarmed",
            "a_stale_status_holds_the_disarm_and_alarms",
            "a_missing_status_holds_the_disarm_and_alarms",
            # And the approvals, which are the case the new term must never touch.
            "a_matched_approval_is_the_only_authorization",
            "the_stop_is_revalidated_from_the_sample_the_approval_rests_on",
            "the_same_approval_is_read_once_the_sample_is_current",
            "the_alarm_clears_when_the_status_returns",
            # The harness correction this round carries: a standing hold whose status is genuinely
            # still being published is not a hold over a stale sample, and this check is the one that
            # would have gone red had the two been left coupled.
            "a_foreign_boot_never_ends_a_live_session",
        ),
        "means": (
            "every claim the publisher makes is intact -- the status is current, in protocol, names "
            "this flight, holds the session, defers the decision and raises no alarm of its own -- so "
            "`status_accountable` is true and all three pre-existing disjuncts are false while the "
            "sample the whole hold rests on is unreadable; the disarm is suppressed with `alarm = 0` "
            "and the state stays `landed_awaiting_stop`, so the operator is told nothing about a hold "
            "with no measurement behind it and no exit but the disarm it is suppressing"
        ),
    },
)


def main():
    paths = sorted({edit[0] for mutation in MUTATIONS for edit in mutation["edits"]})
    pristine = {relative: r3.sha256(r3.PX4_DIR / relative) for relative in paths}
    report = []
    problems = []

    for mutation in MUTATIONS:
        lines = [
            "mutation: %s (finding %s)" % (mutation["label"], mutation["finding"]),
            "means:    %s" % mutation["means"],
            "",
        ]

        for path_relative, needle, replacement in mutation["edits"]:
            lines.append("file:     %s" % path_relative)
            lines.append("before:   sha256=%s" % pristine[path_relative])
            lines.append("replaced: %r" % needle)
            lines.append("with:     %r" % replacement)
            lines.append("")

        observed_failures = set()
        originals = {}

        try:
            originals = r3.apply_edits(mutation)

            for suite, check in mutation["suites"]:
                code, output = r3.run_suite_check(suite, check)
                lines.append("suite:    %s %s exit=%d" % (suite, check, code))
                lines.extend("    %s" % line for line in output.strip().splitlines()
                             if "CHECK " in line or "AssertionError" in line
                             or "Failed" in line or "failed" in line or "FAILED" in line)
                lines.append("")

                found = r3.failed_checks_in(output)
                lines.append("checks that went false in %s: %s"
                             % (suite, ", ".join(found) or "(none reported)"))
                lines.append("")
                observed_failures.update(found)

                never_ran = r3.did_not_run(output)

                if never_ran is not None:
                    problems.append("%s: %s never ran -- %s, so its exit code (%d) is not evidence "
                                    "about the mutation"
                                    % (mutation["label"], suite, never_ran, code))
                    lines.append("ran:      NO -- %s %s" % (suite, never_ran))

        finally:
            for path_relative, original in originals.items():
                (r3.PX4_DIR / path_relative).write_text(original, encoding="utf-8")

        for path_relative in {edit[0] for edit in mutation["edits"]}:
            restored = r3.sha256(r3.PX4_DIR / path_relative)

            if restored != pristine[path_relative]:
                problems.append("%s: restore of %s did not verify (want %s, got %s)"
                                % (mutation["label"], path_relative, pristine[path_relative], restored))
                lines.append("restore:  FAILED %s sha256=%s (want %s)"
                             % (path_relative, restored, pristine[path_relative]))

            else:
                lines.append("restore:  %s sha256=%s (verified)" % (path_relative, restored))

        for check in mutation["must_fail"]:
            if check not in observed_failures:
                problems.append("%s: %s stayed green under the mutation"
                                % (mutation["label"], check))
                lines.append("teeth:    NO -- %s passed with the correction removed" % check)

        for check in mutation.get("must_stay_green", ()):
            if check in observed_failures:
                problems.append(
                    "%s: %s also went red, so the mutation does not isolate the rule the finding "
                    "is about" % (mutation["label"], check))
                lines.append("isolation: NO -- %s also went red" % check)

        lines.append("")
        report.append("\n".join(lines))
        (EVIDENCE_DIR / ("%s.stdout.txt" % mutation["label"])).write_text(
            "\n".join(lines) + "\n", encoding="utf-8")

    # Run both suites again from the restored source, so the tree left behind is the delivered revision
    # and it is green on it.
    final_lines = ["after the restores:", ""]

    for relative, expected in pristine.items():
        if r3.sha256(r3.PX4_DIR / relative) != expected:
            problems.append("%s is not the pre-mutation revision after the restores" % relative)

    for suite, check in MUTATIONS[0]["suites"]:
        code, output = r3.run_suite_check(suite, check)
        final_lines.append("%s %s: exit=%d" % (suite, check, code))
        final_lines.extend("    %s" % line for line in output.strip().splitlines()[-4:])

        if code != 0:
            problems.append("%s is not green after the restore" % suite)

    report.append("\n".join(final_lines))

    verdict = ["", "=" * 78]

    if problems:
        verdict.append("PROBLEMS:")
        verdict.extend("  - %s" % problem for problem in problems)

    else:
        verdict.append("each mutation was noticed by the checks it names and by no others, on both the "
                       "producer and the consumer side, and the tree is restored and green")

    summary = "\n\n".join(report) + "\n" + "\n".join(verdict) + "\n"
    (EVIDENCE_DIR / "mutation_evidence_rework_round7.stdout.txt").write_text(summary, encoding="utf-8")
    print(summary)

    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())

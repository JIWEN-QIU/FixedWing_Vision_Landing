#!/usr/bin/env python3
"""One interval, one mutation: does the stop dwell's *continuity* have teeth?

The sixth review's R1 is the dwell's evidence coverage. Two earlier rounds established that the
approval has to rest on a valid settled sample and that the clock may not run backwards inside the
dwell (`mutation_14`, `a_clock_that_goes_backwards_restarts_the_dwell_rather_than_approving_it`).
Both of those are statements about two *instants*: the sample the cycle read, and the cycle itself.
Neither says anything about the stretch between them, and freshness does not close it either -- a
schedule that stopped for four seconds and then resumed hands the arbiter a start, an end, and two
samples that are each perfectly current, with nothing at all covering the four seconds between them.
The finding measured exactly that: `disarm_ready = 1`, `stop_dwell_elapsed_us = 4000000`, `alarm = 0`,
on an interval in which one sample had already expired.

The delivered correction charges the dwell only for a stretch in which each consumed sample's own
coverage interval -- its stamp up to `kSpeedSampleMaxAgeUs` past it, the bound `speedSampleFresh`
already applies -- meets the next one's; a break restarts the interval at zero. This round measures
that rule by removing it: the coverage bound is dropped from the chain test, which then holds on the
dwell's own activity and -- since round 7 refined the same statement -- on the order of the samples in
it. The checks that have to notice are named below.

  25. **The stop dwell credited across an unmeasured interval (finding R1).** The coverage bound is
      dropped from `chain_holds`, leaving the dwell's own activity and the order of its samples, so a
      running dwell never loses its start to a hole in the evidence. The
      four rollout checks that were written for the rule have to go red, and one Commander check has
      to go red with them: `a_readiness_the_evidence_does_not_cover_never_reaches_the_disarm` drives
      the production arbiter over a pause and feeds its verdict to the production acceptance policy,
      so it fails on the producer's side and is the consumer's own measurement that the premature
      `disarm_ready` still reaches the disarm. Every other check in both suites has to stay green --
      including the dwell's ordinary approval, the stale-sample, speed-rise, session-change and
      clock-regression restarts, and the Commander checks that read a genuine approval -- because a
      mutation that also reddened those would not isolate the interval it names.

      The publisher-interruption pair is in the green list, and that is a measurement rather than an
      omission: `a_lost_publisher_costs_the_banked_dwell` and
      `the_returning_publisher_starts_an_interval_rather_than_resuming_one` stay green with the rule
      removed, because a publisher that goes quiet while the arbiter keeps cycling is caught by
      freshness -- the frozen stamp ages past the bound inside half a second and the dwell restarts on
      lost validity. The rule's teeth are on the hole freshness structurally cannot see: a current
      sample on each side of it, which is the arbiter's own schedule stopping. The review's
      "publication interrupted, then recovered" is covered by both routes; they are not the same
      mechanism, and only the arbiter-side one is this rule.

Two suites are run rather than one, because the property spans two executables: the rollout snapshot
harness owns the rule, and the Commander harness owns what the rule protects. The Commander harness
compiles the production `Phase5Rollout.cpp` from source for exactly this reason, so the same mutated
translation unit is under both.

This is a separate record from round 5's rather than an edit to it, for round 5's reason: round 5's
stdout is the evidence that revision produced. Round 3's helpers are imported rather than copied, so
the restore, the SHA-256 verification, the `did_not_run` guard and the failure-name parser are
literally the same code the earlier records were produced with.

**Re-run in round 7 against the delivered revision, because round 7 moved the statement this mutation
anchors on.** A record that names a file's pre-mutation SHA-256 is a claim about *that* file, so the
`before:` hash this run writes is the delivered revision's -- the seventh review's R2 added the
ordering term to the chain test, which is the same reason rounds 3 and 4 were re-run in full before
this. The anchor was retargeted in the same act and the retarget is stated in the anchor's own comment
above, so what this run measures is the coverage bound's teeth on the delivered rule rather than a
mutation that no longer applies.

The mutation is applied to the production file, the checks it names are run, and the file is restored.
The restore is verified by SHA-256 against the hash taken before the mutation, in a `finally` block,
so an interrupted run cannot leave the tree mutated. Both suites are run again at the end, so what is
left on disk is the delivered revision and it is green on it.
"""

import sys
from pathlib import Path

EVIDENCE_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(EVIDENCE_DIR))

import mutation_evidence_rework_round3 as r3  # noqa: E402  (the helpers, not the mutations)


ROLLOUT = "src/modules/fw_mode_manager/runway_takeoff/Phase5Rollout.cpp"

ROLLOUT_SUITE = "test/phase5_rollout_snapshot_test.py"
ROLLOUT_CHECK = "Phase5RolloutSnapshotTest.test_every_rollout_check_passed"

COMMANDER_SUITE = r3.COMMANDER_HARNESS_SUITE
COMMANDER_CHECK = r3.COMMANDER_HARNESS_CHECK

# The chain test, as delivered: the dwell is only charged for a stretch in which the sample it is
# about to consume reaches back to the sample the cycle before it consumed.
#
# Round 7 refined *this same statement* by adding an ordering term to it (`sample_time_regressed`, the
# seventh review's R2), so the text this mutation has to remove the coverage bound from is no longer
# round 6's. The anchor was retargeted for that reason and the retarget is disclosed rather than
# silent: the mutation is still "the coverage bound and nothing else", which is why the ordering term
# is left standing here. Round 7's own mutation 26 removes *that* term and nothing else, and two
# mutations that each removed both would measure neither rule.
CONTINUITY_REQUIRED = (
    "\tconst bool sample_time_regressed = state.dwell_active\n"
    "\t\t\t\t\t   && inputs.speed_sample_us < state.dwell_sample_us;\n"
    "\tconst bool chain_holds = state.dwell_active && !sample_time_regressed\n"
    "\t\t\t\t && inputs.speed_sample_us <= state.dwell_sample_us + kSpeedSampleMaxAgeUs;\n"
)

# The dwell's own activity and the order of its samples, with the coverage bound gone: a running dwell
# then keeps its start across any hole in the evidence that does not make a sample itself invalid,
# which is what it was before the correction.
CONTINUITY_NOT_REQUIRED = (
    "\tconst bool sample_time_regressed = state.dwell_active\n"
    "\t\t\t\t\t   && inputs.speed_sample_us < state.dwell_sample_us;\n"
    "\tconst bool chain_holds = state.dwell_active && !sample_time_regressed /* MUTATION */;\n"
)

MUTATIONS = (
    {
        "label": "mutation_25_the_stop_dwell_credited_across_an_unmeasured_interval",
        "finding": "R1",
        "edits": [(ROLLOUT, CONTINUITY_REQUIRED, CONTINUITY_NOT_REQUIRED)],
        "suites": (
            (ROLLOUT_SUITE, ROLLOUT_CHECK),
            (COMMANDER_SUITE, COMMANDER_CHECK),
        ),
        "must_fail": (
            # The rule itself, on the schedule the finding used: the arbiter's own cycle stopping.
            "a_paused_schedule_is_not_settled_time",
            "the_bound_runs_again_from_the_resumption",
            "the_arbiter_offers_the_consumer_no_disarm_across_the_gap",
            "a_cadence_slower_than_the_bound_approves_nothing",
            # And the consumer end: the premature readiness reaching the disarm.
            "a_readiness_the_evidence_does_not_cover_never_reaches_the_disarm",
        ),
        "must_stay_green": (
            # The ordinary approval and the restarts that were already pinned before this round.
            "the_continuity_scenario_starts_with_a_running_dwell",
            "the_dwell_approves_only_after_continuously_valid_settled_speed",
            "the_dwell_restarts_across_a_session_change",
            "a_stale_speed_sample_restarts_the_dwell",
            "a_speed_rise_restarts_the_dwell",
            "leaving_the_ground_clears_the_dwell",
            "the_dwell_does_not_run_while_airborne",
            "a_measured_rollout_never_raises_the_stop_alarm",
            "a_clock_that_goes_backwards_restarts_the_dwell_rather_than_approving_it",
            "a_clock_that_steps_back_inside_the_dwell_restarts_it",
            # The publisher-interruption pair, which this mutation deliberately does *not* redden and
            # which is listed here so the record says so rather than implying the rule covers it. A
            # publisher that goes quiet while the arbiter keeps cycling is caught by freshness: the
            # frozen stamp ages past `kSpeedSampleMaxAgeUs` within half a second and the dwell
            # restarts on lost validity, which is the route that already existed. The chain rule is
            # what closes the case freshness structurally cannot see -- a hole with a current sample on
            # each side of it, which is the arbiter's own cycle stopping. Both are coverage of the
            # review's "speed publication interrupted and recovered"; they are not the same mechanism,
            # and the checks that measure this rule are the four above.
            "a_lost_publisher_costs_the_banked_dwell",
            "the_returning_publisher_starts_an_interval_rather_than_resuming_one",
            # The Commander checks that read an earned approval rather than a withheld one.
            "a_matched_approval_is_the_only_authorization",
            "the_stop_is_revalidated_from_the_sample_the_approval_rests_on",
            "the_same_approval_is_read_once_the_sample_is_current",
            "the_approval_is_withdrawn_when_the_status_lapses",
            "a_lost_status_never_becomes_a_timer_disarm",
        ),
        "means": (
            "the dwell's start survives any hole in the evidence, so the elapsed time credited as "
            "settled includes a stretch no sample covers -- a valid settled sample at t = 1 s, no "
            "evaluation until t = 5 s, a valid settled sample again, and the arbiter reports 4 s of "
            "stop from two observations four seconds apart, with the first sample expired after half "
            "of one; `disarm_ready` is then Commander's approval and nothing between the flag and "
            "the disarm re-derives the interval it claims"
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
                lines.append("teeth:    NO -- %s passed with the continuity rule removed" % check)

        for check in mutation.get("must_stay_green", ()):
            if check in observed_failures:
                problems.append(
                    "%s: %s also went red, so the mutation does not isolate the interval the finding "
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
        verdict.append("the mutation was noticed by the checks it names, on both the producer and the "
                       "consumer side, the isolation held, and the tree is restored and green")

    summary = "\n\n".join(report) + "\n" + "\n".join(verdict) + "\n"
    (EVIDENCE_DIR / "mutation_evidence_rework_round6.stdout.txt").write_text(summary, encoding="utf-8")
    print(summary)

    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())

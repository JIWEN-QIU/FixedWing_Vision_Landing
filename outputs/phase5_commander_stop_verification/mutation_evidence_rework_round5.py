#!/usr/bin/env python3
"""One clock, one mutation: does the loiter stamp's *source* have teeth?

The fifth review's R1 is the mission-completion association again, from the clock this time. Rounds 3
and 4 established that the completion and the loiter entry have to be ordered by their own stamps
rather than by the state each was read from; what neither round asked is whether the loiter stamp is
the *transition's* time. It was not: it was the cycle's `now`, and on the internal path `now` is
`_local_pos.timestamp` -- the estimator's sample, published before the navigator's completion inside
one iteration. The sample is therefore stamped earlier than the completion that commanded the
transition, the strict comparison says "not answered by it", and the session is closed at the end of
every nominal mission. The finding's fixture measured it at 5 ms of lag between the two.

This round measures the correction: the loiter stamp is now the stamp on the `vehicle_status` whose
`nav_state` the edge is read from -- Commander's own publication of the transition it commanded in
answer -- so the pair being compared is the flight's two publications and not a publication against a
sample.

  24. **The loiter stamp taken from the cycle's sample (finding R1, the clock side).** The stamp is
      put back on `now`, which is the delivered pre-correction shape exactly. The check that has to
      notice is `manager_mission_a_completion_older_than_the_cycle_sample_is_still_this_missions`,
      which is the only case in the scenario that stamps the sample where a running PX4 stamps it.
      Every other check in the scenario has to stay green: the completion read while still in the
      mission, the one read on the transition cycle, the one stamped at the transition, the
      departure, the second loiter, the failed mission and the disarm. A mutation that also reddened
      those would not isolate the clock it names.

This is a separate record from round 4's rather than an edit to it, for round 4's reason: round 4's
stdout is the evidence that revision produced. Round 3's helpers are imported rather than copied, so
the restore, the SHA-256 verification, the `did_not_run` guard and the reported shapes are literally
the same code the earlier records were produced with.

The mutation is applied to the production file, the check it names is run, and the file is restored.
The restore is verified by SHA-256 against the hash taken before the mutation, in a `finally` block,
so an interrupted run cannot leave the tree mutated. The binding wrapper is run again at the end, so
what is left on disk is the delivered revision and it is green on it.
"""

import sys
from pathlib import Path

EVIDENCE_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(EVIDENCE_DIR))

import mutation_evidence_rework_round3 as r3  # noqa: E402  (the helpers, not the mutations)


# The transition's own stamp, as delivered.
LOITER_STAMP_FROM_THE_TRANSITION = (
    "\t\tif (_phase5_previous_nav_state != vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER) {\n"
    "\t\t\t_phase5_loiter_since_us = _vehicle_status.timestamp;\n"
    "\t\t}\n"
)

# The cycle's position sample, which is what it was before the correction.
LOITER_STAMP_FROM_THE_CYCLE_SAMPLE = (
    "\t\tif (_phase5_previous_nav_state != vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER) {\n"
    "\t\t\t_phase5_loiter_since_us = now;\n"
    "\t\t}\n"
)

MUTATIONS = (
    {
        "label": "mutation_24_the_loiter_stamp_taken_from_the_cycle_sample",
        "finding": "R1",
        "edits": [(r3.MANAGER, LOITER_STAMP_FROM_THE_TRANSITION, LOITER_STAMP_FROM_THE_CYCLE_SAMPLE)],
        "binding": True,
        "must_fail": (
            "manager_mission_a_completion_older_than_the_cycle_sample_is_still_this_missions",
        ),
        "must_stay_green": (
            "manager_mission_completion_keeps_the_session",
            "manager_mission_completion_records_no_exit_reason",
            "manager_mission_completion_survives_the_landing_transition",
            "manager_mission_a_completion_read_on_the_transition_cycle_is_still_this_missions",
            "manager_mission_a_completion_stamped_at_the_transition_is_not_answered_by_it",
            "manager_mission_a_completion_observed_outside_the_mission_is_not_one",
            "manager_mission_a_second_loiter_is_not_answered_by_the_first_completion",
            "manager_mission_failed_mission_is_not_a_completion",
            "manager_mission_a_completion_does_not_survive_a_disarm",
            "manager_mission_operator_exit_closes_the_session",
        ),
        "means": (
            "the loiter entry is stamped from the cycle's `now` -- the estimator's sample on the "
            "internal path, which is published before the navigator's completion inside one iteration "
            "-- so a nominal ending is ordered as if it had arrived after the transition it commanded, "
            "the chain test says the loiter is not the mission's, and the session is closed at the end "
            "of every nominal mission; the sample lag is the finding's own 5 ms"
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

            if mutation.get("binding"):
                code, output = r3.run_suite_check(r3.BINDING_SUITE, r3.BINDING_CHECK)
                lines.append("suite:    %s %s exit=%d" % (r3.BINDING_SUITE, r3.BINDING_CHECK, code))
                lines.extend("    %s" % line for line in output.strip().splitlines()
                             if "CHECK " in line or "AssertionError" in line
                             or "Failed" in line or "failed" in line or "FAILED" in line)
                lines.append("")
                found = r3.failed_checks_in(output)
                lines.append("checks that went false: %s" % (", ".join(found) or "(none reported)"))
                lines.append("")
                observed_failures.update(found)
                never_ran = r3.did_not_run(output)

                if never_ran is not None:
                    problems.append("%s: the binding harness never ran -- %s, so its exit code (%d) is "
                                    "not evidence about the mutation"
                                    % (mutation["label"], never_ran, code))
                    lines.append("ran:      NO -- %s" % never_ran)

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
                lines.append("teeth:    NO -- %s passed with the decision removed" % check)

        for check in mutation.get("must_stay_green", ()):
            if check in observed_failures:
                problems.append(
                    "%s: %s also went red, so the mutation does not isolate the clock the finding is "
                    "about" % (mutation["label"], check))
                lines.append("isolation: NO -- %s also went red" % check)

        lines.append("")
        report.append("\n".join(lines))
        (EVIDENCE_DIR / ("%s.stdout.txt" % mutation["label"])).write_text(
            "\n".join(lines) + "\n", encoding="utf-8")

    # Run the wrapper again from the restored source, so the tree left behind is the delivered revision
    # and it is green on it.
    final_lines = ["after the restores:", ""]

    for relative, expected in pristine.items():
        if r3.sha256(r3.PX4_DIR / relative) != expected:
            problems.append("%s is not the pre-mutation revision after the restores" % relative)

    wrapper_code, wrapper_output = r3.run_suite_check(r3.BINDING_SUITE, r3.BINDING_CHECK)
    final_lines.append("%s %s: exit=%d" % (r3.BINDING_SUITE, r3.BINDING_CHECK, wrapper_code))
    final_lines.extend("    %s" % line for line in wrapper_output.strip().splitlines()[-4:])

    if wrapper_code != 0:
        problems.append("%s is not green after the restore" % r3.BINDING_SUITE)

    report.append("\n".join(final_lines))

    verdict = ["", "=" * 78]

    if problems:
        verdict.append("PROBLEMS:")
        verdict.extend("  - %s" % problem for problem in problems)

    else:
        verdict.append("the mutation was noticed by the check it names, the isolation held, and the "
                       "tree is restored and green")

    summary = "\n\n".join(report) + "\n" + "\n".join(verdict) + "\n"
    (EVIDENCE_DIR / "mutation_evidence_rework_round5.stdout.txt").write_text(summary, encoding="utf-8")
    print(summary)

    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())

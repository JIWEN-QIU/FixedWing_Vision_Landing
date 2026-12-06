#!/usr/bin/env python3
"""One more decision, one more mutation: does the R1 correction's *other* half have teeth?

The fourth review's R1 was a mission-completion race in `FixedWingModeManager::update_landing_session`
-- a completion read on the cycle the loiter arrives was lost, and a still-valid Phase 5 session was
closed at the end of every nominal mission. Round 3 measured that fix with mutations 17 and 18.

Adversarial re-execution of the corrected code found the same association wrong from the other end,
which is what this round is about. `_phase5_mission_finished_us` was cleared on disarm and nowhere
else, so it outlived the loiter it answered: leave loiter for `AUTO_MISSION` and come back to loiter in
the same armed flight and the *second* entry is stamped later still, so the stale completion orders
before it too and the session stops closing for the rest of the flight. The correction is that one
completion answers the loiter that follows it, and the stamp goes when that loiter does.

  23. **The completion outlives the loiter it answered (finding R1, the false-keep side).** The
      clearing is removed, which is the delivered round-3 shape exactly. The check that has to notice
      is `manager_mission_a_second_loiter_is_not_answered_by_the_first_completion`, and the checks the
      correction is *about* have to stay green: the completion read while still in the mission, the
      completion read on the transition cycle, the one stamped at the transition, the departure, and
      the disarm. A mutation that also reddened those would not isolate the half it names.

This is a separate record from round 3's rather than an edit to it: round 3's stdout is the evidence
that revision produced, and rewriting it in place would leave no way to tell which revision it was
about. The mutation runs under the same discipline, and round 3's helpers are imported rather than
copied so that the restore, the SHA-256 verification, the `did_not_run` guard and the reported shapes
are literally the same code that round 3's record was produced with.

The mutation is applied to the production file, the check it names is run, and every edited file is
restored. The restore is verified by SHA-256 against the hash taken before the mutation, in a `finally`
block, so an interrupted run cannot leave the tree mutated. The binding wrapper is run again at the
end, so what is left on disk is the delivered revision and it is green on it.
"""

import sys
from pathlib import Path

EVIDENCE_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(EVIDENCE_DIR))

import mutation_evidence_rework_round3 as r3  # noqa: E402  (the helpers, not the mutations)


LOITER_EPISODE_CLEAR = (
    "\t\tif (_phase5_previous_nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER) {\n"
    "\t\t\t_phase5_mission_finished_us = 0;\n"
    "\t\t}\n"
)

LOITER_EPISODE_CLEAR_REMOVED = ""

MUTATIONS = (
    {
        "label": "mutation_23_the_completion_outlives_the_loiter_it_answered",
        "finding": "R1",
        "edits": [(r3.MANAGER, LOITER_EPISODE_CLEAR, LOITER_EPISODE_CLEAR_REMOVED)],
        "binding": True,
        "must_fail": (
            "manager_mission_a_second_loiter_is_not_answered_by_the_first_completion",
        ),
        "must_stay_green": (
            "manager_mission_completion_keeps_the_session",
            "manager_mission_completion_survives_the_landing_transition",
            "manager_mission_a_completion_read_on_the_transition_cycle_is_still_this_missions",
            "manager_mission_a_completion_stamped_at_the_transition_is_not_answered_by_it",
            "manager_mission_a_completion_observed_outside_the_mission_is_not_one",
            "manager_mission_a_completion_does_not_survive_a_disarm",
        ),
        "means": (
            "the completion stamp survives the loiter it answered, so the next entry into loiter in "
            "the same armed flight is stamped later still and is read as the mission's own -- the "
            "session stops closing for the rest of the flight and an operator's later departure is no "
            "longer an exit, which is the R1 association wrong in the keep direction"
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
                    "%s: %s also went red, so the mutation does not isolate the half of the decision "
                    "the finding is about" % (mutation["label"], check))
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
    (EVIDENCE_DIR / "mutation_evidence_rework_round4.stdout.txt").write_text(summary, encoding="utf-8")
    print(summary)

    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())

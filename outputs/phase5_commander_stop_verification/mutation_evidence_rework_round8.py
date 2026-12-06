#!/usr/bin/env python3
"""Two lifecycle facts, each named by the eighth review, measured by removing its correction.

The review's two findings are both about *when* a fact is still true, and both corrections are the same
move made in two places: the release is judged against the vehicle's own current lifecycle rather than
against a value this side cached, and an accepted session is ended by the landing session's own record
rather than by the silence of a status.

  28. **A session that closed before takeoff (finding R2).** The record-based exit branch is removed
      from `Phase5DisarmAcceptance.h`, leaving the pre-takeoff case with only the `have_taken_off`
      arm. An accepted session whose rollout status is silent -- the ordinary unlatched window the
      release is installed in -- then stays accepted for the rest of the flight: the disarm that
      follows takeoff is suppressed by a session that never flew, and the takeoff after the exit is
      treated as Phase 5's business. The finding's own sequence is the first check below, and the
      takeoff that follows it is the second.

  29. **An installation held across an arm cycle that ended (finding R1, the hold).** The arm-cycle
      comparison inside `installationHolds` is removed, so a held installation is judged by the two
      names it carries plus the `== 0` guard. A disarm and re-arm staged between two of the module's
      position-driven cycles then moves the cycle without moving any name, and the boundary re-reads
      its own installation as current and opens the roll on it.

  30. **An acceptance written in an arm cycle that ended (finding R1, the install).** The cross-check
      in `releaseInstalled` is removed, so the answer's own account of the arm cycle it was written in
      is the only statement about it. This is measured on the Commander harness, which calls the
      production predicate directly and stages all three sides of the interval -- an earlier stamp, a
      re-armed flight, and a flight disarmed inside the same armed life. It is deliberately *not*
      measured on the end-to-end fixture, and the reason is recorded rather than left as a gap: with a
      real Commander on the other side, a standing request is re-answered every cycle, so the first
      answer after the arm cycle moves is Commander's own `REFUSAL_BEFORE_ARM` on the request that
      predates it -- the stale acceptance is replaced on the topic before any installing decision
      reads it, and the module's cross-check is behind a race window no deterministic staging can
      enter. That window is exactly what the correction covers, and the harness is where it is
      reachable.

  31. **The same hold, with the caller's own cached answer (finding R1, the caller).** The shape the
      review names at `FixedWingModeManager.cpp:3295-3301` is restored: the `Flight` handed to
      `installationHolds` is built from this side's answer (`armed = true`, the cached arm edge)
      instead of from `vehicle_status`. The predicate is left correct, so what goes red is the pair --
      the same missed edge as 29, refused by a predicate that is being told the wrong flight.

  32. **A session record read as a one-shot (finding R2, the wiring).** Commander's read of
      `phase5_session_record` becomes `update()` instead of `copy()`. The record is published every
      cycle by the mode manager, so a silent cycle then clears the view: the exit evidence is
      discarded on the very cycles it is read for, and the branch from 28 is inert while every policy
      test stays green -- the harness plays Commander, so only the wiring pin can notice. That is what
      this mutation is here to show: the pin has teeth, and R2's correction is not just a branch in a
      header.

Each mutation is applied to the production file it belongs to, the checks it names are run, and every
edited file is restored. The restore is verified by SHA-256 against the hash taken before the first
mutation, in a `finally` block, so an interrupted run cannot leave the tree mutated. Round 3's helpers
are imported rather than copied, so the restore, the SHA-256 verification, the `did_not_run` guard and
the harness failure parser are literally the same code the earlier records were produced with; the two
parsers this round adds are for the two shapes it newly runs -- gtest's `[  FAILED  ] <suite>.<name>`
and unittest's `FAIL: <name>`, plus the subtest parameters the Commander harness prints its check names
inside -- and they only ever *add* names to what round 3's parser finds.

The fixture scenarios are run one process each, exactly as the wrapper launches them, and the wrapper
itself is run at the end. The binary's mtime is checked against the moment the mutation was applied
before any scenario result is read, because "the rebuild ran" and "the binary under test was rebuilt
from the mutant" are different claims.
"""

import re
import sys
import time
from pathlib import Path

EVIDENCE_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(EVIDENCE_DIR))

import mutation_evidence_rework_round3 as r3  # noqa: E402  (the helpers, not the mutations)


ACCEPTANCE = "src/modules/commander/Phase5DisarmAcceptance.h"
HANDSHAKE = "src/modules/fw_mode_manager/runway_takeoff/Phase5DisarmHandshake.h"
MANAGER = "src/modules/fw_mode_manager/FixedWingModeManager.cpp"
COMMANDER = "src/modules/commander/Commander.cpp"

COMMANDER_SUITE = "test/phase5_commander_disarm_test.py"
COMMANDER_CHECK = "Phase5CommanderDisarmTest.test_every_claim_holds"
WIRING_TEST = ("test_commander_reads_the_session_record_the_exit_is_decided_on")

RELEASE_SUITE = "test/phase5_release_ordering_test.py"
RELEASE_CHECK = "Phase5ReleaseOrderingTest.test_every_scenario_runs_alone_and_passes"

TARGET = "functional-Phase5ReleaseOrdering"
BINARY = r3.PX4_DIR / "build" / "px4_sitl_test" / TARGET
FIXTURE_SUITE = "ReleaseOrderingFixture"

# The wrapper's list, in its order, read from the file rather than restated: a scenario renamed there
# and not here would otherwise be measured under a name the binary does not have, and the run would
# report "nothing went red" for a mutation that reddened something.
def declared_scenarios():
    wrapper = (r3.PX4_DIR / RELEASE_SUITE).read_text(encoding="utf-8")
    body = wrapper[wrapper.index("SCENARIOS = ("):wrapper.index(")\n", wrapper.index("SCENARIOS = ("))]
    return tuple(re.findall(r'^\s{4}"([a-z_]+)",', body, re.MULTILINE))


ALL_SCENARIOS = declared_scenarios()

# The scenario the two R1 hold-path mutations are about, and the five that have to be left alone: none
# of them installs anything, or installs it for a flight that is still the flight it was granted for,
# so a mutation of the arm-cycle binding must not reach them.
MISSED_EDGE = "a_confirmation_from_a_cycle_the_boundary_never_saw_never_starts_the_roll"

# The other side of the same binding: the vehicle disarmed after the acceptance was committed and was
# not re-armed. `installationHolds` refuses this at its `!flight.armed` guard, *before* the arm-cycle
# comparison -- which is why removing that comparison (29) leaves this scenario green and removing the
# caller's independent `Flight` (31) does not.
DISARMED = "a_confirmation_that_outlives_its_arm_cycle_never_starts_the_roll"

OTHER_SCENARIOS = tuple(name for name in ALL_SCENARIOS if name not in (MISSED_EDGE, DISARMED))

# --- the text each mutation removes ------------------------------------------------------------------
#
# Quoted at the exact indentation of the source, including the trailing newline, so a needle that has
# drifted from the file it claims to be about fails the uniqueness assertion in `r3.apply_edits`
# instead of silently matching nothing. `anchor` below is how each was located; the line number is
# where it stood when the record was written and is a hint for the reader, not something the run uses.

# 28 -- `Phase5DisarmAcceptance.h:589`, the pre-takeoff exit. The constant it names is left referenced
# so that removing the branch does not turn the mutation into a compile failure about an unused
# variable: the point is to run the tests with the branch gone, not to test the compiler.
SESSION_BRANCH = "\t\t\t} else if (session_ended_at_the_boundary) {\n"
SESSION_BRANCH_REMOVED = (
    "\t\t\t} else if (false) {\n"
    "\t\t\t\t/* MUTATION (finding R2): the landing session's own record is not read for an ending, so\n"
    "\t\t\t\t * a session that closed before takeoff has no ending on this side at all. */\n"
    "\t\t\t\t(void)session_ended_at_the_boundary;\n"
)

# 29 -- `Phase5DisarmHandshake.h:480`, the hold. The parameter stays referenced for the same reason.
HOLD_ARM_CYCLE = "\t\tif (flight.armed_since_us != installed_arm_since_us) { return false; }\n"
HOLD_ARM_CYCLE_REMOVED = (
    "\t\t/* MUTATION (finding R1, the hold): the arm cycle the installation was granted in is not\n"
    "\t\t * compared with the one the vehicle is in now. */\n"
    "\t\t(void)installed_arm_since_us;\n"
)

# 30 -- `Phase5DisarmHandshake.h:447`, the install. This is the needle the round-8 probe already
# measured on the Commander harness; the comment is widened here so the mutation is self-describing in
# the source it is read in, and `flight` needs no cast because the same function reads it above.
ACCEPT_ARM_CYCLE = "\t\tif (ack.armed_since_us != flight.armed_since_us) { return false; }\n"
ACCEPT_ARM_CYCLE_REMOVED = (
    "\t\t/* MUTATION (finding R1, the install): the answer's own account of the arm cycle it was\n"
    "\t\t * written in is not checked against the cycle this vehicle is in. */\n"
)

# 31 -- `FixedWingModeManager.cpp:3314`, the caller. The predicate keeps its comparison; what changes
# is the `Flight` it is handed -- the round-7 shape the review names, assembled from this side's own
# answer. It is one edit rather than two because both halves are the same mistake.
CALLER_HOLD = ("\t\tif (Phase5DisarmHandshake::installationHolds(identity, _phase5_release_arm_edge, "
               "flight, now,\n\t\t\t\t_phase5_release_installed_us)) {\n")
CALLER_HOLD_CACHED = (
    "\t\tPhase5DisarmHandshake::Flight cached{};\n"
    "\t\tcached.armed = true;\n"
    "\t\tcached.identity = identity;\n"
    "\t\tcached.armed_since_us = _phase5_release_arm_edge;\n"
    "\n"
    "\t\tif (Phase5DisarmHandshake::installationHolds(identity, _phase5_release_arm_edge, cached, "
    "now,\n\t\t\t\t_phase5_release_installed_us)) {\n"
)

# 32 -- `Commander.cpp:2534`, the read. `update()` is the one-shot form the handshake acknowledgement
# uses on its own topic and the record does not: the record is published every cycle, so a one-shot
# read throws away the statement on exactly the cycles this branch is read for.
RECORD_COPY = "\tsession.received = _phase5_session_record_sub.copy(&session_message);\n"
RECORD_UPDATE = "\tsession.received = _phase5_session_record_sub.update(&session_message);\n"

MUTATIONS = (
    {
        "label": "mutation_28_a_session_that_closed_before_takeoff_stays_accepted",
        "finding": "R2",
        "edits": (
            (ACCEPTANCE, SESSION_BRANCH, SESSION_BRANCH_REMOVED),
        ),
        "commander_harness": True,
        "must_fail": (
            # The finding's own sequence: accepted at the boundary, armed, not taken off, and a record
            # naming this flight that says no session is open.
            "a_session_that_ends_before_takeoff_is_not_still_accepted",
            # And what follows it: the takeoff after that exit is the stock path, because the session
            # it would have suppressed the disarm for was never taken off.
            "a_takeoff_after_an_exit_before_takeoff_is_the_stock_path",
        ),
        "must_stay_green": (
            # The other three sides of the same rule. A status that is merely silent is the unlatched
            # window and not an ending; a record that is `Armed` is the alignment itself; and a record
            # naming another flight says nothing about this one. A mutation that reddened any of them
            # would not be measuring the branch the finding is about.
            "a_silent_status_alone_does_not_end_a_session_before_takeoff",
            "a_session_waiting_for_its_handoff_is_not_ended_by_a_silent_status",
            "a_record_from_another_flight_does_not_end_a_session",
            # The session that has *not* ended, and the approvals that must not be caught up in this.
            "a_session_awaiting_takeoff_does_not_touch_the_landing_dwell",
            "an_accepted_session_holds_the_landing_disarm_while_the_rollout_asks",
            "a_matched_approval_is_the_only_authorization",
        ),
        "means": (
            "before takeoff `session_active` is false for a session that has closed and for one that has "
            "not latched yet, so with the record unread the pre-takeoff case has no ending at all: the "
            "accepted session survives the abort, survives the takeoff that follows it, and suppresses "
            "the landing auto-disarm of a flight Phase 5 never released -- on a landing whose stop it is "
            "not the supervisor of"
        ),
    },
    {
        "label": "mutation_29_a_held_installation_outlives_its_arm_cycle",
        "finding": "R1",
        "edits": (
            (HANDSHAKE, HOLD_ARM_CYCLE, HOLD_ARM_CYCLE_REMOVED),
        ),
        "functional": True,
        "must_fail": (
            # The missed edge, end to end: a release installed in the arm cycle the vehicle has left,
            # and the roll opens on it without the boundary ever seeing either edge.
            MISSED_EDGE,
        ),
        "must_stay_green": OTHER_SCENARIOS,
        "means": (
            "the hold is judged by the two names the installation carries -- boot, session, transaction, "
            "all still this vehicle's -- so a disarm and a re-arm staged between two of the module's "
            "position-driven cycles leave the installation standing; the boundary opens the takeoff roll "
            "on a release that was granted for an arm cycle that has ended"
        ),
    },
    {
        "label": "mutation_30_an_acceptance_from_an_arm_cycle_that_ended_installs",
        "finding": "R1",
        "edits": (
            (HANDSHAKE, ACCEPT_ARM_CYCLE, ACCEPT_ARM_CYCLE_REMOVED),
        ),
        "commander_harness": True,
        "must_fail": (
            # The installing decision, on all three sides of the interval: the answer's stamp is earlier
            # than the cycle this side reads, the vehicle re-armed after the answer was written, and the
            # vehicle was disarmed inside the same armed life with every name on the answer intact.
            "an_acceptance_from_an_earlier_arm_cycle_does_not_release",
        ),
        "must_stay_green": (
            # The positive control: an answer from the cycle the vehicle is in still installs, so the
            # mutation removes a refusal and not the installation itself.
            "a_valid_current_request_from_the_armed_flight_is_admitted",
            "a_session_awaiting_takeoff_does_not_touch_the_landing_dwell",
            # The neighbouring refusals, which are the same predicate read on other facts.
            "an_acceptance_for_another_transaction_does_not_release",
            "an_acceptance_from_another_flight_does_not_release",
            "an_acceptance_without_an_arm_cycle_does_not_release",
            "an_acceptance_that_is_stale_future_or_unstamped_does_not_release",
            # The other half of the same binding, which is a different function and a different edit.
            "a_held_installation_lapses_with_the_flight_it_was_granted_for",
            "a_held_installation_lapses_when_the_arm_cycle_is_not_stated",
            # The admission side, which is where the review's "request written before the arm cycle" is
            # already refused, and which this mutation must not touch.
            "a_request_written_before_the_arm_cycle_is_refused",
        ),
        "means": (
            "the answer's own `armed_since_us` is the only statement about the arm cycle it was written "
            "in, and it agrees with itself whatever the vehicle is doing now; an answer that outlived its "
            "arm cycle -- the disarm leaves the boot, the session id, the transaction and the geometry "
            "exactly as they were -- is installed, and the takeoff roll opens on a release granted for a "
            "cycle that has ended"
        ),
    },
    {
        "label": "mutation_31_the_hold_is_judged_against_the_callers_cached_answer",
        "finding": "R1",
        "edits": (
            (MANAGER, CALLER_HOLD, CALLER_HOLD_CACHED),
        ),
        "functional": True,
        "must_fail": (
            # Both of the ways the vehicle's lifecycle can move under a held installation, and both go
            # red here: a cached `armed = true` cannot see the disarm, and the cached arm edge cannot
            # see the missed re-arm. Mutation 29 reddens only the second, because the predicate's
            # `!flight.armed` guard is a different line and is left standing there.
            DISARMED,
            MISSED_EDGE,
        ),
        "must_stay_green": OTHER_SCENARIOS,
        "means": (
            "the predicate is left correct and is handed the wrong flight: the `Flight` is this side's "
            "own cached answer -- `armed = true`, the arm edge the answer carried -- so the comparison "
            "inside the hold is a value against itself, it agrees unconditionally, and the installation "
            "survives both the end of the arm cycle it was granted in and a disarm that ends the armed "
            "life itself; this is the shape of the finding rather than of the predicate"
        ),
    },
    {
        "label": "mutation_32_the_session_record_read_as_a_one_shot",
        "finding": "R2",
        "edits": (
            (COMMANDER, RECORD_COPY, RECORD_UPDATE),
        ),
        "source_suite": True,
        "must_fail": (
            WIRING_TEST,
        ),
        "must_stay_green": (
            # The rest of the suite, including every policy check: the harness plays Commander, so none
            # of them can see this, which is exactly why the wiring is pinned as its own claim.
            "test_every_claim_holds",
            "test_the_suppression_follows_the_local_session_and_not_the_topic",
            "test_commander_counts_the_arm_cycles_itself",
            "test_commander_reads_the_landing_geometry_from_its_own_subscription",
            "test_the_binding_is_never_sourced_from_the_request_it_judges",
            "test_the_phase3_activity_proof_is_bounded_and_local",
        ),
        "means": (
            "the record is published every cycle by the mode manager, so reading it as a one-shot clears "
            "the view on every cycle that does not carry a new sample -- `session.received` is then false "
            "wherever the exit branch needs it, the branch from 28 is inert, and an accepted session that "
            "never took off stays accepted with every policy check still green"
        ),
    },
)


def build():
    return r3.run(["ninja", "-C", "build/px4_sitl_test", TARGET], r3.PX4_DIR, 1800)


def run_scenario(scenario):
    return r3.run([str(BINARY), "--gtest_filter=%s.%s" % (FIXTURE_SUITE, scenario)], r3.PX4_DIR, 600)


_GTEST_FAILED = re.compile(r"^\[  FAILED  \] %s\.(?P<name>\S+)" % re.escape(FIXTURE_SUITE),
                           re.MULTILINE)
_UNITTEST_FAILED = re.compile(r"^FAIL: (?P<name>\w+) \(", re.MULTILINE)
# The Commander harness reports its checks as subtest parameters, so the name of the check that failed
# travels in the `FAIL:` line's parameter list rather than in the assertion message.
_SUBTEST_CHECK = re.compile(r"check='(?P<name>[a-z0-9_]+)'")


def failures_in(text):
    """Every name this round's runs can report, from the shapes they report them in."""
    names = set(r3.failed_checks_in(text))
    names.update(match.group("name") for match in _GTEST_FAILED.finditer(text))
    names.update(match.group("name") for match in _UNITTEST_FAILED.finditer(text))
    names.update(match.group("name") for match in _SUBTEST_CHECK.finditer(text))
    return names


def suite_lines(output):
    return [line for line in output.strip().splitlines()
            if "CHECK " in line or "FAIL" in line or "failed" in line or "AssertionError" in line]


def main():
    paths = sorted({edit[0] for mutation in MUTATIONS for edit in mutation["edits"]})
    pristine = {relative: r3.sha256(r3.PX4_DIR / relative) for relative in paths}
    report = []
    problems = []

    if not ALL_SCENARIOS:
        problems.append("the wrapper's scenario list could not be read, so the fixture runs below would "
                        "be measured against a list this record invented")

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
        applied_at = time.time()
        originals = {}

        try:
            try:
                originals = r3.apply_edits(mutation)

            except AssertionError as stale:
                # A needle that no longer matches the source it claims to be about. The tree was not
                # written (round 3's helper collects every edit before writing any of them), so there
                # is nothing to restore -- but the mutation produced no evidence, and saying so is the
                # difference between "the correction has teeth" and "the record is stale".
                problems.append("%s: %s" % (mutation["label"], stale))
                lines.append("stale:    %s" % stale)
                lines.append("")
                (EVIDENCE_DIR / ("%s.stdout.txt" % mutation["label"])).write_text(
                    "\n".join(lines) + "\n", encoding="utf-8")
                report.append("\n".join(lines))
                continue

            if mutation.get("functional"):
                code, build_output = build()
                lines.append("build:    exit=%d" % code)
                lines.append(build_output.strip())
                lines.append("")

                binary_rebuilt = BINARY.is_file() and BINARY.stat().st_mtime >= applied_at - 2

                if code != 0 or not binary_rebuilt:
                    problems.append("%s produced no evidence: build exit=%d, binary rebuilt=%s"
                                    % (mutation["label"], code, binary_rebuilt))
                    lines.append("evidence: VOID -- the fixture was not rebuilt from the mutant, so no "
                                 "scenario result below is about the mutation")
                    lines.append("")

                else:
                    for scenario in ALL_SCENARIOS:
                        scenario_code, output = run_scenario(scenario)
                        lines.append("scenario: %s exit=%d" % (scenario, scenario_code))
                        lines.extend("    %s" % line for line in output.strip().splitlines()
                                     if "Failure" in line or "Expected" in line
                                     or "[  FAILED  ]" in line or "error:" in line
                                     or "timed out" in line)
                        lines.append("")

                        if scenario_code != 0:
                            observed_failures.add(scenario)

                        observed_failures.update(failures_in(output))

            if mutation.get("commander_harness"):
                code, output = r3.run_suite_check(COMMANDER_SUITE, COMMANDER_CHECK)
                lines.append("suite:    %s %s exit=%d" % (COMMANDER_SUITE, COMMANDER_CHECK, code))
                lines.extend("    %s" % line for line in suite_lines(output))
                lines.append("")

                found = failures_in(output)
                lines.append("checks that went false in %s: %s"
                             % (COMMANDER_SUITE, ", ".join(sorted(found)) or "(none reported)"))
                lines.append("")
                observed_failures.update(found)

                never_ran = r3.did_not_run(output)

                if never_ran is not None:
                    problems.append("%s: the Commander harness never ran -- %s, so its exit code (%d) is "
                                    "not evidence about the mutation"
                                    % (mutation["label"], never_ran, code))
                    lines.append("ran:      NO -- %s" % never_ran)

            if mutation.get("source_suite"):
                code, output = r3.run(["/usr/bin/python3", COMMANDER_SUITE], r3.PX4_DIR, 1800)
                lines.append("suite:    %s (whole file) exit=%d" % (COMMANDER_SUITE, code))
                lines.extend("    %s" % line for line in suite_lines(output))
                lines.append("")

                found = failures_in(output)
                lines.append("tests that went false in %s: %s"
                             % (COMMANDER_SUITE, ", ".join(sorted(found)) or "(none reported)"))
                lines.append("")
                observed_failures.update(found)

                never_ran = r3.did_not_run(output)

                if never_ran is not None:
                    problems.append("%s: the suite never ran -- %s, so its exit code (%d) is not evidence "
                                    "about the mutation" % (mutation["label"], never_ran, code))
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
                lines.append("teeth:    NO -- %s passed with the correction removed" % check)

        for check in mutation.get("must_stay_green", ()):
            if check in observed_failures:
                problems.append(
                    "%s: %s also went red, so the mutation does not isolate the rule the finding is "
                    "about" % (mutation["label"], check))
                lines.append("isolation: NO -- %s also went red" % check)

        lines.append("")
        report.append("\n".join(lines))
        (EVIDENCE_DIR / ("%s.stdout.txt" % mutation["label"])).write_text(
            "\n".join(lines) + "\n", encoding="utf-8")

    # Rebuild from the restored source, verify every file, and run both wrappers, so what is left on
    # disk is the delivered revision and it is green on it.
    code, build_output = build()
    final_lines = ["after the restores: build exit=%d" % code, build_output.strip(), ""]

    if code != 0:
        problems.append("the rebuild from the restored source failed")

    for relative, expected in pristine.items():
        if r3.sha256(r3.PX4_DIR / relative) != expected:
            problems.append("%s is not the pre-mutation revision after the restores" % relative)

    for suite, method in ((COMMANDER_SUITE, COMMANDER_CHECK), (RELEASE_SUITE, RELEASE_CHECK)):
        wrapper_code, wrapper_output = r3.run(["/usr/bin/python3", suite, method], r3.PX4_DIR, 1800)
        final_lines.append("%s %s: exit=%d" % (suite, method, wrapper_code))
        final_lines.extend("    %s" % line for line in wrapper_output.strip().splitlines()[-6:])

        if wrapper_code != 0:
            problems.append("%s is not green after the restores" % suite)

    report.append("\n".join(final_lines))

    verdict = ["", "=" * 78]

    if problems:
        verdict.append("PROBLEMS:")
        verdict.extend("  - %s" % problem for problem in problems)

    else:
        verdict.append("each mutation was noticed by the checks it names and by no others: the release "
                       "boundary on both its hold and its install side, the pre-takeoff exit and the "
                       "wiring that feeds it, and the tree is restored and green")

    summary = "\n\n".join(report) + "\n" + "\n".join(verdict) + "\n"
    (EVIDENCE_DIR / "mutation_evidence_rework_round8.stdout.txt").write_text(summary, encoding="utf-8")
    print(summary)

    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())

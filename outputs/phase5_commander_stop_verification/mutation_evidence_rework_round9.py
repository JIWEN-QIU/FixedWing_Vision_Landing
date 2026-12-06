#!/usr/bin/env python3
"""The ninth round's two new claims, each measured by removing the correction it rests on.

The acceptance clause was clarified by an operator decision (`amend_criterion_local_lifecycle`): a
session that cannot be accounted for is held and alarmed, and what ends a session is either Commander's
own local lifecycle or a message that *identifies this flight* and reports its session over. The
landing auto-disarm this side suppresses is not released by anything else. Round nine adds one
production scenario that asserts that claim where it is dangerous -- after landing, on a real Commander,
past `COM_DISARM_LAND` -- and fixes the wording of one existing policy check whose comment still named
"definite mismatch" as a category this side has. Both corrections are behaviour that was already
delivered; what this record measures is that the new assertions are about it.

  33. **The message ending stops requiring identity (claim C1).** This is round 3's mutation 20,
      re-run because the end-to-end consequence of it is now asserted in production rather than only in
      the policy harness. The identity requirement is dropped from the one condition that asks to end a
      session. A status naming another flight -- or naming none at all -- then ends the session once the
      confirmation window has run out, which releases the landing auto-disarm back to the ordinary
      timer. Three checks have to notice: the two persistent-mismatch checks in the policy harness,
      which are the claim at policy level, and the new scenario, which is the same claim at the level
      of the module's own branch order.

  34. **The hold stops holding the timer (claim C2).** The `phase5_holds` branch stops driving the
      landing window to `false` every cycle and lets it follow the landed estimate instead -- which is
      what "the hold is a condition and not a delay" means, in the source's own words. The window then
      runs *under* the hold and expires there, so the cycle the hold ends is a cycle whose dwell has
      already been served: the verified exit inherits a dwell instead of starting one, and the disarm
      lands on the first cycle rather than `COM_DISARM_LAND` later. It is the only shape in production
      that can produce an inherited dwell. What it reddens is therefore read off the run rather than
      predicted: the new scenario fails at its own precondition -- the hold it asserts before it can
      assert anything about the exit stops being a hold, and the dwell expires in `severalDwells()` of
      waiting, well inside the phase-2 window -- so the assertions about the exit are never reached, and
      what this mutation measures is the hold. The restart assertion's own teeth are shown by mutation
      35, which leaves the hold intact and ends the session on the first satisfying sample: there the
      disarm arrives before the dwell the exit should have started could have run. It also reddens every
      other post-takeoff hold scenario, so its isolation is claimed only against the scenarios that hold
      nothing at all.

  35. **The confirmation window is bypassed (claim C3).** The condition that asks to end still has to be
      true, but it no longer has to have stood for `kSessionEndConfirmUs`. A single satisfying sample
      then ends a live session -- and the window is what makes a publisher mid-rebuild, a publisher that
      has just restarted, or the last message of a flight that has ended survivable. The policy
      harness's `leaving_phase5_clears_the_session` asserts the lower bound on the cycle count directly;
      the new scenario asserts the consequence, that the exit stops restarting the dwell and releases
      the landing auto-disarm early.

  36. **The fixed scenario list is not updated in step (claim C4).** The name is removed from the
      integration driver's tuple while the binary still runs it. The driver compares the two lists in
      both directions precisely so that adding a scenario on the C++ side without saying so here fails:
      this mutation is that failure, and it is the reason the list is a literal rather than something
      derived from the binary.

Each mutation is applied to the file it belongs to, the checks it names are run, and every edited file
is restored. The restore is verified by SHA-256 against the hash taken before the first mutation, in a
`finally` block, so an interrupted run cannot leave the tree mutated. Round 3's helpers are imported
rather than copied, so the restore, the SHA-256 verification, the `did_not_run` guard and the harness
failure parser are literally the same code the earlier records were produced with.

The fixture scenarios are run one process each, exactly as the wrapper launches them, and the wrappers
themselves are run at the end. The binary's mtime is checked against the moment the mutation was applied
before any scenario result is read, because "the rebuild ran" and "the binary under test was rebuilt
from the mutant" are different claims. The driver's evidence directory is pointed inside this record's
own directory so that the runs leave their logs next to the record that reads them.
"""

import os
import re
import subprocess
import sys
import time
from pathlib import Path

EVIDENCE_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(EVIDENCE_DIR))

import mutation_evidence_rework_round3 as r3  # noqa: E402  (the helpers, not the mutations)


ACCEPTANCE = "src/modules/commander/Phase5DisarmAcceptance.h"
COMMANDER = "src/modules/commander/Commander.cpp"
DRIVER = "test/phase5_commander_disarm_integration_test.py"

COMMANDER_SUITE = "test/phase5_commander_disarm_test.py"
COMMANDER_CHECK = "Phase5CommanderDisarmTest.test_every_claim_holds"

DRIVER_SUITE = "test/phase5_commander_disarm_integration_test.py"
DRIVER_CLASS = "Phase5CommanderDisarmIntegrationTest"
DRIVER_LIST_CHECK = "test_the_binary_lists_exactly_the_planned_scenarios"
DRIVER_SOURCE_CHECK = "test_the_source_is_the_one_the_target_builds"
DRIVER_CONTROL_CHECK = "test_a_scenario_name_that_does_not_exist_runs_nothing"

TARGET = "functional-Phase5CommanderDisarm"
BINARY = r3.PX4_DIR / "build" / "px4_sitl_test" / TARGET
FIXTURE_SUITE = "CommanderFixture"

# The scenario this round adds, and the reason it is named once: three of the four mutations below name
# it as the check that must go red, so a scenario renamed on the C++ side has to fail here rather than
# leave three mutations reporting "nothing went red" for a claim nobody asserted any more.
NEW_SCENARIO = "a_foreign_status_holds_the_session_and_a_verified_exit_restarts_the_dwell"


def declared_scenarios():
    """The driver's list, in its order, read from the file rather than restated.

    Two uses, and both are the same reason: a mutation that removes the name has to remove the text
    that is really there, and the final run has to be measured against the list the driver will use.
    """
    wrapper = (r3.PX4_DIR / DRIVER).read_text(encoding="utf-8")
    body = wrapper[wrapper.index("SCENARIOS = ("):wrapper.index(")\n", wrapper.index("SCENARIOS = ("))]
    # The character class carries the digits because two of the names do -- `..._no_phase5_session`
    # and `..._through_an_active_phase5_hold` -- and a pattern that stopped at the first digit would
    # drop them from this list without dropping them from the driver's, which is exactly the silent
    # disagreement the list comparison exists to prevent. It cost one reading of the file to find: the
    # count came back 16 and the run below would have covered 16 of 18 scenarios while saying it ran
    # them all.
    return tuple(re.findall(r'^\s{4}"([a-z0-9_]+)",', body, re.MULTILINE))


ALL_SCENARIOS = declared_scenarios()

# --- the text each mutation removes ------------------------------------------------------------------
#
# Quoted at the exact indentation of the source, including the trailing newline, so a needle that has
# drifted from the file it claims to be about fails the uniqueness assertion in `r3.apply_edits`
# instead of silently matching nothing. The line numbers below are where the text stood when this record
# was written and are hints for the reader, not something the run uses.

# 33 -- `Phase5DisarmAcceptance.h:578`, the message ending. Round 3's own needles, imported rather than
# retyped: the condition is the same condition, and a record that restated it in its own words could
# describe something the source does not say. The replacement keeps `status_usable` and the
# `stop_evidence_alarm` term, so what is removed is exactly the requirement that the status identify
# this flight -- the drop that turns "unaccountable" back into "definite mismatch".
ASKS_TO_END = r3.ASKS_TO_END
ASKS_TO_END_WITHOUT_IDENTITY = r3.ASKS_TO_END_WITHOUT_IDENTITY

# 34 -- `Commander.cpp:2783`, the hold. The `if (phase5_holds)` line and its comment travel with the call
# because the call alone occurs twice in the file -- the preflight window's alignment branch drives the
# same timer to `false` -- and a needle that matched both would mutate the preflight policy as well.
HOLD = ("\t\t\tif (phase5_holds) {\n"
        "\t\t\t\t// Held off rather than allowed to run down: a dwell that had already expired would\n"
        "\t\t\t\t// fire on the first cycle the hold ended, which would make the hold a delay rather\n"
        "\t\t\t\t// than a condition.\n"
        "\t\t\t\t_auto_disarm_landed.set_state_and_update(false, now);\n")
HOLD_LET_RUN = ("\t\t\tif (phase5_holds) {\n"
                "\t\t\t\t/* MUTATION (claim C2): the window is not driven off while the session is held,\n"
                "\t\t\t\t * so it follows the landed estimate and expires under the hold. The cycle the\n"
                "\t\t\t\t * hold ends is then a cycle whose dwell has already been served. */\n"
                "\t\t\t\t_auto_disarm_landed.set_state_and_update(_vehicle_land_detected.landed, now);\n")

# 35 -- `Phase5DisarmAcceptance.h:615`, the window. The condition itself is left standing; what goes is
# the requirement that it have stood for a window. `end_confirm_since_us` is still stamped, so the
# mutation reads as "the first satisfying sample is enough" rather than as "the condition is ignored".
CONFIRM_WINDOW = ("\t\t\tif (now_us >= record.end_confirm_since_us\n"
                  "\t\t\t    && now_us - record.end_confirm_since_us >= kSessionEndConfirmUs) {\n")
CONFIRM_WINDOW_BYPASSED = ("\t\t\t/* MUTATION (claim C3): a single satisfying sample ends the session; the\n"
                           "\t\t\t * condition no longer has to have stood for the confirmation window. */\n"
                           "\t\t\tif (now_us >= record.end_confirm_since_us) {\n")

# 36 -- the integration driver's fixed list. The comment above the name travels with it, so the mutant
# reads as a list that was not kept in step rather than as a list with a hole in it.
DRIVER_LISTED = ('    # The same danger by a different route: a well formed status naming *another* flight, saying its\n'
                 '    # own session is over, is not a statement about this one and must not end the session -- and the\n'
                 '    # status that does name this flight must end it without releasing an expired dwell, which is\n'
                 '    # asserted as a floor on when the disarm can happen rather than by watching for it.\n'
                 '    "%s",\n' % NEW_SCENARIO)
DRIVER_LISTED_REMOVED = (
    "    # MUTATION (claim C4): the list is not kept in step with the binary, so the scenario the C++\n"
    "    # side runs is one this file no longer names.\n")

MUTATIONS = (
    {
        "label": "mutation_33_the_message_ending_stops_requiring_identity",
        "claim": "C1",
        "edits": (
            (ACCEPTANCE, ASKS_TO_END, ASKS_TO_END_WITHOUT_IDENTITY),
        ),
        "commander_harness": True,
        "functional": True,
        "must_fail": (
            # The claim at policy level, both shapes of "names another flight": one that names a
            # different session on this boot, and the all-zero identity a publisher that has not filled
            # its own fields in produces.
            "a_persistent_mismatch_holds_and_alarms_without_ending_the_session",
            "a_zero_identity_status_never_ends_a_live_session",
            # And the claim as production executes it: the foreign status ends an accepted session
            # after landing, the suppression goes with it, and the landing timer disarms a vehicle
            # whose stop was never measured.
            NEW_SCENARIO,
        ),
        "must_stay_green": (
            # The check whose wording this round corrected. It is the *stale* foreign status, which this
            # mutation does not touch -- `status_usable` is left in the condition -- and that is the
            # point of listing it: the correction was to the words and not to the behaviour, so the
            # check has to read the same under the mutation as it did before it.
            "an_unaccountable_status_naming_another_flight_holds_without_clearing",
            # The window, which is the other negative in the same family: one mismatched sample is not
            # a lifecycle. Mismatched, and it stays held -- for the window as much as for the identity.
            "a_single_mismatched_message_does_not_end_the_session",
            # An identity-matched ending still ends the session, so what the mutation removes is a
            # refusal and not the ending itself.
            "leaving_phase5_clears_the_session",
            # The neighbouring unaccountable shapes: missing, stale, wrong protocol version. None of
            # them is a status that names another flight, and all three are held by their own terms.
            "a_missing_status_holds_the_disarm_and_alarms",
            "a_stale_status_holds_the_disarm_and_alarms",
            "a_foreign_protocol_status_is_not_accountable",
            # Scenarios that never publish a status this side cannot account for, so the mutation is
            # invisible to them by construction.
            "a_deferring_rollout_holds_the_dwell_until_it_approves_the_stop",
            "an_unmeasurable_stop_holds_the_dwell_with_no_way_through",
            "the_kill_switch_disarms_through_an_active_phase5_hold",
            "the_stock_landing_dwell_disarms_with_no_phase5_session",
        ),
        "means": (
            "a status that names another flight, or names none at all, ends the session once the "
            "confirmation window has run out -- so after landing the suppression goes, the landing "
            "timer is restarted by a branch that exists for the flights Phase 5 never supervised, and "
            "the vehicle disarms on a stop nobody measured, with no alarm and nothing on the log that "
            "says a session ended"
        ),
    },
    {
        "label": "mutation_34_the_hold_stops_holding_the_timer",
        "claim": "C2",
        "edits": (
            (COMMANDER, HOLD, HOLD_LET_RUN),
        ),
        "functional": True,
        "must_fail": (
            # The scenario, and the run below says where it fails: at its precondition, not at the
            # restart. A hold that no longer holds is caught before the exit is ever reached, which is
            # the honest measurement of this mutant -- it is about the hold's grip, and the restart's
            # own assertion is measured by 35.
            NEW_SCENARIO,
        ),
        "must_stay_green": (
            # The scenarios that hold nothing: no session was admitted, or both auto-disarms are
            # disabled, so `phase5_holds` is false for the whole run and the mutated branch is never
            # executed. This is the isolation claim, and it is deliberately as narrow as that fact:
            # every scenario that *does* hold the dwell goes red here, which the run below prints in
            # full rather than hides -- a mutation of the hold cannot leave the other holds standing.
            "the_stock_landing_dwell_disarms_with_no_phase5_session",
            "a_flight_that_never_takes_off_is_not_ended_by_the_landing_dwell",
            "the_preflight_window_ends_a_flight_that_sits_armed_on_the_ground",
            "a_proven_alignment_holds_the_preflight_window_and_lets_it_run_down",
            "a_republished_alignment_frame_does_not_hold_the_preflight_window",
            "a_new_alignment_is_proven_again_after_a_new_arm_cycle",
            "the_release_is_answered_with_both_auto_disarms_disabled",
        ),
        "means": (
            "the hold becomes a delay: the landing window runs while the session is held, expires "
            "there, and the cycle the verification ends is a cycle whose dwell has already been served "
            "-- the rollout's own stop evidence buys nothing, and the disarm happens because the "
            "aircraft was on the ground long enough, which is the timer-only disarm in the costume of "
            "a supervised one"
        ),
    },
    {
        "label": "mutation_35_the_confirmation_window_is_bypassed",
        "claim": "C3",
        "edits": (
            (ACCEPTANCE, CONFIRM_WINDOW, CONFIRM_WINDOW_BYPASSED),
        ),
        "commander_harness": True,
        "functional": True,
        "must_fail": (
            # The window's own check: the clear is asserted to happen no earlier than the window,
            # measured in cycles against the policy's own constant.
            "leaving_phase5_clears_the_session",
            # And the other ending the window governs -- the pre-takeoff one, which is decided from the
            # session's own record and has to stand for the same window before the session is ended on
            # it. This one was not in the first draft of this record; the run named it, and it is named
            # here now because the two checks together state the fact that removing the window from the
            # shared condition removes it from both endings.
            "a_session_that_ends_before_takeoff_is_not_still_accepted",
            # And its consequence in production: the exit releases the landing auto-disarm without
            # having restarted the dwell.
            NEW_SCENARIO,
        ),
        "must_stay_green": (
            # The negatives the window exists for, which the identity requirement holds on its own: a
            # single mismatched frame is not a lifecycle however long it stands, either shape of it.
            "a_single_mismatched_message_does_not_end_the_session",
            "a_persistent_mismatch_holds_and_alarms_without_ending_the_session",
            "an_unaccountable_status_naming_another_flight_holds_without_clearing",
            # A scenario that never asks to end: its release is the rollout's approval, which this
            # mutation does not touch, so the window cannot be what it was resting on.
            "a_deferring_rollout_holds_the_dwell_until_it_approves_the_stop",
            "the_kill_switch_disarms_through_an_active_phase5_hold",
        ),
        "means": (
            "one satisfying sample ends a live session: a publisher mid-rebuild, one that has just "
            "restarted, or the last frame of a flight that has ended produces exactly one such sample, "
            "and the suppression this side exists to hold ends on it -- with the landing timer released "
            "and a dwell that has not run, since the exit is what starts it"
        ),
    },
    {
        "label": "mutation_36_the_fixed_scenario_list_is_not_updated_in_step",
        "claim": "C4",
        "edits": (
            (DRIVER, DRIVER_LISTED, DRIVER_LISTED_REMOVED),
        ),
        "driver_checks": (DRIVER_LIST_CHECK,),
        "must_fail": (
            # Both directions of the comparison in one assertion: the scenario is in the binary's list
            # and not in the driver's.
            DRIVER_LIST_CHECK,
        ),
        "must_stay_green": (
            # The rest of the wrapper, which is about the binary rather than about the list: the build
            # is current, and the filter is honoured. Removing a name changes neither.
            DRIVER_SOURCE_CHECK,
            DRIVER_CONTROL_CHECK,
        ),
        "means": (
            "the wrapper's list and the binary's list disagree in the direction that matters -- a "
            "scenario the module runs is one the wrapper no longer claims to cover -- and the wrapper "
            "says so instead of running the list it has and reporting a green run over a scenario it "
            "quietly dropped"
        ),
    },
)


def build():
    return r3.run(["ninja", "-C", "build/px4_sitl_test", TARGET], r3.PX4_DIR, 1800)


def run_scenario(scenario):
    return r3.run([str(BINARY), "--gtest_filter=%s.%s" % (FIXTURE_SUITE, scenario)], r3.PX4_DIR, 600)


def run_driver_check(check):
    """One driver method, with the wrapper's evidence directory inside this record's own directory.

    The override matters because the alternative is a fresh temporary directory per invocation whose
    path is only printed: a reader of the record would then be told where the logs of a run they cannot
    reproduce went. Setting it keeps every log the run produced next to the record that reads it.
    """
    environment = dict(os.environ)
    environment["PHASE5_COMMANDER_INTEGRATION_EVIDENCE_DIR"] = str(EVIDENCE_DIR / "round9_driver_logs")

    completed = subprocess.run(
        ["/usr/bin/python3", DRIVER_SUITE, "%s.%s" % (DRIVER_CLASS, check)],
        cwd=str(r3.PX4_DIR), stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=1800,
        env=environment,
    )
    return completed.returncode, completed.stdout.decode("utf-8", "replace")


_GTEST_FAILED = re.compile(r"^\[  FAILED  \] %s\.(?P<name>\S+)" % re.escape(FIXTURE_SUITE),
                           re.MULTILINE)
_UNITTEST_FAILED = re.compile(r"^FAIL: (?P<name>\w+) \(", re.MULTILINE)
# The Commander policy suite reports its checks as subtest parameters, so the name of the check that
# failed travels in the `FAIL:` line's parameter list rather than in the assertion message.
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

    if not ALL_SCENARIOS or NEW_SCENARIO not in ALL_SCENARIOS:
        problems.append("the driver's list could not be read, or does not name this round's scenario, "
                        "so the fixture runs below would be measured against a list this record "
                        "invented")

    for mutation in MUTATIONS:
        lines = [
            "mutation: %s (claim %s)" % (mutation["label"], mutation["claim"]),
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
                    problems.append("%s: the Commander harness never ran -- %s, so its exit code (%d) "
                                    "is not evidence about the mutation"
                                    % (mutation["label"], never_ran, code))
                    lines.append("ran:      NO -- %s" % never_ran)

            for check in mutation.get("driver_checks", ()):
                code, output = run_driver_check(check)
                lines.append("wrapper:  %s %s exit=%d" % (DRIVER_SUITE, check, code))
                lines.extend("    %s" % line for line in suite_lines(output))
                lines.append("")

                found = failures_in(output)
                lines.append("checks that went false in the wrapper: %s"
                             % (", ".join(sorted(found)) or "(none reported)"))
                lines.append("")
                observed_failures.update(found)

                never_ran = r3.did_not_run(output)

                if never_ran is not None:
                    problems.append("%s: the wrapper never ran %s -- %s, so its exit code (%d) is not "
                                    "evidence about the mutation"
                                    % (mutation["label"], check, never_ran, code))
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
                    "%s: %s also went red, so the mutation does not isolate the rule the claim is "
                    "about" % (mutation["label"], check))
                lines.append("isolation: NO -- %s also went red" % check)

        lines.append("")
        report.append("\n".join(lines))
        (EVIDENCE_DIR / ("%s.stdout.txt" % mutation["label"])).write_text(
            "\n".join(lines) + "\n", encoding="utf-8")

    # Rebuild from the restored source, verify every file, and run the wrappers the round changed, so
    # what is left on disk is the delivered revision and it is green on it.
    code, build_output = build()
    final_lines = ["after the restores: build exit=%d" % code, build_output.strip(), ""]

    if code != 0:
        problems.append("the rebuild from the restored source failed")

    for relative, expected in pristine.items():
        if r3.sha256(r3.PX4_DIR / relative) != expected:
            problems.append("%s is not the pre-mutation revision after the restores" % relative)

    wrapper_code, wrapper_output = run_driver_check(DRIVER_LIST_CHECK)
    final_lines.append("%s %s: exit=%d" % (DRIVER_SUITE, DRIVER_LIST_CHECK, wrapper_code))
    final_lines.extend("    %s" % line for line in wrapper_output.strip().splitlines()[-6:])

    if wrapper_code != 0:
        problems.append("%s is not green after the restores" % DRIVER_SUITE)

    policy_code, policy_output = r3.run_suite_check(COMMANDER_SUITE, COMMANDER_CHECK)
    final_lines.append("%s %s: exit=%d" % (COMMANDER_SUITE, COMMANDER_CHECK, policy_code))
    final_lines.extend("    %s" % line for line in policy_output.strip().splitlines()[-6:])

    if policy_code != 0:
        problems.append("%s is not green after the restores" % COMMANDER_SUITE)

    report.append("\n".join(final_lines))

    verdict = ["", "=" * 78]

    if problems:
        verdict.append("PROBLEMS:")
        verdict.extend("  - %s" % problem for problem in problems)

    else:
        verdict.append("each mutation was noticed by the checks it names and by no others: the "
                       "identity requirement on the message ending, at policy level and in the "
                       "module; the hold's grip on the landing window, caught at the new scenario's "
                       "own precondition; the confirmation window, whose removal releases the leave "
                       "before the dwell the exit should have started could run; and the fixed list "
                       "that has to move with the binary -- and the tree is restored and green")

    summary = "\n\n".join(report) + "\n" + "\n".join(verdict) + "\n"
    (EVIDENCE_DIR / "mutation_evidence_rework_round9.stdout.txt").write_text(summary, encoding="utf-8")
    print(summary)

    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())

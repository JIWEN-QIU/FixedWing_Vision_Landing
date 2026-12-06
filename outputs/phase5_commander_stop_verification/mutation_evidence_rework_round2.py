#!/usr/bin/env python3
"""Does the rework round's coverage have teeth? Four mutations, one per decision it turned on.

The rework envelope's four findings are all *places where the delivery's own tests agreed with the
wrong code*, so a green suite is not evidence about any of them on its own. Each mutation below puts
one decision back the way the finding describes it, and each names the check that has to notice:

  13. **The hold is keyed on the publisher's `defer_disarm` (finding R1).** The suppression is
      narrowed from "everything that is not an approval" back to "what the publisher asked for", which
      is the shape the finding names: the publisher can then withdraw the hold by writing one fresh,
      in-protocol, identity-matched status with `defer_disarm = false`. The checks that have to notice
      are the two withdrawn-deferral ones -- a withdrawal carrying no ready stop, and one on an
      unmeasurable stop.

  14. **The dwell's clock comparison against the last cycle is removed (finding R2).** The dwell then
      detects only a jump behind its own *start*, so 1 s -> 4 s -> 3.5 s is read as 2.5 s of settling
      the vehicle never spent on the ground. `a_clock_that_steps_back_without_moving_the_sample_still_restarts_it`
      has to notice; `a_clock_that_goes_backwards_restarts_the_dwell_rather_than_approving_it` -- the
      underflow half, which the fix did not introduce -- has to stay green. That differential is the
      point of running this one: a check that went red for both would not show which half it covers.
      The shape the row originally named, `a_clock_that_steps_back_inside_the_dwell_restarts_it`, is
      now asserted to stay green *with* it, because round 6's chain rule gives up the credit first on
      that shape; the reasons are in the mutation's own comment below.

  15. **The unconfirmed release path is reopened (finding R4).** Both of the mode manager's release
      gates are put back the way the finding describes them -- conditioned on `_landed`. The
      release-ordering fixture stages its vehicle with the land detector reporting `landed = false`
      while it is still on its wheels, which is the state the finding says was reachable, so with the
      gates conditioned that way every scenario that expects a hold has to see a roll instead.

  16. **The confirmation is allowed to outlive its flight (finding R4).** The mode manager's identity
      reset -- the block that clears the attempt, the transaction, the installed release and the
      recorded generation when the armed session changes -- is reduced to the identity assignment
      alone. An answer Commander gave the previous flight is then still held when the next one asks,
      which is the lifecycle change between the confirmation and the initialization.

Finding R3 (a mission ending must not end the protection) has no mutation here, and the acceptance
record says so rather than implying otherwise: its fix is the *removal* of a dependence, the harness
constructs `Acceptance::Local` itself, and the real-Commander fixture cannot enter `AUTO_MISSION`
without a mode executor flying a mission. There is no line to delete whose deletion a check here
could watch. What covers it is the named check `mission_completion_does_not_end_a_live_rollout` and
the source fact that nothing mission-related reaches `Acceptance::Local`.

Two kinds of mutation, because two of these subjects are compiled into a host harness and two are
links in the functional binary:

  * 13 and 14 need no ninja build: `phase5_commander_disarm_test.py` compiles
    `Phase5DisarmAcceptance.h` into its own harness and `phase5_rollout_snapshot_test.py` compiles
    `Phase5Rollout.cpp` into its own, on every run. The mutated decision shows up as the named check
    going false rather than as a build failure.
  * 15 and 16 rebuild `functional-Phase5ReleaseOrdering` with ninja and run the four scenarios the
    envelope's R4 was stated against, in their own processes. The fixture has staged six since the
    eighth round added the two arm-cycle scenarios, which that round's own mutations 29 to 32 cover;
    the four here are unchanged, and the wrapper run at the end of this script runs all six.

Every mutation is applied to the production file it belongs to, the check it names is run, and the
file is restored. The restore is verified by SHA-256 against the hash taken before the first
mutation, and it happens in a `finally` block, so an interrupted run cannot leave the production tree
mutated. The functional binary is rebuilt from the restored source at the end and its wrapper is run,
so what is left on disk is the delivered revision and not a mutant of it.

What a red check here means: it noticed the removed decision. What a green one would mean: it would
have passed with that decision removed, and the "covered" claim would be false.
"""

import hashlib
import subprocess
import sys
from pathlib import Path

EVIDENCE_DIR = Path(__file__).resolve().parent
REPO_ROOT = EVIDENCE_DIR.parents[1]
PX4_DIR = REPO_ROOT / "PX4-Autopilot"

HEADER = "src/modules/commander/Phase5DisarmAcceptance.h"
ROLLOUT = "src/modules/fw_mode_manager/runway_takeoff/Phase5Rollout.cpp"
MANAGER = "src/modules/fw_mode_manager/FixedWingModeManager.cpp"

TARGET = "functional-Phase5ReleaseOrdering"
BINARY = PX4_DIR / "build" / "px4_sitl_test" / TARGET
SUITE = "ReleaseOrderingFixture"

SCENARIOS = (
    "a_matching_geometry_alone_never_starts_the_roll",
    "the_confirmation_the_real_commander_gives_is_what_starts_the_roll",
    "a_refused_installation_never_starts_the_roll",
    "a_confirmation_that_outlives_its_flight_never_starts_the_roll",
)

# Each mutation: the label, the production file, the exact text it replaces, the text it puts there,
# how many times that text has to occur, the kind of harness that has to notice, and the checks that
# are required to go red. `occurrences` is asserted rather than assumed, so a mutation that stopped
# matching the source says so instead of quietly doing nothing.
#
# `must_fail` is a floor, not an equality: a mutated decision can be load-bearing for more than the
# check the finding is about, and the log records every check that went false rather than only the
# ones named here.
MUTATIONS = (
    {
        "label": "mutation_13_hold_keyed_on_the_publisher_deferral",
        "path": HEADER,
        "needle": "\t\tconst bool blocked = post_takeoff && !approved;\n",
        "replacement": "\t\tconst bool blocked = post_takeoff && !approved && status.defer_disarm;\n",
        "occurrences": 1,
        "kind": "policy",
        "suite": "test/phase5_commander_disarm_test.py",
        # Qualified with the class, and that is load-bearing: `unittest.main()` reads a bare
        # `test_x` as a test of `__main__`, which has no such attribute. The suite then exits 1 with a
        # loader error and never runs a check -- an exit code identical to "the check went false". A
        # bare name here would make this row record a red that never happened; the guard in
        # `did_not_run` is what keeps that from being read as coverage.
        "runs": ("Phase5CommanderDisarmTest.test_every_claim_holds",),
        "must_fail": (
            "a_status_that_withdraws_the_deferral_without_a_stop_is_held_and_alarmed",
            "a_withdrawn_deferral_on_an_unmeasurable_stop_is_held_and_alarmed",
        ),
        "means": (
            "the hold is a request the publisher can withdraw: a fresh, in-protocol, identity-matched "
            "status with defer_disarm = false and disarm_ready = false ends it, and the stock landing "
            "dwell then runs underneath the rollout"
        ),
    },
    {
        "label": "mutation_14_dwell_clock_compared_with_the_start_only",
        "path": ROLLOUT,
        "needle": (
            "\tconst bool time_regressed = state.dwell_active\n"
            "\t\t\t\t    && (now_us < state.dwell_start_us\n"
            "\t\t\t\t\t|| (state.dwell_last_us != 0 && now_us < state.dwell_last_us));\n"
        ),
        "replacement": (
            "\tconst bool time_regressed = state.dwell_active\n"
            "\t\t\t\t    && (now_us < state.dwell_start_us);\n"
        ),
        "occurrences": 1,
        "kind": "policy",
        "suite": "test/phase5_rollout_snapshot_test.py",
        "runs": ("Phase5RolloutSnapshotTest.test_every_rollout_check_passed",),
        "must_fail": ("a_clock_that_steps_back_without_moving_the_sample_still_restarts_it",),
        # The check this row originally named is asserted to stay *green* here, and that is a measurement
        # rather than a concession. It steps the clock back half a second with the estimator running, so
        # the sample's stamp travels back with it and round 6's chain rule -- "a sample whose stamp is
        # below the one the dwell recorded restarts the interval" -- gives up the credit before the
        # comparison this mutation removes is consulted. The two rules overlap on that shape, and which
        # one fires first is not observable from the check. What the mutation still removes is the only
        # rule that sees a step *smaller* than the lag the sample is stamped with, which is the shape the
        # check below stages and the shape that has to go red for this row to mean anything.
        "must_stay_green": (
            "a_clock_that_goes_backwards_restarts_the_dwell_rather_than_approving_it",
            "a_clock_that_steps_back_inside_the_dwell_restarts_it",
        ),
        "means": (
            "a clock that steps back by less than the dwell has already run is no longer seen as a "
            "regression, so the dwell keeps credit for half a second the vehicle spent in a different "
            "present and approves a stop on an interval that never happened"
        ),
    },
    {
        "label": "mutation_15_release_gate_landed_condition_restored",
        "path": MANAGER,
        "needle": (
            "\t\tif (!_runway_takeoff.isInitialized() && _param_p5g_en.get()\n"
            "\t\t    && !phase5_release_installed(now)) {"
        ),
        "replacement": (
            "\t\tif (_landed && !_runway_takeoff.isInitialized() && _param_p5g_en.get()\n"
            "\t\t    && !phase5_release_installed(now)) {"
        ),
        "occurrences": 2,
        "kind": "functional",
        "build": True,
        "must_fail": SCENARIOS,
        "means": (
            "both release gates are conditioned on `_landed` again, so a vehicle the land detector "
            "calls airborne reaches `_runway_takeoff.init()` with no release from Commander"
        ),
    },
    {
        "label": "mutation_16_identity_reset_removed",
        "path": MANAGER,
        # The anchor is the delivered block, retargeted in the eighth round. That round bound the
        # installation to the arm cycle, which added `_phase5_release_arm_edge = 0;` to this reset, so
        # the text this mutation replaces is no longer the text that was here when the record was first
        # written. The mutation is unchanged in what it does: the reset is reduced to the identity
        # assignment alone, so an answer the previous flight was given is still held when the next one
        # asks. Retargeting the anchor rather than the mutation is what keeps the record about one edit.
        "needle": (
            "\tif (!_phase5_release_identity.matches(identity)) {\n"
            "\t\t// A different flight. The attempt counter restarts with it, so the transaction this flight\n"
            "\t\t// asks under is not a transaction the previous flight's answer can be mistaken for.\n"
            "\t\t_phase5_release_identity = identity;\n"
            "\t\t_phase5_release_attempt = 0;\n"
            "\t\t_phase5_release_transaction = 0;\n"
            "\t\t_phase5_release_generation = 0;\n"
            "\t\t_phase5_release_arm_edge = 0;\n"
            "\t\t_phase5_release_installed_us = 0;\n"
            "\t\t_phase5_release_alarm_sent = false;\n"
            "\t}\n"
        ),
        "replacement": "\t_phase5_release_identity = identity;\n",
        "occurrences": 1,
        "kind": "functional",
        "build": True,
        "must_fail": ("a_confirmation_that_outlives_its_flight_never_starts_the_roll",),
        # The isolation, enforced rather than observed. This mutation is the *lifecycle* half of
        # envelope R4, and the whole claim for it is that removing the identity reset breaks the
        # confirmation that outlives its flight and nothing else. The other three scenarios were green
        # under it in the recorded run; naming them here makes that a requirement the run checks,
        # instead of a sentence in the record that a reader has to take on trust.
        "must_stay_green": (
            "a_matching_geometry_alone_never_starts_the_roll",
            "the_confirmation_the_real_commander_gives_is_what_starts_the_roll",
            "a_refused_installation_never_starts_the_roll",
        ),
        "means": (
            "a change of armed session no longer clears the held release, so the previous flight's "
            "confirmation is still standing when the next flight asks"
        ),
    },
)


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def run(argv, cwd, timeout):
    completed = subprocess.run(
        argv, cwd=str(cwd), stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=timeout,
    )
    return completed.returncode, completed.stdout.decode("utf-8", "replace")


def build():
    return run(["ninja", "-C", "build/px4_sitl_test", TARGET], PX4_DIR, 1800)


def run_functional_scenario(scenario):
    return run([str(BINARY), "--gtest_filter=%s.%s" % (SUITE, scenario)], PX4_DIR, 600)


def run_suite_check(suite, method):
    return run(["/usr/bin/python3", suite, method], PX4_DIR, 900)


def apply_mutation(mutation):
    path = PX4_DIR / mutation["path"]
    original = path.read_text(encoding="utf-8")
    count = original.count(mutation["needle"])

    if count != mutation["occurrences"]:
        raise AssertionError(
            "%s wants to replace text occurring %d times in %s, and found it %d times; the mutation "
            "is stale against the source it claims to be about"
            % (mutation["label"], mutation["occurrences"], mutation["path"], count)
        )

    path.write_text(original.replace(mutation["needle"], mutation["replacement"]), encoding="utf-8")
    return path, original


def did_not_run(text):
    """Why the suite's exit code is not evidence about the named check, or None if it is.

    The two ways a non-zero exit says nothing about the check: the harness did not build, or unittest
    never resolved the name and errored out before running anything. Both look exactly like "the check
    went false" from the exit code alone, and reading either as coverage is the inversion this script
    exists to prevent -- so they are named and reported as their own problem rather than folded into
    the must-fail accounting. This is the same guard, for the same reason, as the non-compiling-mutant
    exit in `mutation_evidence.py`; it was added here after a bare method name in `runs` produced a
    loader error that the first version of this script recorded as "stayed green under the mutation"
    when in fact no check had executed.
    """
    if "unittest.loader._FailedTest" in text:
        return "unittest could not resolve the named check, so no check executed"

    if "has no attribute" in text:
        return ("unittest resolved the name against __main__ and found nothing, so no check "
                "executed")

    if "Ran 0 tests" in text:
        return "the suite ran zero tests"

    return None


def failed_checks_in(text):
    """The names of the checks that went false, read back out of the harness the suite ran.

    Each failed claim is reported as an assertion whose message *begins with the check's own name*,
    which is what makes the log say which claim broke rather than only that something did. Two shapes
    have to be read, and the first version of this function read neither of them -- it modelled the
    format loosely as `CHECK <name> FAIL` and a line-initial `rollout checks failed:`, so a run in
    which eleven checks went false parsed as "(none reported)" and every named check was then reported
    as having "stayed green". The formats, as the suites actually emit them:

      * `AssertionError: False is not true : <check name>: <reason>` -- the Commander harness, one
        line per failed claim. The name is the token before the first colon; the reason may contain
        colons and semicolons of its own, so only the first one splits.
      * `AssertionError: 1 != 0 : rollout checks failed: ['<name>', ...]` -- the rollout harness
        collects its failures and asserts the aggregate, so the names arrive as a bracketed list
        inside the assertion message rather than one line each. This is also why the list is matched
        anywhere in the line: it is preceded by the assertion prefix.
    """
    names = set()

    for line in text.splitlines():
        stripped = line.strip()

        # Anchored at the start of the line, and both anchors are load-bearing: a traceback also
        # echoes the *source* line that raised, so a test whose message template contains either
        # marker would otherwise be parsed as its own failure -- and the tail of a source line is
        # not a check name. Matching loosely here produced a contaminated name list on the first
        # run of this function, which is the failure mode this whole script is built to avoid.
        marker = "AssertionError: False is not true : "

        if stripped.startswith(marker):
            claim = stripped[len(marker):]
            name = claim.split(":", 1)[0].strip()

            if name:
                names.add(name)

        marker = "rollout checks failed:"

        if marker in stripped:
            body = stripped.split(marker, 1)[1].strip()

            # The real message ends in the bracketed list; the source echo ends in `% (failed,
            # self.output))`. Requiring the brackets means an unrecognised shape yields no names and
            # then fails the must-fail accounting loudly, rather than passing names through as if
            # they had been read.
            if body.startswith("[") and body.endswith("]"):
                inner = body[1:-1]
                names.update(part.strip().strip("'\"") for part in inner.split(",") if part.strip())

        if stripped.startswith("CHECK ") and stripped.endswith(" FAIL"):
            names.add(stripped.split()[1])

    return sorted(names)


def main():
    paths = sorted({m["path"] for m in MUTATIONS})
    pristine = {relative: sha256(PX4_DIR / relative) for relative in paths}
    report = []
    problems = []

    for mutation in MUTATIONS:
        path, original = apply_mutation(mutation)
        lines = [
            "mutation: %s" % mutation["label"],
            "finding:  %s" % mutation["label"].split("_", 2)[2].replace("_", " "),
            "file:     %s" % mutation["path"],
            "before:   sha256=%s" % pristine[mutation["path"]],
            "replaced: %r" % mutation["needle"],
            "with:     %r" % mutation["replacement"],
            "means:    %s" % mutation["means"],
            "",
        ]
        observed_failures = set()

        try:
            if mutation["kind"] == "functional":
                code, build_output = build()
                lines.append("build:    exit=%d" % code)
                lines.append(build_output.strip())
                lines.append("")

                if code != 0:
                    problems.append("%s did not build" % mutation["label"])

                for scenario in SCENARIOS:
                    scenario_code, output = run_functional_scenario(scenario)
                    lines.append("scenario: %s exit=%d" % (scenario, scenario_code))
                    lines.extend("    %s" % line for line in output.strip().splitlines()
                                 if "Failure" in line or "the boundary started" in line
                                 or "the roll opened" in line or "the request" in line
                                 or "Expected" in line)
                    lines.append("")

                    if scenario_code != 0:
                        observed_failures.add(scenario)

            else:
                for method in mutation["runs"]:
                    method_code, output = run_suite_check(mutation["suite"], method)
                    lines.append("suite:    %s %s exit=%d" % (mutation["suite"], method, method_code))
                    lines.extend("    %s" % line for line in output.strip().splitlines()
                                 if "CHECK " in line or "AssertionError" in line
                                 or "Failed" in line or "failed" in line or "FAILED" in line)
                    lines.append("")

                    found = failed_checks_in(output)
                    lines.append("checks that went false: %s" % (", ".join(found) or "(none reported)"))
                    lines.append("")
                    observed_failures.update(found)

                    never_ran = did_not_run(output)

                    if never_ran is not None:
                        problems.append("%s: %s never ran -- %s, so its exit code (%d) is not "
                                        "evidence about the mutation"
                                        % (mutation["label"], method, never_ran, method_code))
                        lines.append("ran:      NO -- %s" % never_ran)

                    if method_code == 0:
                        problems.append("%s: %s stayed green under the mutation"
                                        % (mutation["label"], method))

        finally:
            # Restore before anything else can fail, and verify the restore rather than trusting it.
            path.write_text(original, encoding="utf-8")

        restored = sha256(path)

        if restored != pristine[mutation["path"]]:
            problems.append("%s: restore did not verify (want %s, got %s)"
                            % (mutation["label"], pristine[mutation["path"]], restored))
            lines.append("restore:  FAILED sha256=%s (want %s)"
                         % (restored, pristine[mutation["path"]]))

        else:
            lines.append("restore:  sha256=%s (verified against the pre-mutation hash)" % restored)

        for check in mutation["must_fail"]:
            if check not in observed_failures:
                problems.append("%s: %s stayed green under the mutation" % (mutation["label"], check))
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

    # Rebuild from the restored source and run the wrapper, so the tree that is left behind is the
    # delivered revision and the fixture is green on it.
    code, build_output = build()
    final_lines = ["after the restores: build exit=%d" % code, build_output.strip(), ""]

    if code != 0:
        problems.append("the rebuild from the restored source failed")

    for relative, expected in pristine.items():
        if sha256(PX4_DIR / relative) != expected:
            problems.append("%s is not the pre-mutation revision after the restores" % relative)

    wrapper_code, wrapper_output = run(["/usr/bin/python3", "test/phase5_release_ordering_test.py"],
                                       PX4_DIR, 900)
    final_lines.append("wrapper: exit=%d" % wrapper_code)
    final_lines.extend("    %s" % line for line in wrapper_output.strip().splitlines()[-6:])

    if wrapper_code != 0:
        problems.append("the release ordering wrapper is not green after the restores")

    report.append("\n".join(final_lines))

    # The verdict goes into the file as well as the terminal. It is the one line that says what the
    # whole run adds up to, and the first version of this script wrote the report out before reaching
    # it -- so the artifact a reviewer reads carried every per-mutation record and no conclusion.
    verdict = ["", "=" * 78]

    if problems:
        verdict.append("PROBLEMS:")
        verdict.extend("  - %s" % problem for problem in problems)

    else:
        verdict.append("every mutation was noticed by the check it names, the differential held, and "
                       "the tree is restored and green")

    summary = "\n\n".join(report) + "\n" + "\n".join(verdict) + "\n"
    (EVIDENCE_DIR / "mutation_evidence_rework_round2.stdout.txt").write_text(summary, encoding="utf-8")
    print(summary)

    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())

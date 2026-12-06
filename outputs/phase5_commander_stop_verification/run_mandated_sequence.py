#!/usr/bin/env python3
"""Run the command sequence plan step 12 mandates, and record what each one actually did.

The plan fixes the commands, the working directories and the order:

  1. `/usr/bin/python3 test/phase5_commander_disarm_test.py`      in `PX4-Autopilot/`
  2. `/usr/bin/python3 test/phase5_rollout_snapshot_test.py`      in `PX4-Autopilot/`
  3. `make px4_sitl_default`                                      in `PX4-Autopilot/` (compile only)
  4. `/usr/bin/python3 tests/test_g001_phase5_verifier_gate.py`   at the repository root
  5. `/usr/bin/python3 scripts/verify_phase5.py --evidence-dir …` at the repository root

Each entry records its actual `cwd`, its actual `argv`, its exit code, its wall time, and its full
stdout and stderr -- the plan asks for the real values rather than for a claim that they were right.
The test counts are parsed back out of the output and checked against the summary line, because an
exit code of zero from a suite that ran nothing is the failure mode worth catching.

The last command has to *discover and actually run* the new Commander and stop tests, so its output
is scanned for both suite names rather than merely recorded: a verifier that skipped them would
otherwise look exactly like a verifier that passed them.

Nothing here starts a simulator. Step 3 is a compile -- `make px4_sitl_default` builds `bin/px4` and
stops, and no step launches it.

**Round 2 (finding R4) additions.** The cross-module release-ordering fixture is a PX4 functional
test: it is built as a ninja target and run by `test/phase5_release_ordering_test.py`, which by design
does not build anything itself. The plan's step 12 predates that fixture and so mandates neither the
build nor the wrapper. Two steps are added for it, and the five mandated commands keep their labels,
their working directories and their relative order:

  0. `ninja -C build/px4_sitl_test functional-Phase5ReleaseOrdering` in `PX4-Autopilot/` -- the build
     step, recorded *before* the verifier. The wrapper asserts the binary is not older than its
     source, so the binary the verifier's third command runs has to come from a recorded command
     rather than from a build this runner merely assumes happened.
  6. `/usr/bin/python3 test/phase5_release_ordering_test.py` in `PX4-Autopilot/` -- the wrapper, run
     directly as well as through the verifier's discovery, so every scenario's own verdict is in
     this record even if the verifier's summary is read without its per-module detail.

**Round 9 additions.** The round-9 edit is to the Commander integration suite's own source
(`src/modules/commander/Phase5CommanderDisarmTest.cpp`), so the fixture that suite runs has to be
rebuilt by a recorded command before the verifier reaches it, and the new situation has to be named
here or this step would pass on a revision whose only new coverage never ran. Neither is a change to
the plan's commands: one is a build step put beside the round-2 build step, and the other is a name
read back out of a log that already exists.

  0b. `ninja -C build/px4_sitl_test functional-Phase5CommanderDisarm` in `PX4-Autopilot/` -- the
      Commander fixture's build. The integration suite asserts its binary is not older than
      `Phase5CommanderDisarmTest.cpp`, and `FIXTURE_SOURCES` already checked that binary's age
      against the production headers it links; nothing in this sequence built it, so the check was
      guarding a binary that only an unrecorded manual build had produced. A separate invocation
      from step 00 so that each recorded argv stays the command it was recorded as.

**Where the two sets of per-scenario logs come from.** Both runners write raw logs into a fresh
temporary directory unless they are told otherwise, and a temporary directory is the wrong place for
evidence a record points at: a reader of this record is asked to believe that the logs in
`release_ordering_scenarios/` and `scenario_logs/` are the ones *this* run produced, and a path printed
into captured stdout is not a mechanism. So this runner tells both where to write, by environment
variable, and the step that writes them is inside the recorded command list:

  * step 06 gets `PHASE5_RELEASE_ORDERING_EVIDENCE_DIR`, and the recorder reads every scenario's log
    back;
  * step 05 gets `PHASE5_COMMANDER_INTEGRATION_EVIDENCE_DIR`. The integration suite is one of the
    verifier's discovered modules, so its eighteen logs are written by the verifier's own run of it --
    and the recorder then requires every log in that directory to have been written *after this run
    started*, because a log left behind by an earlier run is exactly the stale-binary evidence the
    delivery's own residual-limits item 8 describes.

Freshness of a log is not freshness of the thing that wrote it, so the recorder also compares each
functional fixture's binary against every source it is built from (`FIXTURE_SOURCES`). That is the
comparison the integration suite makes for itself against one file, made against all of them, and made
here rather than by widening the suite.

Neither variable is required for the commands to be the plan's commands: they add a destination, not an
argument, and with neither set the suites behave as they always did.
"""

import json
import os
import re
import subprocess
import sys
import time
from pathlib import Path

EVIDENCE_DIR = Path(__file__).resolve().parent
REPO_ROOT = EVIDENCE_DIR.parents[1]
PX4_DIR = REPO_ROOT / "PX4-Autopilot"

COMMANDS = (
    ("00_build_release_ordering", PX4_DIR,
     ["ninja", "-C", "build/px4_sitl_test", "functional-Phase5ReleaseOrdering"], 1800),
    # The ninth round's build step, for the same reason as step 00 and one more. The Commander
    # integration suite is run by the verifier (step 05) rather than by a step of its own, and it
    # asserts that its binary is not older than `Phase5CommanderDisarmTest.cpp`; the round-9 edit to
    # that file therefore leaves the binary stale until something rebuilds it. Until now nothing in
    # this sequence did: the binary was there because it had been built by hand in an earlier round,
    # which is precisely the "a build this runner merely assumes happened" the note above rules out,
    # and `FIXTURE_SOURCES` was already checking the age of a file no recorded command produced. It
    # is a separate invocation from step 00 rather than one command building both targets, so that
    # each recorded argv stays the command it was recorded as.
    ("00b_build_commander_disarm", PX4_DIR,
     ["ninja", "-C", "build/px4_sitl_test", "functional-Phase5CommanderDisarm"], 1800),
    ("01_commander_disarm_test", PX4_DIR,
     ["/usr/bin/python3", "test/phase5_commander_disarm_test.py"], 900),
    ("02_rollout_snapshot_test", PX4_DIR,
     ["/usr/bin/python3", "test/phase5_rollout_snapshot_test.py"], 900),
    ("03_make_px4_sitl_default", PX4_DIR,
     ["make", "px4_sitl_default"], 3600),
    ("04_g001_verifier_gate", REPO_ROOT,
     ["/usr/bin/python3", "tests/test_g001_phase5_verifier_gate.py"], 1800),
    ("05_verify_phase5", REPO_ROOT,
     ["/usr/bin/python3", "scripts/verify_phase5.py",
      "--evidence-dir", "outputs/phase5_commander_stop_verification"], 3600),
    ("06_release_ordering_scenarios", PX4_DIR,
     ["/usr/bin/python3", "test/phase5_release_ordering_test.py"], 900),
)

# Where the release-ordering wrapper is told to put its per-scenario logs. The wrapper defaults to a
# fresh temporary directory and prints its path, which is fine for a one-off run and useless for a
# record: the point of this step is that the situations *ran*, one process each, and the wrapper's
# own stdout names its test methods rather than the scenarios. Each scenario's raw log -- real cwd,
# real argv, real exit status and both streams -- is what says which situations ran, so it is written
# inside this evidence directory where a reader of this record can find it.
RELEASE_ORDERING_EVIDENCE_DIR = EVIDENCE_DIR / "release_ordering_scenarios"

# Where the integration suite's per-scenario logs go. Same reason as the directory above, one level
# further in: the suite is run by the verifier (step 05) rather than by a step of its own, so pointing
# it here is what makes "these logs came from this run" a fact about the record instead of a claim
# about a path someone read once. The freshness check in `main` is what holds it to that -- see the
# module docstring and residual-limits item 8 of `REVIEW_HANDOFF.md`.
SCENARIO_LOG_DIR = EVIDENCE_DIR / "scenario_logs"

# The functional fixtures the suites in this sequence execute, each with the production sources it
# links. The integration suite checks its own binary against `Phase5CommanderDisarmTest.cpp` and
# nothing else, and that is not a bound on the whole of what the binary contains -- the delivery
# shipped one round of logs from a binary that predated a write to `Phase5DisarmAcceptance.h`, and the
# suite's gate passed them (residual-limits item 8 of `REVIEW_HANDOFF.md`). The check below is the
# same comparison made against every source the fixture is built from, done here rather than by
# widening the suite, because widening the suite is a change to a test file no review asked for. It
# fails closed: a pending relink fails this sequence and says to run ninja.
FIXTURE_SOURCES = {
    "functional-Phase5CommanderDisarm": (
        "src/modules/commander/Commander.cpp",
        "src/modules/commander/Phase5DisarmAcceptance.h",
        # Included by the fixture at `Phase5CommanderDisarmTest.cpp:128` and omitted here until an
        # independent sweep of the frozen revision pointed out that the list is what the freshness
        # check is made of: with it missing, a change to the handshake header alone would leave this
        # binary stale and still pass. The two fixtures are built from different subsets of the same
        # policy, and the list has to be the subset each one actually links.
        "src/modules/fw_mode_manager/runway_takeoff/Phase5DisarmHandshake.h",
        "src/modules/commander/Phase5CommanderDisarmTest.cpp",
        # Round 6 put the stop-dwell evidence-coverage rule into the arbiter, and
        # `Phase5DisarmAcceptance.h` includes `Phase5Rollout.h` for the bounds it validates against --
        # so this header is compiled into the fixture through a source that was already listed,
        # while not being listed itself. `ninja -C build/px4_sitl_test -n functional-Phase5CommanderDisarm`
        # after the round-6 edit reports the relink, which is the same demonstration the note above
        # records for the handshake header: the list is what the freshness check is made of, and a
        # dependency missing from it is a stale binary that passes. The arbiter's *definition* is not
        # listed because this fixture does not link it -- only the header reaches it, through the
        # acceptance policy's own include.
        "src/modules/fw_mode_manager/runway_takeoff/Phase5Rollout.h",
    ),
    "functional-Phase5ReleaseOrdering": (
        "src/modules/fw_mode_manager/FixedWingModeManager.cpp",
        "src/modules/fw_mode_manager/runway_takeoff/Phase5DisarmHandshake.h",
        "src/modules/fw_mode_manager/Phase5ReleaseOrderingTest.cpp",
        # Round 6's two files, both genuinely linked: the mode manager includes the arbiter's header
        # and the fixture's object list carries `Phase5Rollout.cpp.o`, and ninja reports both as dirty
        # after the round-6 edit. Listed here rather than only on the commander fixture because the
        # two fixtures link different subsets, which is what the note above says the lists have to be.
        "src/modules/fw_mode_manager/runway_takeoff/Phase5Rollout.h",
        "src/modules/fw_mode_manager/runway_takeoff/Phase5Rollout.cpp",
    ),
}

FIXTURE_BINARY_DIR = PX4_DIR / "build" / "px4_sitl_test"

# The suites the verifier is required to discover and run. Matched against the verifier's own output,
# because "the verifier passed" and "the verifier ran the new tests" are different claims.
#
# The integration suite is named here as well as the two step-12 commands: it is the one that executes
# the real Commander, and the verifier discovers it by its filename rather than being told about it, so
# a verifier that never mentions it is a verifier that never ran it. The release-ordering wrapper is
# named for the same reason on the other side of the boundary -- it is the suite that runs both real
# modules against each other, which is the coverage finding R4 asked for.
MUST_BE_DISCOVERED = (
    "phase5_commander_disarm_test.py",
    "phase5_rollout_snapshot_test.py",
    "phase5_commander_disarm_integration_test.py",
    "phase5_release_ordering_test.py",
    # The R1 finding's own proof lives here -- the mission-completion ordering, in both schedules, run
    # through the production mode manager -- and the differential that stages a pre-change tree from
    # the same driver. Naming it here is what ties this record to those two suites rather than to the
    # four the earlier findings are about.
    "phase5_navigator_landing_binding_test.py",
)

# The Commander integration suite's own scenarios this record names, for the reason
# `RELEASE_ORDERING_SCENARIOS` is named rather than trusted to the wrapper: the suite compares its
# list against the binary's, so the scenarios *do* run -- but a revision whose only new coverage is
# this round's, and whose driver list was updated to match a binary that also lost the scenario,
# would pass every check here without the new situation having run at all. One name, because this
# round added one; the list is not the suite's list and is not meant to be.
REQUIRED_COMMANDER_SCENARIOS = (
    "a_foreign_status_holds_the_session_and_a_verified_exit_restarts_the_dwell",
)

# The situations the release-ordering fixture is required to have run, by name. The wrapper already
# compares its own list against the binary's in both directions; naming them here as well ties this
# record to the specific situations the finding named -- an unconfirmed release, the confirmation's
# delay, a refusal, and a flight that ends between the confirmation and the initialization. The last
# two are the eighth review's R1: the arm cycle ending under a held installation, and the arm cycle
# ending without the boundary ever seeing either edge of it. They are named here for the same reason
# as the four above, and the reason is not symmetric -- after the seventh round this record named the
# situations the *earlier* findings asked for, so a revision whose only new coverage was the eighth
# review's would have passed this step without any of it having run.
RELEASE_ORDERING_SCENARIOS = (
    # Listed in the wrapper's own order, so the two lists can be read against each other.
    "a_matching_geometry_alone_never_starts_the_roll",
    "the_confirmation_the_real_commander_gives_is_what_starts_the_roll",
    "a_refused_installation_never_starts_the_roll",
    "a_confirmation_that_outlives_its_flight_never_starts_the_roll",
    "a_confirmation_that_outlives_its_arm_cycle_never_starts_the_roll",
    "a_confirmation_from_a_cycle_the_boundary_never_saw_never_starts_the_roll",
)

UNITTEST_SUMMARY = re.compile(r"^Ran (?P<tests>\d+) tests? in ", re.MULTILINE)
UNITTEST_VERDICT = re.compile(r"^(?P<verdict>OK|FAILED)", re.MULTILINE)
CHECK_SUMMARY = re.compile(r"^SUMMARY checks=(?P<checks>\d+) failures=(?P<failures>\d+)$", re.MULTILINE)


def run_one(label, cwd, argv, timeout):
    """Run one command and return everything the plan asks to be recorded about it."""
    environment = None

    if label == "06_release_ordering_scenarios":
        environment = dict(os.environ, PHASE5_RELEASE_ORDERING_EVIDENCE_DIR=str(RELEASE_ORDERING_EVIDENCE_DIR))

    elif label == "05_verify_phase5":
        # The verifier runs the integration suite with `os.environ.copy()` plus its own marker, so the
        # variable set here reaches the suite two processes down and decides where its eighteen logs
        # are written. Without it they go to a temporary directory and this record could only point at
        # them by quoting a path out of stdout.
        environment = dict(os.environ,
                           PHASE5_COMMANDER_INTEGRATION_EVIDENCE_DIR=str(SCENARIO_LOG_DIR))

    started = time.monotonic()
    completed = subprocess.run(
        argv,
        cwd=str(cwd),
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        timeout=timeout,
        env=environment,
    )
    elapsed = time.monotonic() - started
    output = completed.stdout.decode("utf-8", "replace")

    record = {
        "label": label,
        "cwd": str(cwd),
        "argv": argv,
        "exit_code": completed.returncode,
        "elapsed_seconds": round(elapsed, 3),
        "output": output,
    }

    summary = UNITTEST_SUMMARY.search(output)
    if summary:
        record["tests_run"] = int(summary.group("tests"))

    verdict = UNITTEST_VERDICT.search(output)
    if verdict:
        record["verdict"] = verdict.group("verdict")

    checks = CHECK_SUMMARY.search(output)
    if checks:
        record["harness_checks"] = int(checks.group("checks"))
        record["harness_failures"] = int(checks.group("failures"))

    return record


def main() -> int:
    records = []
    problems = []

    # Wall clock, taken before the first command runs. The per-scenario logs the integration suite
    # writes are required to be newer than this, so a log directory that survived from an earlier run
    # -- or from a binary that predates the sources it claims to exercise -- fails the sequence rather
    # than being reported as this run's evidence.
    run_started = time.time()

    for label, cwd, argv, timeout in COMMANDS:
        print("=" * 78)
        print("%s" % label)
        print("cwd:  %s" % cwd)
        print("argv: %s" % " ".join(argv))
        print("=" * 78, flush=True)

        record = run_one(label, cwd, argv, timeout)
        records.append(record)

        print(record["output"])
        print("exit code: %d  (%.1f s)" % (record["exit_code"], record["elapsed_seconds"]))
        if "tests_run" in record:
            print("tests run: %d  verdict: %s" % (record["tests_run"], record.get("verdict")))
        print(flush=True)

        (EVIDENCE_DIR / ("%s.stdout.txt" % label)).write_text(record["output"], encoding="utf-8")

        if record["exit_code"] != 0:
            problems.append("%s exited %d" % (label, record["exit_code"]))

        # A suite that ran nothing is not a suite that passed, and the exit code cannot tell them
        # apart on its own.
        if "test" in argv[-1] and record.get("tests_run", 0) == 0:
            problems.append("%s ran no tests" % label)

    # The verifier's own output has to name both new suites: it discovers tests by filename, so a
    # suite it never mentions is a suite it never ran.
    verifier_output = next(r["output"] for r in records if r["label"] == "05_verify_phase5")

    for suite in MUST_BE_DISCOVERED:
        if suite not in verifier_output:
            problems.append("scripts/verify_phase5.py never mentions %s" % suite)

    # The integration suite's own logs, read back for the same reason the release-ordering logs are:
    # the verifier's summary says the suite ran and passed, and these say *when*. A log older than
    # this run is a log some earlier run wrote, and reporting it as this run's evidence is the
    # failure the delivery's residual-limits item 8 describes -- a green gate around a binary that
    # was not a build of the sources under test.
    scenario_logs = {}

    for log in sorted(SCENARIO_LOG_DIR.glob("*.log")):
        written = log.stat().st_mtime
        fresh = written >= run_started
        scenario_logs[log.name] = {"written_by_this_run": fresh, "mtime": written}

        if not fresh:
            problems.append("the scenario log %s predates this run, so it is not evidence about this "
                            "revision" % log.name)

    if not scenario_logs:
        problems.append("no per-scenario logs in %s: the integration suite either did not run or did "
                        "not write where it was told to" % SCENARIO_LOG_DIR)

    # This round's scenario by name, read off its own log rather than off the wrapper's verdict. The
    # log's header is written by the suite from the process it launched, so the exit status checked
    # here is the one that process really returned, and the file name is the scenario as gtest
    # reported it -- the wrapper names each log after the scenario it filtered for.
    commander_scenarios = {}

    for scenario in REQUIRED_COMMANDER_SCENARIOS:
        name = "%s.log" % scenario
        log = SCENARIO_LOG_DIR / name
        entry = {"log": str(log.relative_to(REPO_ROOT)), "ran": name in scenario_logs}

        if entry["ran"]:
            text = log.read_text(encoding="utf-8", errors="replace")
            lines = text.splitlines()
            entry["exit_code"] = lines[2].split("=", 1)[1] if len(lines) > 2 else "?"
            entry["passed"] = entry["exit_code"] == "0"
            entry["written_by_this_run"] = log.stat().st_mtime >= run_started

        else:
            entry["passed"] = False

        commander_scenarios[scenario] = entry

        if not entry["passed"]:
            problems.append("the Commander scenario %s did not run and pass (%s)"
                            % (scenario, entry["log"]))

    # The fixtures' own age, against every source they are built from. A log written by this run from a
    # binary older than its sources is fresh evidence about a revision that no longer exists, which is
    # the shape residual-limits item 8 records, so the binaries are checked here as well as the logs.
    fixtures = {}

    for name, sources in FIXTURE_SOURCES.items():
        binary = FIXTURE_BINARY_DIR / name

        if not binary.is_file():
            problems.append("the fixture binary %s is not there, so no suite can have run this "
                            "revision's scenarios" % name)
            fixtures[name] = {"exists": False}
            continue

        newest_source = max((PX4_DIR / source).stat().st_mtime for source in sources)
        binary_mtime = binary.stat().st_mtime
        current = binary_mtime >= newest_source
        fixtures[name] = {
            "exists": True,
            "newer_than_every_source_it_links": current,
            "binary_mtime": binary_mtime,
            "newest_source_mtime": newest_source,
        }

        if not current:
            problems.append("the fixture binary %s is older than the sources it links, so the "
                            "scenarios it ran were not a build of this revision; run "
                            "`ninja -C build/px4_sitl_test %s`" % (name, name))

    # The wrapper's per-scenario logs, read back one by one. The wrapper asserts internally that every
    # planned scenario ran and passed, but its verdict alone would leave this record unable to say
    # *which* situations ran, and its stdout names unittest methods rather than scenarios -- so the
    # scenario names are read off the logs the wrapper wrote, each of which carries the real cwd, argv,
    # exit status and streams for one situation in one process. A missing log is a situation that did
    # not run; a log whose recorded exit status is not zero is a situation that ran and failed.
    scenarios_run = {}

    for name in RELEASE_ORDERING_SCENARIOS:
        log = RELEASE_ORDERING_EVIDENCE_DIR / ("%s.log" % name)
        record = {"log": str(log.relative_to(REPO_ROOT)), "ran": log.is_file()}

        if record["ran"]:
            text = log.read_text(encoding="utf-8", errors="replace")
            record["exit_code"] = text.splitlines()[2].split("=", 1)[1] if "\n" in text else "?"
            record["passed"] = record["exit_code"] == "0"
            record["written_by_this_run"] = log.stat().st_mtime >= run_started

            if not record["written_by_this_run"]:
                problems.append("the release ordering log %s predates this run, so it is not evidence "
                                "about this revision" % name)
        else:
            record["passed"] = False

        scenarios_run[name] = record

        if not record["passed"]:
            problems.append("the release ordering scenario %s did not run and pass (%s)"
                            % (name, record["log"]))

    report = {
        "commands": [{k: v for k, v in r.items() if k != "output"} for r in records],
        "verifier_discovered": {suite: (suite in verifier_output) for suite in MUST_BE_DISCOVERED},
        "release_ordering_scenarios": scenarios_run,
        "commander_scenarios": commander_scenarios,
        "scenario_logs_written_by_this_run": scenario_logs,
        "fixtures_newer_than_their_sources": fixtures,
        "problems": problems,
    }
    (EVIDENCE_DIR / "mandated_sequence.json").write_text(
        json.dumps(report, indent=2, sort_keys=True) + "\n", encoding="utf-8")

    print("=" * 78)
    if problems:
        print("PROBLEMS:")
        for problem in problems:
            print("  - %s" % problem)
        return 1

    print("every mandated command ran, the verifier discovered and ran the new suites, the release "
          "ordering fixture ran all %d situations, and every per-scenario log was written by this "
          "run" % len(RELEASE_ORDERING_SCENARIOS))
    return 0


if __name__ == "__main__":
    sys.exit(main())

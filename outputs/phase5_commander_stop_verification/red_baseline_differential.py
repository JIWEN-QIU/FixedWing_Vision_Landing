#!/usr/bin/env python3
"""Run this goal's new tests against the *pre-change* sources, and record what fails.

Plan step 2 asks for failing tests that prove each observed gap before the production change, and
says static string checks are not a substitute for executed tests. This script is the executed
evidence for that: it builds a throwaway overlay of the repository in which the files this goal
changed are replaced by the copies taken in step 1 (`baseline/`), and then runs the new suites
against that overlay with nothing else altered.

Nothing here writes to the repository. The overlay is a temporary directory; only its output is kept.

Two runs, one per gap that has a test at all:

  * `commander` -- `test/phase5_commander_disarm_test.py` against the baseline `Commander.hpp`,
    `Commander.cpp`, `FixedWingModeManager.cpp`/`.hpp` and `msg/`. The Commander-side policy this
    goal adds does not exist in those files, so the suite cannot even build its harness; the seam
    checks fail on their own before that. This is the red state for gap (a) -- Commander's status
    adapter did not carry the boot/session identity, so no session could be bound -- and for gap (b)
    at the level it is actually fixed, which is Commander's decision rather than the predicate it
    reads.

  * `rollout` -- `test/phase5_rollout_snapshot_test.py` against the baseline `Phase5Rollout.h`/`.cpp`.
    This is the red state for gap (b) as the rollout sees it and for gap (c): the speed-sample age
    the stop dwell is now measured against did not exist, so the extended suite fails.

The failures are the deliverable. A run that *passed* here would mean the tests do not distinguish
the change from the baseline, which is the thing they exist to do.
"""

import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

EVIDENCE_DIR = Path(__file__).resolve().parent
REPO_ROOT = EVIDENCE_DIR.parents[1]
PX4_DIR = REPO_ROOT / "PX4-Autopilot"
BASELINE_DIR = EVIDENCE_DIR / "baseline"

# Every changed path, and the baseline copy that stands in for it. Directories are copied whole.
OVERLAYS = {
    "src/modules/commander/Commander.hpp": "src/modules/commander/Commander.hpp",
    "src/modules/commander/Commander.cpp": "src/modules/commander/Commander.cpp",
    "src/modules/fw_mode_manager/FixedWingModeManager.hpp": "src/modules/fw_mode_manager/FixedWingModeManager.hpp",
    "src/modules/fw_mode_manager/FixedWingModeManager.cpp": "src/modules/fw_mode_manager/FixedWingModeManager.cpp",
    "src/modules/fw_mode_manager/fw_mode_manager_params.c": "src/modules/fw_mode_manager/fw_mode_manager_params.c",
    "src/modules/fw_mode_manager/runway_takeoff/Phase5Rollout.h":
        "src/modules/fw_mode_manager/runway_takeoff/Phase5Rollout.h",
    "src/modules/fw_mode_manager/runway_takeoff/Phase5Rollout.cpp":
        "src/modules/fw_mode_manager/runway_takeoff/Phase5Rollout.cpp",
    "msg/CMakeLists.txt": "msg/CMakeLists.txt",
    "msg/Phase5RolloutStatus.msg": "msg/Phase5RolloutStatus.msg",
}


def build_overlay(work: Path) -> Path:
    """A hardlinked copy of the PX4 tree, at the baseline revision, carrying the new tests.

    Hardlinks rather than a copy because the tree is 1.3 GB and this is a throwaway: a link costs an
    inode entry, not the file. The consequence to be careful about is that writing *through* an
    existing link would edit the repository -- so every substituted file is unlinked first, which
    removes only this directory's link, and then written fresh. Nothing in this script opens anything
    in the repository for writing.
    """
    overlay = work / "PX4-Autopilot"

    subprocess.run(
        ["cp", "-al", "--reflink=never", str(PX4_DIR), str(overlay)],
        check=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
    )

    for relative, baseline_relative in OVERLAYS.items():
        source = BASELINE_DIR / baseline_relative
        if not source.exists():
            raise SystemExit("the baseline copy of %s is missing; step 1 did not record it" % baseline_relative)

        destination = overlay / relative
        destination.unlink()                       # drops this directory's link, not the file
        shutil.copyfile(source, destination)

    # The new production headers are removed rather than replaced: they do not exist at baseline, and
    # their absence is part of what the red state shows.
    for header in (overlay / "src" / "modules" / "fw_mode_manager" / "runway_takeoff" / "Phase5DisarmHandshake.h",
                   overlay / "src" / "modules" / "commander" / "Phase5DisarmAcceptance.h"):
        header.unlink(missing_ok=True)

    # The suites themselves are taken from the working tree unchanged. A test that was also reverted
    # would prove nothing.
    for name in ("phase5_commander_disarm_test.py", "phase5_commander_disarm_harness.cpp",
                 "phase5_rollout_snapshot_test.py", "phase5_rollout_snapshot_harness.cpp"):
        destination = overlay / "test" / name
        destination.unlink()
        shutil.copyfile(PX4_DIR / "test" / name, destination)

    return overlay


def rewrite_paths(overlay: Path, test_name: str) -> None:
    """Point a copied suite at the overlay instead of the repository.

    The suites anchor every path to `Path(__file__).resolve().parents[2]`, which in the overlay is
    the overlay rather than the repository -- so nothing needs rewriting for the PX4 paths. The one
    thing that does is the rollout suite's `REPO_ROOT`, which it uses to locate the arbiter; that
    already resolves inside the overlay too. This function exists to make that explicit and to fail
    loudly if the anchor ever moves.
    """
    text = (overlay / "test" / test_name).read_text(encoding="utf-8")

    if "parents[2]" not in text:
        raise SystemExit("%s no longer anchors its paths to the file; this differential cannot "
                         "redirect it safely" % test_name)


def run(overlay: Path, test_name: str) -> tuple:
    rewrite_paths(overlay, test_name)
    completed = subprocess.run(
        [sys.executable, str(overlay / "test" / test_name)],
        cwd=str(overlay),
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        timeout=900,
    )
    return completed.returncode, completed.stdout.decode("utf-8", "replace")


# The two inputs `Phase5Rollout::deferLandingDisarm` is asked about in the gap's own terms. The
# predicate is unchanged between the baseline and the working tree -- the fix for this gap is in
# Commander, not in the predicate -- so this probe compiles against both and prints the same answers
# from both. That is the point: it is the *evidence for the gap*, not a test of the fix.
GAP_PROBE = r"""
#include "Phase5Rollout.h"
#include <cstdio>

using namespace runwaytakeoff;

static void probe(const char *name, const Phase5Rollout::StatusView &status, uint64_t now_us)
{
	const bool defers = Phase5Rollout::deferLandingDisarm(status, now_us);
	std::printf("PROBE %s deferLandingDisarm=%s\n", name, defers ? "true" : "false");
}

int main()
{
	const uint64_t now_us = 10'000'000;
	const uint64_t fresh_us = now_us - 20'000;

	Phase5Rollout::StatusView missing{};
	probe("a_status_nobody_published", missing, now_us);

	Phase5Rollout::StatusView stale{};
	stale.received = true;
	stale.timestamp = now_us - Phase5Rollout::kStatusMaxAgeUs - 1;
	stale.protocol_version = Phase5Rollout::kStatusProtocolVersion;
	stale.session_active = true;
	stale.defer_disarm = true;
	probe("a_status_from_a_publisher_that_stopped", stale, now_us);

	Phase5Rollout::StatusView foreign_protocol = stale;
	foreign_protocol.timestamp = fresh_us;
	foreign_protocol.protocol_version = Phase5Rollout::kStatusProtocolVersion + 1;
	probe("a_status_from_another_build", foreign_protocol, now_us);

	Phase5Rollout::StatusView asking = stale;
	asking.timestamp = fresh_us;
	probe("a_live_status_asking_for_the_hold", asking, now_us);
	return 0;
}
"""


def run_gap_probe(work: Path, include_dirs: dict) -> str:
    """Compile and run the gap probe against one tree's `Phase5Rollout.h`."""
    source = work / "gap_probe.cpp"
    source.write_text(GAP_PROBE, encoding="utf-8")
    binary = work / "gap_probe"

    command = ["g++", "-std=gnu++17", "-O1", "-Wall", "-Wextra", "-Werror"]
    for path in include_dirs:
        command += ["-I", str(path)]
    command += ["-o", str(binary), str(source)]

    compiled = subprocess.run(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=300)

    if compiled.returncode != 0:
        return "the probe did not compile:\n" + compiled.stdout.decode("utf-8", "replace")

    ran = subprocess.run([str(binary)], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=300)
    return ran.stdout.decode("utf-8", "replace")


def report_gap_probe(work: Path) -> None:
    """The predicate's answers on the inputs the gap is about, from both trees.

    Compiled twice, once against each `Phase5Rollout.h`, and it prints the same five lines both
    times -- which is the finding, not a defect in the probe. `deferLandingDisarm` is unchanged
    between the baseline and the working tree: it already failed closed on a missing, stale or
    foreign-protocol status. What was missing was never the predicate's answer; it was that the
    predicate's answer was the *only* thing Commander consulted, so "do not defer" meant the landing
    auto-disarm went back to running on `COM_DISARM_LAND` -- a timer that measures how long the
    landing estimate has said `landed`, which is not the same question as whether the aircraft
    stopped.

    That is why the fix for this gap is not in this file. It is a Commander-side policy that holds on
    a status it cannot account for, and the red evidence for it is the compile-level failure of the
    Commander suite below: against these sources, the policy the suite drives does not exist.
    """
    print("=" * 78)
    print("GAP PROBE: what the deferral predicate answers when it cannot account for the status")
    print("=" * 78)

    baseline_include = work / "baseline_include"
    baseline_include.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(BASELINE_DIR / "src/modules/fw_mode_manager/runway_takeoff/Phase5Rollout.h",
                    baseline_include / "Phase5Rollout.h")

    print("-- against the baseline Phase5Rollout.h --")
    print(run_gap_probe(work, [baseline_include]))
    print("-- against the working-tree Phase5Rollout.h --")
    print(run_gap_probe(work, [PX4_DIR / "src/modules/fw_mode_manager/runway_takeoff"]))
    print()


def main() -> int:
    with tempfile.TemporaryDirectory(prefix="phase5_baseline_differential_") as work_dir:
        overlay = build_overlay(Path(work_dir))

        report_gap_probe(Path(work_dir))

        failures = 0

        for label, test_name in (("commander", "phase5_commander_disarm_test.py"),
                                 ("rollout", "phase5_rollout_snapshot_test.py")):
            print("=" * 78)
            print("RED RUN %s: %s against the baseline sources" % (label, test_name))
            print("=" * 78)

            code, output = run(overlay, test_name)
            print(output)
            print("exit code: %d" % code)
            print()

            # The point of the run is that it fails. A green run would mean the suite cannot tell
            # the change from the baseline.
            if code == 0:
                print("UNEXPECTED: %s passed against the baseline sources, so it does not "
                      "distinguish the change from it" % test_name)
                failures += 1
            else:
                print("as expected: %s fails against the baseline sources" % test_name)

            print()

        return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())

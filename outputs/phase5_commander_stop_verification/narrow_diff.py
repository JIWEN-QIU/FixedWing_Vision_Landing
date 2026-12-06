#!/usr/bin/env python3
"""Regenerate `narrow_diff.patch`: exactly what this goal changed, and nothing else.

The repository was already dirty when this task began -- earlier Phase 5 goals and the Phase 3/4
work left modifications in the tree, and the plan's step 1 requires them preserved rather than
reset. So `git diff` is the wrong instrument here: it would report the whole pre-existing dirty
state as if this goal had caused it, and the plan's "submit a narrow diff" would be unanswerable.

What is reported instead is the difference between two sets of files that are both fully known:

  * `baseline/` -- copies of the files this goal *might* touch, taken in step 1 before any
    production edit, recorded with their SHA-256 in `01_baseline_sha256_px4.txt`;
  * `GIT_BASELINE` -- tracked files this goal changed whose pre-change content is recoverable
    exactly, because the submodule is clean at `HEAD` for them and their whole diff against `HEAD`
    is this goal's. `git show HEAD:<path>` is the pre-change text, and the change is asserted to be
    additions-only, so a deletion smuggled into one of these files fails here instead of passing
    quietly. Step 1 did not take a copy of `src/modules/commander/CMakeLists.txt`; without this set
    its one-line change would have appeared in no diff at all.
  * the working tree as it stands now.

A file that is byte-identical between the two is not in the patch, which is how the four baseline
files that turned out not to need changing are excluded. A file this goal added has no baseline
copy and is reported as a new file. Nothing outside this list can appear, so the patch cannot
silently grow to include someone else's work.

`CARRIED` is the exception, and it is reported rather than patched. Six test files under `test/`
are untracked -- created by earlier Phase 5 goals, never committed, so `HEAD` has no copy -- and
this goal edited them. Step 1 did not anticipate them, so no pre-change copy exists anywhere, and
a diff cannot be manufactured without inventing one. They are instead named here with their current
SHA-256, so a reviewer can fix which revision they are reading, and again in the delivery's
residual-limits section. The hash is the honest half of the disclosure; the missing pre-change text
is the half that cannot be supplied.

The fifth entry was added in rework round 4. The file was already edited by an earlier round of this
goal -- it is the suite that pins the session record's wiring as exact text -- and it was missing
from this list, which an independent cross-cut review of round 4 flagged: a reader of the patch was
told four untracked files had been edited while five had. The round-4 edit to it is described where
the entry is.

The sixth entry was added in rework round 5, for the same reason and found the same way: by reading
the sets against the tree rather than by trusting the list. It is the mutation probe for that suite,
and it is `CARRIED` for the same structural reason as the five above -- untracked, no baseline, and
edited by this goal, which has appended a mutation to it in most of its rework rounds. It is not
collected as a test (it is named `*_probe.py` on purpose, so that a tool run deliberately against a
mutated tree is never picked up by the suite it audits), but it is a file this goal changed, and a
file this goal changed that appears in no set is a hole in the disclosure whether or not it is
collected. The round-5 mutation added to it is described where the entry is.

A reader should take the two additions above as a statement about the method as well as about the
counts: this list is maintained by hand, it has now been incomplete twice, and the honest response
is to read `CARRIED` against `git status` rather than to assume a round updated it.

The output is a `diff -u` in the usual shape, with `a/` and `b/` prefixes, so it applies with
`git apply -p1` from the PX4 root.
"""

import difflib
import hashlib
import subprocess
import sys
from pathlib import Path

EVIDENCE_DIR = Path(__file__).resolve().parent
REPO_ROOT = EVIDENCE_DIR.parents[1]
PX4_DIR = REPO_ROOT / "PX4-Autopilot"
BASELINE_DIR = EVIDENCE_DIR / "baseline"
OUTPUT = EVIDENCE_DIR / "narrow_diff.patch"

# The files this goal added. They have no baseline copy by construction, so they are listed rather
# than discovered -- a file appearing here without being in this list is a file nobody reviewed.
ADDED = (
    "msg/Phase5DisarmHandshakeAck.msg",
    "msg/Phase5DisarmHandshakeRequest.msg",
    "src/modules/commander/Phase5CommanderDisarmTest.cpp",
    "src/modules/commander/Phase5DisarmAcceptance.h",
    "src/modules/fw_mode_manager/runway_takeoff/Phase5DisarmHandshake.h",
    "test/phase5_commander_disarm_harness.cpp",
    "test/phase5_commander_disarm_integration_test.py",
    "test/phase5_commander_disarm_test.py",
    # Added by rework round 2 (finding R4): the cross-module release ordering fixture and its runner.
    "src/modules/fw_mode_manager/Phase5ReleaseOrderingTest.cpp",
    "test/phase5_release_ordering_test.py",
)

# Tracked files this goal changed whose pre-change content is exactly `git show HEAD:<path>`. Each is
# asserted to be additions-only below: the submodule is clean at HEAD for all of them, so if a
# deletion ever appeared in one, it would be a change nobody declared.
#
# The set was found by asking which tracked modified files mention this goal's own identifiers
# (`Phase5Disarm*`, `phase5_disarm`, `speed_sample_us`, `kSpeedSampleMaxAgeUs`, `speedSampleFresh`);
# five answered, four of them are in `baseline/`, and this is the fifth.
GIT_BASELINE = (
    "src/modules/commander/CMakeLists.txt",
    # Added by rework round 2: the `px4_add_functional_gtest` target for the release ordering fixture.
    # Tracked and clean at HEAD, so its pre-change text is `git show HEAD:<path>` and its change is
    # additions-only.
    "src/modules/fw_mode_manager/CMakeLists.txt",
)

# Test files this goal edited that no baseline can be taken for: untracked since earlier Phase 5
# goals created them, so `HEAD` has no copy, and step 1 -- which copied the files this goal expected
# to touch -- did not include them. They are declared and hashed, not diffed. See the module
# docstring.
CARRIED = (
    "test/phase5_navigator_landing_binding_harness.cpp",
    "test/phase5_phase3_differential_harness.cpp",
    "test/phase5_phase3_differential_test.py",
    # Named by rework round 2. It was edited this round -- the mission-completion fix moved a count in
    # the binding suite it drives -- and it is untracked like the three above, so the same disclosure
    # applies: the hash, not the delta.
    "test/phase5_navigator_landing_binding_test.py",
    # Named by rework round 4, having been edited by an earlier round of this goal without being
    # declared here. It pins the session record's inputs as exact text, and the R1 correction's
    # false-keep half changed the exact text of the loiter branch -- the completion is now cleared
    # with the loiter stamp, inside that branch -- so the pin was extended to the new form rather
    # than loosened: both clearings are still asserted verbatim. The missing pre-change text is the
    # same disclosure as the three above, and it is why this file is reported rather than diffed.
    "test/phase5_session_record_snapshot_test.py",
    # Named by rework round 5, for round 4's reason and found the same way: it is untracked, this
    # goal has edited it in most of its rounds, and it was in none of the three sets -- so a reader
    # of this list was told five untracked files had been edited while six had. It is the mutation
    # probe for the snapshot suite above; round 5 added the mutation that pries the loiter stamp off
    # the transition it is read from and back onto the cycle's `now`, which is the delivered pre-
    # correction shape, and it is the record-suite-level half of that correction. Being a probe
    # rather than a collected test does not change the disclosure: the question this set answers is
    # "which files did this goal change", not "which files does the gate run".
    "test/phase5_session_record_mutation_probe.py",
)


def git_show_head(relative: str) -> str:
    """The file as the submodule's HEAD has it, or a hard stop if HEAD does not have it at all."""
    completed = subprocess.run(
        ["git", "show", "HEAD:%s" % relative],
        cwd=str(PX4_DIR),
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )

    if completed.returncode != 0:
        raise SystemExit(
            "%s was declared recoverable from git HEAD and git cannot produce it: %s"
            % (relative, completed.stderr.decode("utf-8", "replace").strip())
        )

    return completed.stdout.decode("utf-8")


def sha256_of(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def baseline_relative(baseline_path: Path) -> str:
    """The repository-relative path a copy in `baseline/` stands for."""
    return baseline_path.relative_to(BASELINE_DIR).as_posix()


def unified(relative: str, old: str, new: str) -> str:
    return "".join(
        difflib.unified_diff(
            old.splitlines(keepends=True),
            new.splitlines(keepends=True),
            fromfile="a/%s" % relative,
            tofile="b/%s" % relative,
            n=3,
        )
    )


def main() -> int:
    if not BASELINE_DIR.is_dir():
        raise SystemExit("no baseline/ directory; step 1 did not record one")

    chunks = []
    changed = []
    unchanged = []
    added = set()

    for baseline_path in sorted(BASELINE_DIR.rglob("*")):
        if not baseline_path.is_file():
            continue

        relative = baseline_relative(baseline_path)
        working_path = PX4_DIR / relative

        if not working_path.exists():
            raise SystemExit("%s was in the baseline and is gone from the tree; this goal does not "
                             "delete files, so something else removed it" % relative)

        old = baseline_path.read_text(encoding="utf-8")
        new = working_path.read_text(encoding="utf-8")

        if old == new:
            unchanged.append(relative)
            continue

        chunks.append(unified(relative, old, new))
        changed.append(relative)

    for relative in GIT_BASELINE:
        working_path = PX4_DIR / relative

        if not working_path.exists():
            raise SystemExit("%s was declared recoverable and is gone from the tree" % relative)

        old = git_show_head(relative)
        new = working_path.read_text(encoding="utf-8")

        if old == new:
            raise SystemExit(
                "%s is declared as changed against git HEAD and is identical to it; the declared set "
                "is wrong, and a wrong declared set is how a real change goes unreported" % relative
            )

        deleted = [line for line in difflib.unified_diff(old.splitlines(), new.splitlines(), n=0)
                   if line.startswith("-") and not line.startswith("---")]

        if deleted:
            raise SystemExit(
                "%s was declared additions-only and its diff against HEAD removes %d line(s), the "
                "first being %r" % (relative, len(deleted), deleted[0])
            )

        chunks.append(unified(relative, old, new))
        changed.append(relative)

    for relative in ADDED:
        working_path = PX4_DIR / relative

        if not working_path.exists():
            raise SystemExit("%s is declared added and is not there" % relative)

        chunks.append(unified(relative, "", working_path.read_text(encoding="utf-8")))
        changed.append(relative)
        added.add(relative)

    patch = "".join(chunks)
    OUTPUT.write_text(patch, encoding="utf-8")

    print("changed:   %d files, %d lines" % (len(changed), patch.count("\n")))
    for relative in changed:
        print("  %s %s" % ("A" if relative in added else "M", relative))

    print("unchanged: %d files carried in the baseline and deliberately left alone" % len(unchanged))
    for relative in unchanged:
        print("  = %s" % relative)

    # Reported, not patched. A reviewer who wants to read these files needs to know which revision
    # they are reading, and needs to be told plainly that the pre-change text is not available.
    print("carried:   %d untracked earlier-goal test files this goal edited, no pre-change copy "
          "retained" % len(CARRIED))
    for relative in CARRIED:
        working_path = PX4_DIR / relative

        if not working_path.exists():
            raise SystemExit("%s is declared carried and is gone from the tree" % relative)

        print("  ? %s sha256=%s" % (relative, sha256_of(working_path)))

    # The same identity the plan's evidence chain uses: a hash over the patch, so a reviewer can say
    # which revision of the diff they read.
    digest = hashlib.sha256(patch.encode("utf-8")).hexdigest()
    print("narrow_diff.patch sha256: %s" % digest)

    return 0


if __name__ == "__main__":
    sys.exit(main())

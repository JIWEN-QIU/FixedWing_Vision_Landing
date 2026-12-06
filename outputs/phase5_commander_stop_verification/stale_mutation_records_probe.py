#!/usr/bin/env python3
"""Does every mutation record in this package name the revision on disk? Read every claim, check it.

The eighth round re-ran four mutation records against the delivered tree because the round's production
edits had moved the files those records name. That left a question the round could answer by reasoning
and should answer by measurement: *which* records name a revision, and are any of them still claiming a
file the tree no longer has? A record that prints `before: sha256=<hash>` for a file is a claim about
that file, and so is the aggregate `mutation_evidence.stdout.txt`, which prints `pristine <name>=<hash>`
for the two files it mutates. Both shapes are read here and compared against the file on disk.

Three outcomes per record, and the third is why this exists:

  * `ok` -- every hash it names is the file's hash now, so the record is about this revision.
  * `STALE` -- it names a hash the file no longer has, so the record is about an earlier revision. Either
    the record must be re-run against the delivered tree, or the record must say which revision it is
    about and why it was not re-run.
  * `no hash named` -- the record states the text it removed and the scenario that noticed, but no hash.
    Those records (mutations 1 to 12) make no claim about a revision's bytes, so this probe cannot call
    them stale; what ties them to the delivered tree is their anchors, and the count of records in each
    class is printed so that the distinction is visible rather than assumed.

Records are the `mutation_*.stdout.txt` files. Other files in this directory whose names begin with
`mutation` are not records and are reported separately rather than folded into the verdict:
`mutation_run.log` is the first scratch run of `mutation_evidence.py`, kept as history, and it prints its
two `pristine` hashes in the older `pristine <name> sha256=<hash>` shape rather than the colon shape the
retained aggregate uses. Both of its hashes are revisions the tree no longer has -- which is a fact worth
printing and not a defect, and the reason it must not decide the verdict is that the retained record for
those same twelve mutations is `mutation_evidence.stdout.txt`, which *is* checked here. That file's
hashes are printed with their comparison outcome, so which of the two shapes drifted is read off the
output rather than asserted here.

Nothing here writes to the tree: the files are opened for reading only, and the comparison is against
the delivered revision as it stands. Run it from anywhere; the paths are resolved from this file.
"""

import hashlib
import re
from pathlib import Path

EVIDENCE_DIR = Path(__file__).resolve().parent
REPO_ROOT = EVIDENCE_DIR.parents[1]
PX4_DIR = REPO_ROOT / "PX4-Autopilot"

# `  file:     src/modules/commander/Phase5DisarmAcceptance.h` followed, later in the same block, by
# `  before:   sha256=<64 hex>`. The indentation is the record's, and it is matched loosely so that a
# record which reformats its own header does not silently stop being checked.
FILE_LINE = re.compile(r"^\s*file:\s+(\S+)\s*$")
BEFORE_LINE = re.compile(r"^\s*before:\s+sha256=([0-9a-f]{64})\s*$")
PRISTINE_LINE = re.compile(r"pristine:\s*([A-Za-z0-9_.]+)=([0-9a-f]{64})")
# The shape `mutation_run.log` was written in, before the aggregate above settled on the colon form. The
# anchors need `re.M` because these two patterns are run over a whole file; the colon pattern above is
# anchor-less and so is indifferent to it. Both shapes are read for records as well as for non-records --
# a record written in the older shape would otherwise be counted as naming no hash at all, which is the
# one outcome here that would be a measurement error rather than a finding.
BARE_PRISTINE_LINE = re.compile(r"^\s*pristine\s+([A-Za-z0-9_.]+)\s+sha256=([0-9a-f]{64})\s*$", re.M)


def digest(relative: str):
    path = PX4_DIR / relative
    if not path.is_file():
        return None
    return hashlib.sha256(path.read_bytes()).hexdigest()


def resolve(basename: str):
    """A record prints a bare basename; the file is under one of the two directories it can be in."""
    for candidate in ("src/modules/commander/" + basename,
                      "src/modules/fw_mode_manager/" + basename):
        if (PX4_DIR / candidate).is_file():
            return candidate

    return None


def claims_of(text):
    """Every (file, hash) pair the record prints, in the order it prints them."""
    claims = []
    current = None

    for line in text.splitlines():
        match = FILE_LINE.match(line)
        if match:
            current = match.group(1)
            continue

        match = BEFORE_LINE.match(line)
        if match and current is not None:
            claims.append((current, match.group(1)))

    return claims


def pristine_claims_of(text, pattern):
    """Every (file, hash) pair a `pristine` line prints, for either of the two shapes."""
    claims = []

    for basename, claimed in pattern.findall(text):
        resolved = resolve(basename)

        if resolved is not None:
            claims.append((resolved, claimed))

    return claims


def outcome(relative, claimed):
    actual = digest(relative)

    if actual is None:
        return "%s is not on disk" % relative

    if actual != claimed:
        return "%s %s is not %s" % (relative, claimed[:12], actual[:12])

    return None


def main() -> int:
    stale = 0
    named = 0
    unnamed = 0
    missing = []

    for log in sorted(EVIDENCE_DIR.glob("mutation_*.stdout.txt")):
        text = log.read_text(encoding="utf-8", errors="replace")
        claims = claims_of(text) + pristine_claims_of(text, PRISTINE_LINE) \
            + pristine_claims_of(text, BARE_PRISTINE_LINE)

        if not claims:
            unnamed += 1
            print("no hash named  %s" % log.name)
            continue

        named += 1
        wrong = []

        for relative, claimed in claims:
            complaint = outcome(relative, claimed)

            if complaint is None:
                continue

            wrong.append(complaint)

            if digest(relative) is None:
                missing.append((log.name, relative))

        if wrong:
            stale += 1
            print("STALE          %s -> %s" % (log.name, "; ".join(sorted(set(wrong)))))

        else:
            print("ok             %s (%d claim%s)" % (log.name, len(claims), "" if len(claims) == 1 else "s"))

    # Not records: everything else in this directory whose name begins with `mutation`. Reported, and
    # not allowed to decide the verdict -- see the docstring.
    scratch = []

    for path in sorted(EVIDENCE_DIR.glob("mutation*")):
        if path.suffix == ".py" or path.name.endswith(".stdout.txt") or not path.is_file():
            continue

        text = path.read_text(encoding="utf-8", errors="replace")
        claims = claims_of(text) + pristine_claims_of(text, PRISTINE_LINE) \
            + pristine_claims_of(text, BARE_PRISTINE_LINE)

        if claims:
            scratch.append((path.name, claims))

    print()

    for name, claims in scratch:
        # Each claim is printed with the comparison, so "kept as history" and "behind the tree" are two
        # readable facts rather than one label. Nothing here decides the verdict.
        print("not a record   %s names %d hash%s (%s)"
              % (name, len(claims), "" if len(claims) == 1 else "es",
                 ", ".join("%s=%s" % (c[0], c[1][:12]) for c in claims)))

        for relative, claimed in claims:
            complaint = outcome(relative, claimed)
            print("               %s" % (complaint if complaint
                                         else "%s is the delivered file's" % relative))

    print("%d record%s name a hash and %d name none; %d %s stale, %d name a file that is gone"
          % (named, "" if named == 1 else "s", unnamed, stale,
             "is" if stale == 1 else "are", len(missing)))

    if stale or missing:
        print("VERDICT: not every hash a record names is the delivered file's")
        return 1

    print("VERDICT: every hash every record names is the delivered file's")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

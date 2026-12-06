#!/usr/bin/env python3
"""Recount the alarm claim in the acceptance record from the retained per-scenario logs.

`ACCEPTANCE.md` claims something specific about when Commander's own alarm line appears: that it
tracks *unaccountability* rather than suppression, that it appears once per silent window in the
silent scenario and exactly once in the deferring one, and that it does not appear where no Phase 5
session reaches the post-takeoff rollout. Those are counts, and a count in prose is a claim nobody
can check without redoing it by hand -- so this script redoes it, from the logs in `scenario_logs/`,
and prints the table the record's numbers come from. Those logs are written one scenario per process by
`test/phase5_commander_disarm_integration_test.py`, into a temporary directory it names on stdout, and
copied here so the evidence outlives `/tmp`.

It reads logs. It does not run the fixture, start anything, or write anything.
"""

import re
import sys
from pathlib import Path

EVIDENCE_DIR = Path(__file__).resolve().parent
LOG_DIR = EVIDENCE_DIR / "scenario_logs"

# The operator-facing line the whole claim is about, as `Commander` logs it.
ALARM = "Phase 5 rollout unaccountable, landing auto-disarm held"
# Any WARN or ERROR line, so a reader can see the tally is not the only thing in the logs.
_LEVELED = re.compile(r"\b(WARN|ERROR)\b")


def tally(log: Path):
    """The alarm count, every other levelled line, and the disarm reason if the scenario disarmed."""
    lines = log.read_text(encoding="utf-8", errors="replace").splitlines()
    alarms = [line for line in lines if ALARM in line]
    others = [line for line in lines if _LEVELED.search(line) and ALARM not in line]
    disarms = [line for line in lines if "Disarmed by" in line or "disarm" in line.lower()
               and "reason" in line.lower()]
    return alarms, others, disarms


def main() -> int:
    if not LOG_DIR.is_dir():
        print("no scenario logs at %s; test/phase5_commander_disarm_integration_test.py writes them, "
              "one scenario per process, and they are copied here from the temporary directory it "
              "names" % LOG_DIR, file=sys.stderr)
        return 2

    logs = sorted(LOG_DIR.glob("*.log"))
    if not logs:
        print("no scenario logs in %s" % LOG_DIR, file=sys.stderr)
        return 2

    total = 0
    silent = []

    print("%-62s %s" % ("scenario", "alarm lines"))
    print("-" * 62 + " " + "-" * 11)

    for log in logs:
        alarms, others, _ = tally(log)
        total += len(alarms)
        print("%-62s %d" % (log.stem, len(alarms)))

        if others:
            silent.append((log.stem, len(others)))

    print("-" * 62 + " " + "-" * 11)
    print("%-62s %d" % ("total", total))

    if silent:
        print("\nother levelled lines, which this tally deliberately does not count:")
        for name, count in silent:
            print("  %-60s %d" % (name, count))

    return 0


if __name__ == "__main__":
    sys.exit(main())

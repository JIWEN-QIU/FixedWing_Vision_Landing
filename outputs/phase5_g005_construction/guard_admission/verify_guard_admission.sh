#!/usr/bin/env bash
# Plan b2cc5ef3, guard steps. Prove the admission is exact: the guard passes with the driver
# admitted, and still refuses a new reader that was not admitted.
#
# The negative control is the point of this script. Admitting a file to an allowlist is only a
# legitimate change to a closure invariant if the closure still closes; a whitelist that has been
# widened for the convenience of one's own file is indistinguishable, from the pass alone, from a
# whitelist that has been gutted. So the control creates exactly one file, of exactly the kind the
# guard is supposed to catch, and requires that the guard names it. It is created under test/ --
# the same root the admitted driver lives in -- so the control also proves the admission did not
# become a directory-wide exemption.
#
# Every line of the record is now taken from the call that produced it. The first revision of this
# script recorded a hand-written `argv=` string in a `banner` helper that ran before the command, and
# on the negative control that string described a `python3 -m unittest …` form while the command
# actually run was the script form with the test name as an argument. The exit code, the failure and
# the named probe in the old log are all genuine; only the recorded argv was a description rather
# than a transcript. `banner` is therefore gone and `run` writes the header itself, from `"$@"` --
# so the record cannot drift from the invocation. The old logs are preserved verbatim under
# `logs/pre_rework/`, with the mismatch documented in `logs/ARGV_RECORD_PROVENANCE.md`.
set -u
ROOT=/home/raychill/FixedWing_Vision_Landing
PX4=$ROOT/PX4-Autopilot
OUT=$ROOT/outputs/phase5_g005_construction/guard_admission
LOGS=$OUT/logs
mkdir -p "$LOGS"
export PATH=/home/raychill/.local/cmake-3.25.3/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
export PYTHONPATH=/opt/ros/noetic/lib/python3/dist-packages

run() { # name, log, argv...
  local name=$1 log=$2; shift 2
  # The header is written here, immediately before the call, from the arguments this function was
  # given -- the same array that is then executed below. `cwd` is the real working directory rather
  # than a constant, and each argument is listed separately so an argument containing a space cannot
  # be read as two.
  {
    printf 'cwd=%s\n' "$(pwd)"
    printf 'argc=%d\n' "$#"
    local i=0
    for a in "$@"; do printf 'arg[%d]=<%s>\n' "$i" "$a"; i=$((i + 1)); done
    printf 'argv_replay='
    printf '%q ' "$@"
    printf '\n'
    printf 'PATH=%s\n' "$PATH"
    printf 'PYTHONPATH=%s\n' "$PYTHONPATH"
    printf 'start=%s\n' "$(date -u +%Y-%m-%dT%H:%M:%SZ)"
  } > "$log"
  local t0=$SECONDS rc=0
  "$@" >> "$log" 2>&1 || rc=$?
  printf 'end=%s elapsed_s=%s exit=%s\n' "$(date -u +%Y-%m-%dT%H:%M:%SZ)" "$((SECONDS - t0))" "$rc" >> "$log"
  echo "[$name] exit=$rc"
  return 0
}

CLOSURE=Phase5SessionRecordSnapshotTest.test_the_record_has_exactly_one_kind_of_px4_consumer_and_it_only_derives_geometry

# --- 1. positive: the whole guard, with the driver admitted -------------------------
L=$LOGS/guard_after_admission.log
( cd "$PX4" && run positive "$L" python3 test/phase5_session_record_snapshot_test.py )
positive_exit=$(grep -o 'exit=[0-9]*' "$L" | tail -1 | cut -d= -f2)

# --- 2. negative control: one unadmitted reader, under the same root ----------------
# Named for a phase this candidate never touches, so the name alone cannot be mistaken for
# something the allowlist was meant to carry.
PROBE=$PX4/test/phase5_g005_unadmitted_reader_probe.cpp
if [ -e "$PROBE" ]; then echo "REFUSING: probe path already exists: $PROBE"; exit 3; fi
cat > "$PROBE" <<'CPP'
// Negative control for the source-closure guard. Not part of any build; it exists only for the
// duration of the control below and is removed immediately after. It is a reader of the session
// record that was never admitted, so the guard must name it.
#include "uORB/topics/phase5_session_record.h"

const char *kProbe = "phase5_session_record";
CPP
echo "probe written: $PROBE"; sha256sum "$PROBE"

L=$LOGS/guard_negative_control.log
( cd "$PX4" && run negative_control "$L" python3 test/phase5_session_record_snapshot_test.py "$CLOSURE" )
neg_exit=$(grep -o 'exit=[0-9]*' "$L" | tail -1 | cut -d= -f2)
named=$(grep -c 'phase5_g005_unadmitted_reader_probe.cpp' "$L")

rm -f "$PROBE"
echo "probe removed; exists=$([ -e "$PROBE" ] && echo yes || echo no)"

# --- 3. the control's own cleanup: guard passes again, unmodified --------------------
L=$LOGS/guard_after_probe_removal.log
( cd "$PX4" && run after_removal "$L" python3 test/phase5_session_record_snapshot_test.py )
clean_exit=$(grep -o 'exit=[0-9]*' "$L" | tail -1 | cut -d= -f2)

# --- verdict ------------------------------------------------------------------------
{
  echo "positive_exit=$positive_exit (want 0)"
  echo "negative_exit=$neg_exit (want 1)"
  echo "negative_named_the_probe=$named (want >=1)"
  echo "after_removal_exit=$clean_exit (want 0)"
  echo "argv_recorded_from_the_invocation=yes (see the arg[] lines in each log)"
} | tee "$LOGS/guard_admission_verdict.txt"

rc=0
[ "$positive_exit" = 0 ] || rc=1
[ "$neg_exit" = 1 ] || rc=1
[ "$named" -ge 1 ] || rc=1
[ "$clean_exit" = 0 ] || rc=1
echo "verdict_rc=$rc"
exit "$rc"

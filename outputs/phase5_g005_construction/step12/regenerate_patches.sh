#!/usr/bin/env bash
# Plan step 12 (revised): regenerate the minimal forward/reverse patch pair for THIS revision from the
# tree, and prove the round trip -- with the one file this revision merely EDITS carrying its real
# pre-change image rather than being emitted as new work.
#
# Scope, stated so it cannot be mistaken for something larger: the pair covers the G005 delivery file
# set. It is NOT the whole Phase 5 delta against the Phase 4 commit; the Phase 5 messages,
# LandingSession, LandingGeometry, LandingAbort and the rest are not in it.
#
# The pre-image of each file is the pre-G005 working-tree snapshot under
# outputs/phase5_g005_implementation/baseline/, EXCEPT for the guard row, which uses the step-5
# capture -- see "THE GUARD ROW" below. A file with no pre-image anywhere is one that did not exist
# when the snapshot was taken; its reverse patch empties it, and the log says so per file so that a
# whole-file creation is not misread as new work of this revision.
#
# Why the file set is exactly these 28: every snapshot file that the live tree has changed is in it
# (12 files), nothing else from the snapshot is, every file this revision creates is carried whole
# (15 rows), and the source-closure guard this revision edits is the 28th. The 12 were re-derived by
# diffing all 18 snapshot files against the tree, not by trusting the previous pair's list -- which
# omitted phase5_navigator_landing_binding_test.py even though step 6 of this plan edits it, so the
# previous pair does not by itself reproduce the tree it was cut from. That is recorded, not hidden.
#
# THE GUARD ROW, and why it is not carried whole
# ----------------------------------------------
# test/phase5_session_record_snapshot_test.py is a G003 artifact: it pre-existed this revision (the
# G003 and G004 gate captures ran phase5_03_* and phase5_04_*), and this revision edits it to admit
# exactly one more consumer. The 18-file snapshot predates it, so a pre-image lookup that consulted
# only the snapshot would fall through to /dev/null -- emitting the guard as a 613-line whole-file
# addition and a reverse hunk of `@@ -1,613 +0,0 @@` that empties an existing file. That is wrong
# twice over: it does not restore the pre-change guard, and it makes this revision look like the
# guard's author.
#
# Step 5 of the plan captured the guard's real pre-change bytes BEFORE editing it:
#   guard_admission/pre_image/phase5_session_record_snapshot_test.py.pre
#   33294 bytes, 597 lines, sha256 5e318e65a7cb554fb6dc83a173bf816a30dc44779d89d769008c5f2a3ca501d2
# and that capture is the pre-image this row uses. The pair therefore diffs 597 -> 613 for the guard
# and its reverse restores those 597 lines, proven by `cmp` in the staged round trip below rather than
# by inspection. The standalone guard-only pair is emitted from the same capture, and its content is
# compared byte-for-byte against the guard block of this pair so the two cannot drift apart.
#
# TWO files in the set are pre-existing work that the snapshot does not hold. Both are named in
# PREEXISTING_* rather than left to be inferred from a "preexist" column:
#
#   test/phase5_session_record_snapshot_test.py   created at G003; the G003 and G004 gate captures ran
#                                                 it before G005 existed. Pre-image: the step-5 capture
#                                                 above. Exactly reversible.
#   test/phase5_navigator_landing_binding_test.py pre-existing; the same G003/G004 gate captures ran
#                                                 it. No trustworthy pre-change bytes for it exist
#                                                 anywhere reachable from this VM -- see the hunt
#                                                 recorded in guard_admission/pre_image_hunt.md.
#                                                 Consequence, stated plainly because it is a real
#                                                 limitation: the reverse patch for this path EMPTIES
#                                                 a file this revision did not create. That is not a
#                                                 full rollback and must not be reported as one.
#
# The creations were re-derived the same way, and that caught a second omission: the step-5 gate
# phase5_g005_production_test.py is a file of this revision, is absent from the snapshot, and was
# missing from the FILES array -- but run_verification.sh runs it at line 81. A pair that does not
# carry a file the command set executes is not a pair that reproduces the candidate. Added.
#
# The creations were then re-derived a THIRD time, against the command set rather than against the
# snapshot, and that caught the remaining eight. run_verification.sh executes
# phase5_reserved_vision_production_test.py (:64), phase5_consumer_rebuild_proof_test.py (:65) and
# phase5_phase3_differential_test.py (:66); each of those compiles a harness beside it
# (phase5_reserved_vision_harness.cpp, phase5_consumer_rebuild_proof_harness.cpp and the pair
# phase5_phase3_differential_harness.cpp / phase5_phase3_wheel_differential_harness.cpp), and
# phase5_registry_harness.cpp is the draft the reserved-vision harness replaced. All eight are files
# of this revision with no snapshot pre-image, so all eight are carried whole. A pair that does not
# carry a file the command set executes or compiles is not a pair that reproduces the candidate --
# the same standard that added the two files above, applied to the whole command set instead of to
# the two rows that happened to be noticed.
set -u
ROOT=/home/raychill/FixedWing_Vision_Landing
BASE=$ROOT/outputs/phase5_g005_implementation/baseline
OUT=$ROOT/outputs/phase5_g005_construction/step12
LOGS=$OUT/logs
mkdir -p "$OUT" "$LOGS"
FWD=$OUT/forward.patch
REV=$OUT/reverse.patch
LOG=$LOGS/patch_regeneration.log

# The guard row's own pre-image, and the standalone pair cut from it.
G=$ROOT/outputs/phase5_g005_construction/guard_admission
GUARD_REL=PX4-Autopilot/test/phase5_session_record_snapshot_test.py
GUARD_PRE=$G/pre_image/phase5_session_record_snapshot_test.py.pre

FILES=(
  PX4-Autopilot/msg/LandingGearWheel.msg
  PX4-Autopilot/msg/Phase5RolloutStatus.msg
  PX4-Autopilot/src/modules/fw_att_control/CMakeLists.txt
  PX4-Autopilot/src/modules/fw_att_control/FixedwingAttitudeControl.cpp
  PX4-Autopilot/src/modules/fw_att_control/FixedwingAttitudeControl.hpp
  PX4-Autopilot/src/modules/fw_att_control/fw_wheel_controller.h
  PX4-Autopilot/src/modules/fw_att_control/Phase5G005LifecycleTest.cpp
  PX4-Autopilot/src/modules/fw_mode_manager/FixedWingModeManager.cpp
  PX4-Autopilot/src/modules/fw_mode_manager/FixedWingModeManager.hpp
  PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/Phase5Rollout.cpp
  PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/Phase5Rollout.h
  PX4-Autopilot/test/phase5_g005_consumer_boundary_driver.cpp
  PX4-Autopilot/test/phase5_g005_phase3_legacy_status_probe.cpp
  PX4-Autopilot/test/phase5_g005_production_driver.cpp
  PX4-Autopilot/test/phase5_g005_production_test.py
  PX4-Autopilot/test/phase5_landing_full_chain_test.py
  PX4-Autopilot/test/phase5_navigator_landing_binding_harness.cpp
  PX4-Autopilot/test/phase5_navigator_landing_binding_test.py
  PX4-Autopilot/test/phase5_phase3_differential_harness.cpp
  PX4-Autopilot/test/phase5_phase3_differential_test.py
  PX4-Autopilot/test/phase5_phase3_wheel_differential_harness.cpp
  PX4-Autopilot/test/phase5_reserved_vision_harness.cpp
  PX4-Autopilot/test/phase5_reserved_vision_production_test.py
  PX4-Autopilot/test/phase5_consumer_rebuild_proof_harness.cpp
  PX4-Autopilot/test/phase5_consumer_rebuild_proof_test.py
  PX4-Autopilot/test/phase5_registry_harness.cpp
  PX4-Autopilot/test/phase5_session_record_snapshot_test.py
  ros_ws/src/phase5_landing_heading/tests/test_phase5_quality_edge_transport_matrix.py
)

# Pre-existing files the snapshot does not hold, split by whether a real pre-image exists for them.
# Both halves are named rather than left to be inferred from a log column: for these two rows a
# "preexist=no" reading would be false, in opposite directions.
PREEXISTING_WITH_CAPTURED_PREIMAGE=(
  PX4-Autopilot/test/phase5_session_record_snapshot_test.py
)
UNSNAPSHOTTED_PREEXISTING=(
  PX4-Autopilot/test/phase5_navigator_landing_binding_test.py
)
in_list() {
  local rel=$1 x
  shift
  for x in "$@"; do [ "$x" = "$rel" ] && return 0; done
  return 1
}
is_unsnapshotted_preexisting() { in_list "$1" "${UNSNAPSHOTTED_PREEXISTING[@]}"; }
is_captured_preexisting() { in_list "$1" "${PREEXISTING_WITH_CAPTURED_PREIMAGE[@]}"; }

# A missing guard capture must stop the run rather than quietly degrade to a whole-file carriage:
# the failure mode this script exists to avoid is exactly that degradation being invisible.
if [ ! -f "$GUARD_PRE" ]; then
  echo "FATAL: guard pre-image missing: $GUARD_PRE" >&2
  echo "Refusing to emit a pair that would carry the guard whole and empty it on reverse." >&2
  exit 2
fi

pre() { # rel -> prints the pre-image path on stdout; /dev/null when no pre-image exists at all
  local rel=$1
  if [ -f "$BASE/$rel" ]; then printf '%s' "$BASE/$rel"; return; fi
  if is_captured_preexisting "$rel"; then printf '%s' "$GUARD_PRE"; return; fi
  printf '%s' /dev/null
}

: > "$FWD"
: > "$REV"
{
  echo "cwd=$ROOT"
  echo "start=$(date -u +%Y-%m-%dT%H:%M:%SZ)"
  echo "snapshot=$BASE"
  echo "guard_pre_image=$GUARD_PRE"
  printf '%-9s %-9s %-8s %s %s\n' '+lines' '-lines' 'preimage' 'file' 'note'
} > "$LOG"

rc=0
for rel in "${FILES[@]}"; do
  live=$ROOT/$rel
  if [ ! -f "$live" ]; then
    echo "MISSING LIVE FILE: $rel" | tee -a "$LOG"
    exit 2
  fi
  b=$(pre "$rel")
  # "preimage" is what this row's reverse hunk restores. It is a real file for every row except the
  # ones with no pre-image anywhere, and only those reverse to a deleted file.
  if [ "$b" = /dev/null ]; then preimage=no; else preimage=yes; fi
  note=""
  if is_unsnapshotted_preexisting "$rel"; then
    note="PREEXISTING, NO PRE-IMAGE: reverse EMPTIES a file this revision did not create"
  elif is_captured_preexisting "$rel"; then
    note="PREEXISTING (pre-image: step-5 capture, NOT the snapshot)"
  elif [ "$preimage" = no ]; then
    note="created by this revision: reverse empties it (correct)"
  fi
  # forward: pre-image -> tree; reverse: tree -> pre-image. Uniform labels so `patch -p1` names the
  # tree-relative path in both directions.
  diff -u --label "a/$rel" --label "b/$rel" "$b" "$live" >> "$FWD"
  diff -u --label "b/$rel" --label "a/$rel" "$live" "$b" >> "$REV"
  a=$(diff "$b" "$live" | grep -c '^>'); r=$(diff "$b" "$live" | grep -c '^<')
  printf '+%-8s -%-8s %-8s %s %s\n' "$a" "$r" "$preimage" "$rel" "$note" >> "$LOG"
done

{
  echo
  echo "fwd_bytes=$(wc -c < "$FWD") rev_bytes=$(wc -c < "$REV")"
  echo "fwd_hunks=$(grep -c '^@@' "$FWD") rev_hunks=$(grep -c '^@@' "$REV")"
  sha256sum "$FWD" "$REV"
} >> "$LOG"

# --- round trip: whole tree, one application per direction ---------------------------
# Applied to the whole file set at once rather than file by file, because that is what a reviewer
# does with a patch, and because a pair that only works when each file is patched alone is not a
# series. The staged tree is a copy, so a failure here cannot touch the real tree.
RT=$(mktemp -d /tmp/phase5_step12_roundtrip.XXXXXX)
echo "roundtrip_dir=$RT" >> "$LOG"
for rel in "${FILES[@]}"; do
  mkdir -p "$RT/tree/$(dirname "$rel")"
  cp "$ROOT/$rel" "$RT/tree/$rel"
done

rt=0
guard_restored=no
( cd "$RT/tree" && patch -p1 -s --no-backup-if-mismatch < "$REV" ) > "$RT/apply_rev.log" 2>&1 \
  || { echo "REV APPLY NONZERO" >> "$LOG"; rt=1; }
for rel in "${FILES[@]}"; do
  b=$(pre "$rel")
  if [ "$b" = /dev/null ]; then exp=$RT/expected_empty; : > "$exp"; else exp=$b; fi
  if cmp -s "$RT/tree/$rel" "$exp"; then v=rev_ok; else v=REV_FAIL; rt=1; fi
  if [ "$rel" = "$GUARD_REL" ] && [ "$v" = rev_ok ]; then guard_restored=yes; fi
  printf '%-9s %s\n' "$v" "$rel" >> "$LOG"
done

( cd "$RT/tree" && patch -p1 -s --no-backup-if-mismatch < "$FWD" ) > "$RT/apply_fwd.log" 2>&1 \
  || { echo "FWD APPLY NONZERO" >> "$LOG"; rt=1; }
for rel in "${FILES[@]}"; do
  if cmp -s "$RT/tree/$rel" "$ROOT/$rel"; then v=fwd_ok; else v=FWD_FAIL; rt=1; fi
  printf '%-9s %s\n' "$v" "$rel" >> "$LOG"
done
echo "roundtrip_rc=$rt" >> "$LOG"

# --- the one reversal that IS exact: this revision's own guard edit --------------------
# Kept as its own tiny pair, cut from the same capture the main pair uses, so a reviewer can reverse
# the admission without depending on any snapshot.
GT=$GUARD_REL
diff -u --label "a/$GT" --label "b/$GT" "$GUARD_PRE" "$ROOT/$GT" > "$G/forward.patch"
diff -u --label "b/$GT" --label "a/$GT" "$ROOT/$GT" "$GUARD_PRE" > "$G/reverse.patch"

# ...and the main pair's guard block must be that same pair, or one of the two is stale. Extracted
# by header so the comparison is over the emitted bytes and not over a re-derived diff.
awk -v want="--- a/$GUARD_REL" '
  $0 == want { on = 1 }
  on && /^--- a\// && $0 != want { on = 0 }
  on { print }
' "$FWD" > "$RT/guard_block_in_forward.patch"
awk -v want="--- b/$GUARD_REL" '
  $0 == want { on = 1 }
  on && /^--- b\// && $0 != want { on = 0 }
  on { print }
' "$REV" > "$RT/guard_block_in_reverse.patch"

{
  echo
  echo "guard_row:"
  echo "  pre_image=$GUARD_PRE"
  echo "  pre_image_bytes=$(wc -c < "$GUARD_PRE") pre_image_lines=$(wc -l < "$GUARD_PRE")"
  sha256sum "$GUARD_PRE"
  echo "  reverse_restores_pre_image=$guard_restored (cmp, staged tree above)"
  if cmp -s "$RT/guard_block_in_forward.patch" "$G/forward.patch"; then
    echo "  forward_block_equals_standalone_guard_patch=yes"
  else
    echo "  forward_block_equals_standalone_guard_patch=NO"
    rt=1
  fi
  if cmp -s "$RT/guard_block_in_reverse.patch" "$G/reverse.patch"; then
    echo "  reverse_block_equals_standalone_guard_patch=yes"
  else
    echo "  reverse_block_equals_standalone_guard_patch=NO"
    rt=1
  fi
  echo "  guard_pair_forward_bytes=$(wc -c < "$G/forward.patch")"
  echo "  guard_pair_reverse_bytes=$(wc -c < "$G/reverse.patch")"
  sha256sum "$G/forward.patch" "$G/reverse.patch"
} | tee -a "$LOG"

# A guard row that reverse-empties instead of restoring is the exact defect this revision of the
# script exists to remove, so it fails the run rather than being left to a reader of the log.
[ "$guard_restored" = yes ] || { echo "GUARD ROW NOT RESTORED BY THE MAIN PAIR" | tee -a "$LOG"; rt=1; }
echo "final_rc=$rt" | tee -a "$LOG"

# --- the rollback limitation, stated where the patch is, not only in prose ------------
# The round trip above is symmetric and it passed, and that proves the pair is faithful to the
# SELECTED baselines -- the 18-file snapshot plus the step-5 guard capture. It does not prove anything
# about the history of the one path none of those baselines holds.
{
  echo
  echo "ROLLBACK LIMITATION"
  echo "  Baselines of this pair: $BASE (18 files), plus the step-5 guard capture for the guard row."
  echo "  Round-trip success proves fidelity to THOSE baselines, not restoration of a file's own history."
  echo "  - $GUARD_REL"
  echo "      pre-image: $GUARD_PRE"
  echo "      the reverse patch restores it byte-for-byte (cmp, staged tree above), so this revision's"
  echo "      own edit to the guard is exactly reversible."
  for x in "${UNSNAPSHOTTED_PREEXISTING[@]}"; do
    echo "  - $x"
    echo "      NO pre-image anywhere reachable from this VM (hunt recorded in"
    echo "      guard_admission/pre_image_hunt.md). Its reverse patch EMPTIES a pre-existing file."
    echo "      This is NOT a full rollback; do not report it as one, and do not waive it as"
    echo "      acceptance-complete."
  done
} | tee -a "$LOG"

echo "roundtrip_dir kept at $RT (this round's temp; remove after the record is written)"
exit "$rt"

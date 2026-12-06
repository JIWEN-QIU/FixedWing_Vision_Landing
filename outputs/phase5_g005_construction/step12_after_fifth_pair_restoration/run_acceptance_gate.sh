#!/usr/bin/env bash
# Acceptance gate re-run for the state of the tree after the G005-AUDIT-HISTORY-STILL-MISSING work:
# the fifth pair's reverse.patch restored to its pre-loss bytes and verified against the digest the
# fifth run recorded for itself, its surviving stdout capture filed alongside, four documents updated,
# and the fifth regeneration log escalated to the Bridge because no pre-loss digest of it exists.
#
# Same argv shape as the earlier runs of this plan. A fresh evidence dir rather than an existing one:
# overwriting evidence is the class of defect this task exists to repair.
set -u
ROOT=/home/raychill/FixedWing_Vision_Landing
OUT=$ROOT/outputs/phase5_g005_construction/step12_after_fifth_pair_restoration
LOG=$OUT/logs/acceptance_gate.log
export PATH=/home/raychill/.local/cmake-3.25.3/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
export PYTHONPATH=/opt/ros/noetic/lib/python3/dist-packages
cd "$ROOT" || exit 9
{
  printf 'cwd=%s\n' "$(pwd)"
  printf 'argv=%s\n' "python3 scripts/verify_phase5.py --evidence-dir outputs/phase5_g005_construction/step12_after_fifth_pair_restoration/gate"
  printf 'timeout_s=1800\n'
  printf 'PATH=%s\n' "$PATH"
  printf 'PYTHONPATH=%s\n' "$PYTHONPATH"
  printf 'start=%s\n' "$(date -u +%Y-%m-%dT%H:%M:%SZ)"
} > "$LOG"
t0=$SECONDS
timeout 1800 python3 scripts/verify_phase5.py \
  --evidence-dir outputs/phase5_g005_construction/step12_after_fifth_pair_restoration/gate \
  >> "$LOG" 2>&1
rc=$?
printf 'end=%s elapsed_s=%s exit=%s\n' "$(date -u +%Y-%m-%dT%H:%M:%SZ)" "$((SECONDS - t0))" "$rc" >> "$LOG"
echo "acceptance_gate exit=$rc elapsed_s=$((SECONDS - t0))"
exit 0

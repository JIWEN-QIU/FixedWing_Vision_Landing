#!/usr/bin/env bash
# Step 11 re-run: the full acceptance gate over the reworked candidate (guard pre-image fixed,
# boundary driver re-cut). Same argv shape as step12_after_guard/run_acceptance_gate.sh, new
# evidence dir, so the earlier run's evidence is preserved rather than overwritten.
set -u
ROOT=/home/raychill/FixedWing_Vision_Landing
OUT=$ROOT/outputs/phase5_g005_construction/step12_after_rework
LOG=$OUT/logs/acceptance_gate.log
export PATH=/home/raychill/.local/cmake-3.25.3/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
export PYTHONPATH=/opt/ros/noetic/lib/python3/dist-packages
cd "$ROOT" || exit 9
{
  printf 'cwd=%s\n' "$(pwd)"
  printf 'argv_replay='; printf '%q ' "$@"; printf '\n'
  printf 'timeout_s=1800\n'
  printf 'PATH=%s\n' "$PATH"
  printf 'PYTHONPATH=%s\n' "$PYTHONPATH"
  printf 'start=%s\n' "$(date -u +%Y-%m-%dT%H:%M:%SZ)"
} > "$LOG"
t0=$SECONDS
timeout 1800 "$@" >> "$LOG" 2>&1; rc=$?
printf 'end=%s elapsed_s=%s exit=%s\n' "$(date -u +%Y-%m-%dT%H:%M:%SZ)" "$((SECONDS - t0))" "$rc" >> "$LOG"
echo "acceptance_gate exit=$rc elapsed_s=$((SECONDS - t0))"
exit 0

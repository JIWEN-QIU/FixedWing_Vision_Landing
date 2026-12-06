#!/usr/bin/env bash
# Acceptance gate re-run for the state of the tree after the G005-AUDIT-PATCH-OVERWRITTEN
# restoration (superseded forward.patch recovered to its pre-loss bytes; four documents updated;
# recovery tooling added under step12/superseded/20261009_pre_guard_preimage_fix/recovery/).
#
# Same argv shape and same evidence dir as the earlier run of this round, which was interrupted
# before completion. Its partial artifacts are preserved under logs/interrupted_run/ rather than
# discarded: overwriting evidence is the defect this round exists to repair.
set -u
ROOT=/home/raychill/FixedWing_Vision_Landing
OUT=$ROOT/outputs/phase5_g005_construction/step12_after_audit_patch_recovery
LOG=$OUT/logs/acceptance_gate.log
export PATH=/home/raychill/.local/cmake-3.25.3/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
export PYTHONPATH=/opt/ros/noetic/lib/python3/dist-packages
cd "$ROOT" || exit 9
{
  printf 'cwd=%s\n' "$(pwd)"
  printf 'argv=%s\n' "python3 scripts/verify_phase5.py --evidence-dir outputs/phase5_g005_construction/step12_after_audit_patch_recovery/gate"
  printf 'timeout_s=1800\n'
  printf 'PATH=%s\n' "$PATH"
  printf 'PYTHONPATH=%s\n' "$PYTHONPATH"
  printf 'start=%s\n' "$(date -u +%Y-%m-%dT%H:%M:%SZ)"
} > "$LOG"
t0=$SECONDS
timeout 1800 python3 scripts/verify_phase5.py \
  --evidence-dir outputs/phase5_g005_construction/step12_after_audit_patch_recovery/gate \
  >> "$LOG" 2>&1
rc=$?
printf 'end=%s elapsed_s=%s exit=%s\n' "$(date -u +%Y-%m-%dT%H:%M:%SZ)" "$((SECONDS - t0))" "$rc" >> "$LOG"
echo "acceptance_gate exit=$rc elapsed_s=$((SECONDS - t0))"
exit 0

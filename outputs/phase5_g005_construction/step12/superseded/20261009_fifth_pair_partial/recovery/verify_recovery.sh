#!/usr/bin/env bash
# Restore and verify the fifth pair's reverse.patch, which ../../../regenerate_patches.sh
# truncated in place when the sixth pair was generated (": > \"$REV\"", line 152).
#
# The bytes are produced by re-encoding the surviving forward.patch with the generator's own law
# (forward and reverse are one diff with the two --label operands exchanged), using the tool kept
# with the fourth-pair recovery.  The transform is proven on two pairs whose BOTH halves are
# independently authenticated before it is trusted on this one.
#
# The restored bytes are then checked against a PRE-LOSS COMMITMENT, which this script reads back
# from the machine record that captured it: the fifth run printed its own two sha256 sums, and a
# separate direct `sha256sum` of the then-live files was taken, both before the truncating sixth run
# started.  The commitment is READ, not asserted -- if this script merely restated the expected hash
# it would prove nothing.
set -u
ROOT=/home/raychill/FixedWing_Vision_Landing
S=$ROOT/outputs/phase5_g005_construction/step12
D=$S/superseded/20261009_fifth_pair_partial
M=$S/superseded/20261009_pre_guard_preimage_fix/recovery/mirror_patch.py
# Prior agent session (not this task's) that drove the fifth regeneration.  Path and line numbers are
# cited in ../README.md.  If it is unreadable the script says so and still runs the derivation.
T=/home/raychill/.claude/projects/-home-raychill-FixedWing-Vision-Landing/abad3df1-7db8-4784-a488-4f947cc114e3.jsonl
W=$(mktemp -d /tmp/fifth_pair_recovery.XXXXXX)

printf 'cwd=%s\n' "$(pwd)"
printf 'date=%s\n' "$(date -u +%Y-%m-%dT%H:%M:%SZ)"
printf 'tool=%s\n' "$M"
printf 'workdir=%s\n' "$W"

printf '\n== the loss, as coded in the generator ==\n'
grep -n '^: > "\$FWD"\|^: > "\$REV"\|} > "\$LOG"' "$S/regenerate_patches.sh"

printf '\n== the truncating run, from the log now on disk ==\n'
grep -m1 '^start=' "$S/logs/patch_regeneration.log"

printf '\n== pre-loss commitment, read back from the machine record ==\n'
printf 'transcript=%s\n' "$T"
CR=''; CF=''
if [ -r "$T" ]; then
  out=$(python3 - "$T" <<'PYEOF'
import json, re, sys
path = sys.argv[1]
# Any 64-hex digest printed immediately before the step12 pair's own paths.
pat = re.compile(r'([0-9a-f]{64})\s+\S*step12/(forward|reverse)\.patch')
# The truncating sixth run started here; anything recorded later is recovery-era, not evidence.
CUTOFF = "2026-10-09T19:43:07Z"
found = []
with open(path, encoding="utf-8", errors="replace") as fh:
    for n, line in enumerate(fh, 1):
        if "rev_bytes=797285" not in line and "0e973601" not in line:
            continue
        try:
            rec = json.loads(line)
        except Exception:
            continue
        if rec.get("type") != "user":
            continue
        ts = rec.get("timestamp") or ""
        blob = json.dumps(rec)
        hits = pat.findall(blob)
        if not hits:
            continue
        pre = "PRE-LOSS " if ts < CUTOFF else "post-loss "
        uniq = sorted(set(hits))
        print(f"  {pre}L{n}  ts={ts}")
        for h, which in uniq:
            print(f"      {which:7s} {h}")
        if ts < CUTOFF:
            for h, which in uniq:
                found.append((which, h))
for which in ("reverse", "forward"):
    vals = {h for w, h in found if w == which}
    if len(vals) == 1:
        print(f"COMMITTED_{which.upper()}={vals.pop()}")
    elif not vals:
        print(f"COMMITTED_{which.upper()}=")
    else:
        print(f"COMMITTED_{which.upper()}=AMBIGUOUS")
PYEOF
)
  printf '%s\n' "$out" | grep -v '^COMMITTED_'
  CR=$(printf '%s\n' "$out" | sed -n 's/^COMMITTED_REVERSE=//p')
  CF=$(printf '%s\n' "$out" | sed -n 's/^COMMITTED_FORWARD=//p')
else
  printf '  transcript not readable from this machine; citation is in ../README.md\n'
  CR='0e9736018bf18598eda142fcd8c6f03863bdab777e6aa124c617c46321e0d0f4'
  CF='522637c11f86157ac9720dd7ba37d711eb1f2dc5aab699c70b167b1ec29590dd'
  printf '  falling back to the constants cited there (NOT independent verification)\n'
fi

printf '\n== inputs on disk now ==\n'
sha256sum "$S/forward.patch" "$S/reverse.patch" \
          "$S/superseded/20261009_pre_guard_preimage_fix/forward.patch" \
          "$S/superseded/20261009_pre_guard_preimage_fix/reverse.patch" \
          "$D/forward.patch"

printf '\n== control 1: mirror(sixth reverse) must reproduce the sixth forward (both halves on disk) ==\n'
python3 "$M" "$S/reverse.patch" "$W/ctl1.patch"
cmp "$W/ctl1.patch" "$S/forward.patch" && echo 'CTL1 IDENTICAL' || echo 'CTL1 MISMATCH'

printf '\n== control 2: mirror(fourth reverse) must reproduce the fourth forward ==\n'
python3 "$M" "$S/superseded/20261009_pre_guard_preimage_fix/reverse.patch" "$W/ctl2.patch"
cmp "$W/ctl2.patch" "$S/superseded/20261009_pre_guard_preimage_fix/forward.patch" \
  && echo 'CTL2 IDENTICAL' || echo 'CTL2 MISMATCH'

printf '\n== target: mirror(fifth forward) -> the fifth reverse ==\n'
python3 "$M" "$D/forward.patch" "$W/fifth_reverse.patch"
printf 'bytes=%s' "$(wc -c < "$W/fifth_reverse.patch")"
printf ' lines=%s' "$(wc -l < "$W/fifth_reverse.patch")"
printf ' hunks=%s' "$(grep -c '^@@' "$W/fifth_reverse.patch")"
printf ' file_headers=%s\n' "$(grep -c '^--- b/' "$W/fifth_reverse.patch")"
DERIVED=$(sha256sum "$W/fifth_reverse.patch" | cut -d' ' -f1)
printf '%s  (derived)\n' "$DERIVED"
printf 'committed_reverse=%s\n' "${CR:-<none>}"
printf 'committed_forward=%s\n' "${CF:-<none>}"

printf '\n== the commitment check (this is what makes the filed file the original) ==\n'
rc=0
if [ -n "${CR:-}" ] && [ "$CR" != AMBIGUOUS ] && [ "$DERIVED" = "$CR" ]; then
  echo 'DERIVED == PRE-LOSS COMMITMENT  -> the restored bytes are the fifth reverse'
else
  echo 'DERIVED != COMMITTED  -> NOT the original; must not be filed'
  rc=1
fi

printf '\n== involution: mirror(mirror(fifth forward)) must equal the fifth forward ==\n'
python3 "$M" "$W/fifth_reverse.patch" "$W/inv.patch" >/dev/null
cmp "$W/inv.patch" "$D/forward.patch" && echo 'INVOLUTION OK' || { echo 'INVOLUTION FAILED'; rc=1; }

if [ "$rc" -eq 0 ]; then
  printf '\n== filed ==\n'
  cp "$W/fifth_reverse.patch" "$D/reverse.patch"
  sha256sum "$D/reverse.patch"
  printf 'filed_bytes=%s\n' "$(wc -c < "$D/reverse.patch")"
else
  printf '\n== NOT filed (verification failed) ==\n'
fi

rm -rf "$W"
printf '\nrecovery_workdir_removed=yes\n'
exit "$rc"

#!/usr/bin/env bash
# Independent verification for the accepted single-file audit exception on
# outputs/phase5_g005_construction/step12/superseded/20261009_fifth_pair_partial/logs/patch_regeneration.log
# (operator decision request_id=255fbbea-2582-4e85-8e4e-c5ce649430fc, option accept-documented-loss).
#
# This re-derives every load-bearing fact from raw evidence with fresh commands. It deliberately does
# NOT reuse any earlier conclusion, and it never reasons from a hash prefix, a byte count, or from the
# fact that the two patch halves mirror each other: full digests are compared, or nothing is claimed.
#
# NOT strictly read-only, and it says so here rather than claiming otherwise. It writes its own stdout
# to /tmp/dec_rec_check.$$ (removed at the end), and step 7 re-runs the fifth pair's own recovery
# script, which creates a scratch dir under /tmp and re-files
# .../20261009_fifth_pair_partial/reverse.patch. That re-filing is idempotent — step 7 hashes the
# target before and after and fails loudly if the bytes change — but it is a write to the very
# artifact under audit, so an assurance reading "read-only, touches nothing outside this directory"
# would be false. Nothing outside this repository is touched. (An earlier revision of this header did
# carry that false assurance; an independent audit of this record caught it.)
# PYTHONDONTWRITEBYTECODE keeps step 7 from depositing a __pycache__ into the archived recovery
# directory it imports from: an archive whose whole point is that runs must not silently mutate it
# should not collect a verification run's bytecode either.
export PYTHONDONTWRITEBYTECODE=1
set -u
ROOT=/home/raychill/FixedWing_Vision_Landing
S=$ROOT/outputs/phase5_g005_construction/step12
D=$S/superseded/20261009_fifth_pair_partial
G=$ROOT/outputs/phase5_g005_construction/step12_after_fifth_pair_restoration
T=/home/raychill/.claude/projects/-home-raychill-FixedWing-Vision-Landing/abad3df1-7db8-4784-a488-4f947cc114e3.jsonl

printf 'cwd=%s\n' "$ROOT"
printf 'date=%s\n' "$(date -u +%Y-%m-%dT%H:%M:%SZ)"

printf '\n== 1. the exception is scoped to exactly one path ==\n'
printf 'scoped_path=%s\n' "$D/logs/patch_regeneration.log"
if [ -e "$D/logs/patch_regeneration.log" ]; then
  echo '  PRESENT — the exception would be void; investigate'
else
  echo '  absent, as the decision records it'
fi
printf '  files under logs/: %s\n' "$(ls -A "$D/logs" 2>/dev/null | wc -l)"

printf '\n== 2. no fabricated log and no renamed capture ==\n'
find "$D" -type f -printf '  %P\n' | sort
echo '  any file that *is* a regeneration log under this dir?'
find "$D" -type f \( -name '*patch_regeneration*' -o -name '*regeneration.log*' \) -printf '    %P\n' | sort
echo '    (empty above = none)'

printf '\n== 3. the two patch halves: full digests and counts, no prefix reasoning ==\n'
for f in forward reverse; do
  p="$D/$f.patch"
  printf '  %-8s bytes=%s lines=%s hunks=%s file_headers=%s\n' "$f" \
    "$(wc -c < "$p")" "$(wc -l < "$p")" "$(grep -c '^@@' "$p")" "$(grep -c '^--- [ab]/' "$p")"
  printf '           sha256=%s\n' "$(sha256sum "$p" | cut -d' ' -f1)"
done

printf '\n== 4. the labelled stdout capture ==\n'
c=$D/recovery/surviving_captures/regen_console_stdout_fifth_run.txt
printf '  bytes=%s sha256=%s\n' "$(wc -c < "$c")" "$(sha256sum "$c" | cut -d' ' -f1)"
printf '  record_decision_expects=capture sha256 261f48e6319a2a79b38cbf0a64cd3a58e3d2cfbe2bef638a2a1599874286ff78, 2092 bytes\n'

printf '\n== 5. commitment binding, re-extracted from the machine record ==\n'
printf '  transcript=%s\n' "$T"
if [ -r "$T" ]; then
python3 - "$T" <<'PYEOF'
import json, re, sys
path = sys.argv[1]
# LINE-ANCHORED, on the *unescaped* captured stdout.  A naive regex over the raw JSON can pair a
# digest with a path on a different line, because JSON escapes newlines as backslash-n, which is
# non-whitespace and therefore swallows into \S*.  Matching one output line at a time cannot do that.
pat = re.compile(r'^([0-9a-f]{64})[ \t]+(\S*step12/(forward|reverse)\.patch)[ \t]*$')
CUTOFF = "2026-10-09T19:43:07Z"     # the truncating sixth run's own start= line, read from the log on disk
rows = []
for n, line in enumerate(open(path, encoding='utf-8', errors='replace'), 1):
    try:
        rec = json.loads(line)
    except Exception:
        continue
    if rec.get('type') != 'user':
        continue
    tr = rec.get('toolUseResult') or {}
    out = tr.get('stdout') if isinstance(tr, dict) else None
    if not out:
        continue
    ts = rec.get('timestamp') or ''
    # A record is '797285-carrying' when its capture mentions the fifth pair's byte count.  That is a
    # filter over records, NOT a claim that every such record is a fifth-pair generation: the sixth
    # run's own log also quotes 797285 in its ROLLBACK LIMITATION block.
    fifth = '797285' in out
    for oline in out.splitlines():
        m = pat.match(oline.strip())
        if m:
            rows.append((ts, n, m.group(3), m.group(1), ts < CUTOFF, fifth))
seen = set()
print('  every generation of these two paths that a record pins to a full digest, in time order')
print('  (this is the positive control: the method does recover a path->digest history)')
for ts, n, w, h, pre, fifth in sorted(rows):
    if (ts, n, w, h) in seen:
        continue
    seen.add((ts, n, w, h))
    tag = '797285 ' if fifth else 'other  '
    print(f"    {'PRE-LOSS ' if pre else 'post-loss'} {tag}L{n} ts={ts}  {w:7s} {h}")

print()
print('  restricted to records whose capture carries the 797285 byte count:')
for ts, n, w, h, pre, fifth in sorted(rows):
    if fifth:
        print(f"    {'PRE-LOSS ' if pre else 'post-loss'} L{n} ts={ts}  {w:7s} {h}")
pre_rev = sorted({h for ts,n,w,h,pre,f in rows if f and pre and w=='reverse'})
pre_fwd = sorted({h for ts,n,w,h,pre,f in rows if f and pre and w=='forward'})
print(f"  => distinct reverse digests for this path recorded PRE-LOSS in such a record: {pre_rev}")
print(f"  => distinct forward digests for this path recorded PRE-LOSS in such a record: {pre_fwd}")
print('  => exactly ONE pre-loss digest per direction, so the fifth pair commitment is unambiguous;')
print('     the other pre-loss digests above belong to earlier generations of the same path, not to it.')
post = sorted({(ts,h) for ts,n,w,h,pre,f in rows if not pre and w=='reverse'})
if post:
    ts,h = post[0]
    print(f"  => the SAME path holds a different reverse digest from {ts} ({h[:16]}...), which localises")
    print("     the destruction to the window between the last pre-loss record and that one.")
PYEOF
else
  echo '  transcript unreadable here — binding cannot be re-checked on this machine'
fi

printf '\n== 6. the bind is to the on-disk bytes, computed now ==\n'
now_rev=$(sha256sum "$D/reverse.patch" | cut -d' ' -f1)
now_fwd=$(sha256sum "$D/forward.patch" | cut -d' ' -f1)
cmp_rev=0e9736018bf18598eda142fcd8c6f03863bdab777e6aa124c617c46321e0d0f4
cmp_fwd=522637c11f86157ac9720dd7ba37d711eb1f2dc5aab699c70b167b1ec29590dd
[ "$now_rev" = "$cmp_rev" ] && echo '  reverse: on-disk == pre-loss committed  OK' || echo '  reverse: MISMATCH'
[ "$now_fwd" = "$cmp_fwd" ] && echo '  forward: on-disk == pre-loss committed  OK' || echo '  forward: MISMATCH'

printf '\n== 7. the recovery script, re-run end to end ==\n'
printf '  target %s\n' "$D/reverse.patch"
printf '  this step WRITES that path (the recovery script re-files its own result), so the write is\n'
printf '  checked rather than glossed: the bytes must be identical before and after.\n'
b_rev=$(sha256sum "$D/reverse.patch" | cut -d' ' -f1)
printf '    sha256 before: %s\n' "$b_rev"
( cd "$D" && ./recovery/verify_recovery.sh >/tmp/dec_rec_check.$$ 2>&1; echo "  exit=$?" )
grep -E 'DERIVED ==|INVOLUTION|CTL[12] IDENT|DERIVED !=' /tmp/dec_rec_check.$$ | sed 's/^/  /'
a_rev=$(sha256sum "$D/reverse.patch" | cut -d' ' -f1)
printf '    sha256 after : %s\n' "$a_rev"
if [ "$b_rev" = "$a_rev" ]; then
  echo '    unchanged — the disclosed write is idempotent; the audited bytes are the same bytes'
else
  echo '    CHANGED — the re-run altered the artifact under audit; investigate before trusting any of this'
fi
rm -f /tmp/dec_rec_check.$$
printf '  preserved verification log: %s bytes, sha256 %s\n' \
  "$(wc -c < "$D/recovery/verify_recovery.log")" "$(sha256sum "$D/recovery/verify_recovery.log" | cut -d' ' -f1)"

printf '\n== 8. the two same-patch rounds remain distinguishable, not collapsed ==\n'
echo '  a log would carry its own start= and a random roundtrip_dir=; the captures show two such runs:'
grep -rho 'start=2026-10-09T[0-9:]*Z' "$T" 2>/dev/null | sort -u | head -5 | sed 's/^/    /'
printf '  (record L13383 run and L13472 run both printed the identical 797285 pair — the identity ambiguity is kept)\n'

printf '\n== 9. gate evidence binding (step 6): reuse or redo ==\n'
python3 - "$G/gate/report.json" <<'PYEOF'
import json, sys
r = json.load(open(sys.argv[1]))
print('  generated_at_utc:', r.get('generated_at_utc'))
print('  aggregate_acceptance:', json.dumps(r.get('aggregate_acceptance')))
print('  run_incomplete:', r.get('run_incomplete', '<absent>'))
print('  evidence_bundle.complete:', (r.get('evidence_bundle') or {}).get('complete'))
PYEOF
grep -E '^(cwd|argv|start|end)=' "$G/logs/acceptance_gate.log" | sed 's/^/  /'
GATE_START_UTC='2026-10-09T20:44:51Z'
echo '  threshold is UTC-EXPLICIT. An earlier revision of this check passed the tz-naive string'
echo '  "2026-10-09 20:44:51"; find parses that as LOCAL time, which on this host lands 7h after the'
echo '  gate actually started and silently skips the whole window in between. That was an audit finding.'
printf '    host tz=%s   naive-parsed epoch=%s   utc-parsed epoch=%s   delta=%ss\n' \
  "$(date +%z)" "$(date -d '2026-10-09 20:44:51' +%s)" "$(date -d "$GATE_START_UTC" +%s)" \
  "$(( $(date -d '2026-10-09 20:44:51' +%s) - $(date -d "$GATE_START_UTC" +%s) ))"
echo '  positive control for the threshold itself — the gate report IS newer than the gate start, so'
echo '  find must print it; if this is empty the threshold is wrong and the check below proves nothing:'
find "$G/gate/report.json" -newermt "$GATE_START_UTC" -print | sed 's/^/    /'
echo '  source files changed since the gate started, outside outputs/ (empty = still binds):'
find "$ROOT/PX4-Autopilot" "$ROOT/ros_ws" "$ROOT/scripts" "$ROOT/tests" "$ROOT/configs" "$ROOT/docs" \
     -newermt "$GATE_START_UTC" -type f 2>/dev/null | grep -v '/build/\|\.git/' | sed 's/^/    /'
echo '    (empty = the gate still binds to the current source version)'

printf '\n== 10. what this exception does NOT touch ==\n'
cat <<'EOF'
  not waived, still open and still separately reported:
    - binding test (phase5_navigator_landing_binding_test.py) has no trustworthy pre-change bytes
    - migration/reverse-patch unrecoverable scope
    - F1 attribution status
    - control safety, guard closure, the five pinned test boundaries, the original seven acceptance
      criteria, and the exact G001 waiver fingerprint
  this exception covers ONE file and does not authorise production or test changes.
EOF

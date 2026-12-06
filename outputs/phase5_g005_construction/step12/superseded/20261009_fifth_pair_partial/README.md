# Fifth pair — both patch halves PRESERVED; the regeneration log is not, and is an accepted single-file audit exception

This directory holds the fifth regeneration of step 12, the guard-pre-image fix produced under plan
`b2cc5ef3`. It is kept because its guard row was the first proper diff, and a reviewer comparing
regenerations may want it.

    forward.patch   797285 B   59 hunks   sha256 522637c11f86157ac9720dd7ba37d711eb1f2dc5aab699c70b167b1ec29590dd
    reverse.patch   797285 B   59 hunks   sha256 0e9736018bf18598eda142fcd8c6f03863bdab777e6aa124c617c46321e0d0f4
    logs/patch_regeneration.log   NOT PRESERVED — user-accepted single-file audit exception, see "The log" below

Both patch halves are now present and both carry the full sha256 the fifth run itself printed before
the loss. The pair diffed `597 → 613` against the step-5 capture
(`guard_admission/pre_image/phase5_session_record_snapshot_test.py.pre`, `5e318e65…`), and its guard
block was byte-equal to the standalone `guard_admission/` pair in both directions.

An earlier revision of this file argued that the `reverse.patch` could **not** be filed, because only
its byte count, hunk count and an 8-hex prefix survived. That argument was wrong, and it is superseded
here: the full digest does survive, in the machine record. It was found, the bytes were derived, and
they were checked against it.

## What was lost, and how

The sixth regeneration ran `regenerate_patches.sh` in place, which truncates `forward.patch` and
`reverse.patch` and rewrites them. The fifth pair's **reverse** and its **regeneration log** were not
copied aside first, so those two files were gone; the fifth pair's forward survived only because a
mis-targeted `cp` in the same rework carried it into `../20261009_pre_guard_preimage_fix/` — the
*wrong* directory — overwriting that directory's own original `forward.patch` (the 829108-byte
pre-fix one, `f5e09e03…`) on the way. That second loss was repaired in an earlier round and is
documented in that directory's README and `recovery/`; the restored `f5e09e03…` half is used here as
one of the two controls.

## The reverse: restored, and why these bytes are the original

`recovery/verify_recovery.sh` (its output is `recovery/verify_recovery.log`) rebuilds the reverse from
the surviving `forward.patch` using the generator's own law — forward and reverse are one diff emitted
with the two `--label` operands exchanged (`regenerate_patches.sh:182-183`) — with the tool kept from
the fourth-pair recovery, `../20261009_pre_guard_preimage_fix/recovery/mirror_patch.py`.

A re-encoding is only *the original* if it can be checked against something recorded before the
destruction. Four checks, all reproduced by the script:

* **The commitment is read, not asserted.** The fifth run printed its own `sha256sum` of both halves,
  and that output was captured in a prior agent session's machine record — the JSONL transcript
  `/home/raychill/.claude/projects/-home-raychill-FixedWing-Vision-Landing/abad3df1-7db8-4784-a488-4f947cc114e3.jsonl`,
  at **line 13383, `ts=2026-10-09T19:35:55.738Z`** (the run with `start=2026-10-09T19:35:46Z`) and
  again at **line 13472, `ts=2026-10-09T19:37:56.688Z`** (the run with `start=2026-10-09T19:36:16Z`),
  each carrying `0e973601…` for `.../step12/reverse.patch` and `522637c1…` for `.../step12/forward.patch`.
  Both records predate the truncating run, whose `start=2026-10-09T19:43:07Z` is read from the log now
  on disk. The script parses those two records, takes the digests **only** from entries timestamped
  before that cutoff, and treats them as the expected value; if the transcript were absent, the run
  would report that it is verifying against a bare constant rather than against the record.
* **Two positive controls on the same transform.** `mirror(sixth reverse) == sixth forward`
  (`f6910d70…`, both halves on disk) and `mirror(fourth reverse) == fourth forward` (`f5e09e03…`, the
  restored half). The transform is therefore shown exact on pairs where the answer is independently
  known, before it is used on the pair where it is not.
* **The target meets the commitment.** The derived file is `797285` B, `15687` lines, `59` hunks, `28`
  file headers and hashes to `0e9736018bf18598eda142fcd8c6f03863bdab777e6aa124c617c46321e0d0f4` —
  exactly the digest the fifth run recorded for itself. SHA-256 preimage resistance is what makes this
  conclusive rather than suggestive.
* **Involution.** `mirror(mirror(fifth forward))` reproduces `forward.patch` byte-for-byte.

The script files `reverse.patch` only if the commitment check and the involution check both pass; on a
mismatch it reports failure and files nothing.

Two caveats stated plainly. First, the fifth pair is a *historical* artifact: the live tree has since
moved on, so a fresh 28-file round-trip of **this** pair cannot be re-run — its round-trip was proven
at the time (`rev_ok=28`, `fwd_ok=28`, `roundtrip_rc=0`, captured pre-loss) and its identity is proven
now by digest. Second, `verify_recovery.sh` needs that transcript to re-verify; if the transcript is
ever pruned the bytes stay correct but the check degrades to the constants printed in this file.

## The log: not preserved, and the accepted single-file audit exception

`logs/patch_regeneration.log` for the fifth run is **not preserved and cannot be verified as
restored**. This is the half of the review finding that no restoration can satisfy. It is not waived by
the executor on its own authority: the disposition below is an operator decision recorded through the
Bridge, and it is scoped to this one file.

The reasoning, so that it can be checked rather than trusted:

* **A log is not a diff.** No surviving artifact mirrors it, so the label-exchange law that recovers a
  patch half does not apply to it. There is no re-encoding path in the surviving evidence.
* **No pre-loss digest of it was found, and none is recorded.** This is the decisive difference from
  the patch halves. A search of this repository, of `/tmp` and `/var/tmp`, and of the agent machine
  records finds only three files of this kind — the sixth log on disk, the fourth log (which survives,
  at `../20261009_pre_guard_preimage_fix/logs/`) and a partial stdout capture of the fifth run — and
  every 64-hex digest recorded for the fifth pair is a digest of a *patch*; none is a digest of the
  log. That is what the search found, and it is not proof that no other copy exists anywhere: a finite
  search cannot establish a universal negative, and this file does not claim one. What it does support
  is the narrower statement the decision rests on — no commitment to the log's bytes is recorded in any
  evidence reachable from this machine, so even a faithful re-rendering could be checked only against a
  byte count and a hunk count. That is a sanity check, not a commitment, and a file filed on that basis
  would wear a name it had not earned.
* **The original is also run-ambiguous.** Two fifth runs produced the identical `797285` pair
  (`start=19:35:46Z` and `19:36:16Z`, discernible only by their `roundtrip_dir=` value), so "the fifth
  log" is not even a single well-defined byte string from the surviving captures.

What *is* preserved is the audit's content. The fifth log was `tee`'d, and the run's stdout was also
redirected to a file that survives:
`recovery/surviving_captures/regen_console_stdout_fifth_run.txt`
(`261f48e6319a2a79b38cbf0a64cd3a58e3d2cfbe2bef638a2a1599874286ff78`, 2092 B, mtime
`2026-10-09 12:36` local) — copied here from `/tmp` before that directory is cleared. It carries,
verbatim and contemporaneously, the guard row (`pre_image_bytes=33294 pre_image_lines=597`,
`5e318e65…`, `reverse_restores_pre_image=yes`, both `*_block_equals_standalone_guard_patch=yes`,
`guard_pair_forward_bytes=3285`, `guard_pair_reverse_bytes=3285`, the two `guard_admission/` digests,
`final_rc=0`) and the `ROLLBACK LIMITATION` block. It is filed as what it is — a capture of stdout,
not the log — and is not renamed to `patch_regeneration.log`, because it is not that file.

### The decision, recorded

The rule for this rework is that an executor may not register a limitation and call the task complete,
so the unmet half went to the Bridge. It has been decided, by the operator, and the decision is bound
to this task:

    decision source    Bridge operator content decision (material replanning)
    selected option    accept-documented-loss
    request_id         255fbbea-2582-4e85-8e4e-c5ce649430fc
    request_digest     fd09db933caaff3686763f8af970e63b9148d6d64f011bafd8463e54805ebafd
    decision_digest    9ce759bf063b28ddbac7fa0d8eb21ba6f57820313a455a45f7060c167db29419
    bound plan         plan-5ddd7441-99dc-4946-b2f4-f7a14e4ce1af-cec783a8
                       (plan_digest 826501952f4752f5333d0e5a5c6c2fffc560babb8ddfd9e6a026715b7b1c65b6)
    approval_id        151dd0e9-a6c7-4132-a539-b6214ec89f1e
    consumed_at        2026-10-10T04:38:18.314Z
    scope              this file and this file only —
                       .../20261009_fifth_pair_partial/logs/patch_regeneration.log

What the decision does and does not mean:

* It accepts that the original log is **not preserved and cannot be verified as restored**. The
  original bytes and the original file's own hash remain missing and are still recorded here as
  missing. Nothing in this directory claims the log was recovered, and nothing should be written as
  though it was.
* It **does not close G005** and it closes no other item. The binding test's missing real pre-change
  bytes and the migration/reverse-patch unrecoverable scope, F1's attribution status, control safety,
  the guard closure, the five pinned test boundaries, the original seven acceptance criteria, and the
  exact G001 waiver fingerprint are all untouched by it, and the exception authorises no production or
  test change.
* The corresponding item in `G005-AUDIT-HISTORY-STILL-MISSING` may be closed as a **user-accepted
  single-file audit absence** only after the independent implementation review has checked this
  decision ID, these three documents, the capture's label and full hash, and the fifth pair's pre-loss
  commitment binding. Until then it stays open, and it must never be recorded as a successful technical
  recovery of the log.

Until that review, this directory should be read as: **both patch halves restored and verified; the
regeneration log unrecoverable, with its audit content preserved as a labelled capture and the
exception accepted on the record.**

## Current state of the older pairs

The current (sixth) pair is intact and round-tripped (`f6910d70…` / `ef284ce4…`, `804954` B, 59 hunks),
the fourth pair is intact in both directions (`f5e09e03…` / `fe0edc25…`), and this fifth pair now
matches it. Every lost file's identity — byte count and sha256, to the precision it was ever recorded
— is stated in the surviving logs and in `../../migration_and_rollback.md`.

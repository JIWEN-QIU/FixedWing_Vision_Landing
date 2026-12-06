# Recovery of the overwritten pre-fix `forward.patch`

The pair archived one level up is `829108` B / 56 hunks in both directions, `f5e09e03…` forward and
`fe0edc25…` reverse. Its `forward.patch` was destroyed in place by a mis-targeted `cp` during the
`b2cc5ef3` rework, and no surviving *copy* of those bytes existed as a file on this filesystem. The
bytes were nonetheless still present, in a different encoding, inside the surviving `reverse.patch`,
because `step12/regenerate_patches.sh` emits the two halves from one per-file diff with the two
`--label` arguments exchanged (`:182–183`). The two files in this directory are what turned that
observation into a checked restoration, kept here so it can be re-run rather than taken on trust.

    mirror_patch.py        re-encodes one half of a generated pair into the other
    verify_recovery.py     verifies the restored file; writes verify_recovery.log beside itself
    verify_recovery.log    the log of the run that verified the installed file

## Run it

```bash
cd outputs/phase5_g005_construction/step12/superseded/20261009_pre_guard_preimage_fix/recovery
python3 verify_recovery.py     # exit 0 on PASS; rewrites verify_recovery.log
```

`verify_recovery.py` locates the repo root and the pair from its own path, needs no arguments, and
touches nothing outside a scratch directory it creates and removes. It checks the installed file in
four ways, two of which do not involve the transform at all:

| | check | what it rules out |
|---|---|---|
| A | bytes / hunks / sha256 against the identity recorded before the loss | the file being anything other than the committed one |
| B | `mirror_patch.py` re-encodes the surviving reverse into a forward and must match the installed file byte for byte | the two halves no longer pairing |
| C | each of the 28 rows re-derived from scratch with the real `diff` against the real baselines | the content being wrong even though it is self-consistent |
| D | a real `patch` round trip: forward applies, then reverse restores | the pair being merely byte-wise reversible |

Check C is the one that does not care how the file was produced: it never asks the transform, only
whether the same `diff` invocation that generated the pair still reproduces the file from the
baselines. 27 of the 28 rows match byte-identically. The 28th —
`PX4-Autopilot/test/phase5_g005_consumer_boundary_driver.cpp` — cannot, because its live file was
extended 509 → 616 lines after the fourth pair was cut; it is checked against the surviving reverse
half instead, whose 509 removed lines flip-match the recovered 509 added lines, agreeing with the
pre-fix log's `+509 -0` for that row.

## Latest run

`VERDICT: PASS` (exit 0), against the installed pair:

* identity `829108` B / 56 hunks / `f5e09e03…` — all MATCH; surviving reverse `fe0edc25…`
* re-encoded half byte-identical to the installed `forward.patch`
* 27/28 rows re-derived identical, 1 differing (the expected driver row)
* forward apply exit 0, 27/28 rows equal the live tree; reverse apply exit 0, 28/28 restored

The full output is in `verify_recovery.log`.

## Why the restoration is legitimate rather than a plausible-looking substitute

The load-bearing fact is the sha256. `f5e09e03…` was committed in three independent places before the
loss — the pre-fix regeneration log (`logs/patch_regeneration.log:36`), the directory README, and the
reviewer's `G005-AUDIT-PATCH-OVERWRITTEN` finding — so the file's identity was fixed while its bytes
were not, and a re-encoding that meets that hash is not a candidate for the file, it is the file. The
transform itself was proven exact before being pointed at the lost half: applied to the current
(sixth) pair, whose halves both exist, it reproduces `forward.patch` from `reverse.patch` byte for
byte over the whole 804954-byte stream (`cmp` clean, 28 files, 59 hunks, `f6910d70…` on both sides).
And the restoration is corroborated without the transform anywhere in the loop: the README cites the
guard's whole-file hunk at `forward.patch:14809`, and the restored file carries `@@ -0,0 +1,613 @@`
on exactly that line.

The incident narrative is not rewritten by any of this. A `cp` did destroy the file, the fifth pair's
reverse and log were lost the same way, and at the time no copy existed — the filesystem-wide search
was re-run for this round across every mount, the VMware host share included, with the same result.
What the recovery supersedes is only the conclusion that the bytes had to stay gone.

That applies to the fifth pair too, and it has since been applied to it: the fifth pair's
`reverse.patch` was recovered by the same law and checked against the full digest the fifth run
recorded for itself before the loss, so **both** of its halves are now preserved under
`../../20261009_fifth_pair_partial/`. Its *log* is the one file in this archive that genuinely cannot
come back — a log is not a diff and no digest of it was ever recorded — and that single unmet half is
escalated to the Bridge there rather than closed.

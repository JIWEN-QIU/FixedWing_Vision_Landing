# Superseded patch pair — preserved audit

These files are the pair and log that were on disk **before** the bounded rework that fixed
`G005-GUARD-PATCH-WRONG-PREIMAGE`.

What was wrong with them, stated plainly: the guard row
(`PX4-Autopilot/test/phase5_session_record_snapshot_test.py`) was carried **whole**.
`forward.patch` emitted it as a 613-line addition from `/dev/null` (`@@ -0,0 +1,613 @@` at
`forward.patch:14809`) and `reverse.patch` emitted `@@ -1,613 +0,0 @@`, i.e. its reverse **emptied** a
file this revision did not create. The separate `guard_admission/forward.patch` /
`guard_admission/reverse.patch` pair was already correct, and that is exactly the trap: a correct
standalone guard patch does **not** make the main pair reversible.

Why it happened: `pre()` consulted only the 18-file snapshot under
`outputs/phase5_g005_implementation/baseline/`, which predates the G003-era guard. A snapshot miss
fell through to `/dev/null`, which is the right answer for a file this revision *creates* and the
wrong answer for a file it only *edits*.

The corrected pair at `../forward.patch` / `../reverse.patch` uses the step-5 capture
`../../guard_admission/pre_image/phase5_session_record_snapshot_test.py.pre`
(33294 B, 597 lines, sha256 `5e318e65a7cb554fb6dc83a173bf816a30dc44779d89d769008c5f2a3ca501d2`) as the
guard row's pre-image, and the regeneration log records both the `cmp` proof that the reverse
restores those 597 bytes and a byte comparison of the main pair's guard block against the standalone
guard pair.

Nothing else about these files is being claimed: the other 27 rows were, and remain, faithful to the
baselines the log names.

## The `forward.patch` that was overwritten, and its restoration

The pair archived here is `829108` B / 56 hunks in both directions, `f5e09e03…` forward and
`fe0edc25…` reverse. The `forward.patch` half **was** destroyed in this directory during the later
rework: a mis-targeted `cp` copied the *fifth* pair's `forward.patch` (797285 B, `522637c1…`) onto
this path. That copy has since been moved to `../20261009_fifth_pair_partial/`, where it is correctly
labelled. A filesystem-wide search for the original byte count (829108) — re-run for this round
across every mount, including the VMware host share, which the earlier `find / -xdev` hunt would not
have entered — found no surviving *copy* of those bytes.

That incident account is accurate and stands. **The conclusion that the bytes themselves were gone
does not.** They were present the whole time, inside the surviving `reverse.patch`, in a different
encoding, because `regenerate_patches.sh` emits the two halves from one per-file diff with the two
`--label` arguments exchanged (`:182–183`). The exchange is mechanical — swap the two header labels,
swap each hunk's two ranges, and swap the two groups of each change region while flipping their signs
(a unified diff prints a change region as all `-` lines, then all `+`) — so every body byte of one half
is a body byte of the other. `recovery/mirror_patch.py` performs that re-encoding, and it is proven
rather than assumed: applied to the **current** pair, both of whose halves exist, it regenerates
`forward.patch` from `reverse.patch` byte for byte (`cmp` clean over 804954 B, 28 files, 59 hunks,
`f6910d70…` on both sides).

The recovered file is back at `forward.patch` and matches the identity this README and
`logs/patch_regeneration.log` fixed before the loss — **829108 B, 56 hunks, sha256
`f5e09e0318f91a24af3904f9823acbacc1f6912167ce3bf8ddfbb5642fb660c7`** — verified independently of the
transform by `recovery/verify_recovery.py` (log: `recovery/verify_recovery.log`): 27 of 28 rows
re-derived byte-identically with the real `diff` against the real baselines, the 28th
(`test/phase5_g005_consumer_boundary_driver.cpp`, whose live file grew 509→616 after the cut)
flip-matching the surviving reverse 509/509 and the pre-fix log's `+509 -0`, and a full round trip
(forward applies at exit 0 leaving 27/28 rows equal to live; reverse then applies at exit 0 restoring
28/28). The README's own line reference corroborates it without any transform involved: the guard's
whole-file hunk `@@ -0,0 +1,613 @@` sits at `forward.patch:14809`, exactly where this file says.

So the pair stands in both directions again, and the `@@ -1,613 +0,0 @@` hunk that emptied the guard —
the whole reason for the rework — can now be read forward as well as backward. Nothing else about
these files is claimed; `reverse.patch` and `logs/patch_regeneration.log` remain the authentic
pre-fix artifacts, and the recovery tooling and its log are kept under `recovery/` so the restoration
can be re-run rather than taken on trust.

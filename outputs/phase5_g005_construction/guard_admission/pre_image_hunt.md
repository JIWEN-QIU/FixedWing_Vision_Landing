# Read-only hunt for a trustworthy pre-change image of `phase5_navigator_landing_binding_test.py`

Target: `PX4-Autopilot/test/phase5_navigator_landing_binding_test.py`
As measured on the working tree: 128 015 bytes, sha256 `22871daca71a3df54a7b41d57bfef28a4ab2bc2221a586e42127646b96d14f1d`,
mtime 2026-10-09 10:46:37 -0700.

Purpose: step 6 of the approved plan edits this file. The patch pair's baseline (the 18-file snapshot
under `outputs/phase5_g005_implementation/baseline/`) does not contain it, so the pair carries it
whole and its reverse patch **deletes** it. Before declaring that unavoidable, the plan requires a
read-only search for real pre-change bytes — not the current file, not another Git HEAD version, not
a reconstruction from reverse logic.

Everything below was read-only. The working tree was not modified by this hunt.

## Sources checked, and why each is ruled out

| # | Source | Result | Reason it cannot serve as a pre-image |
|---|--------|--------|----------------------------------------|
| 1 | Git object store, PX4 submodule | ruled out | `git status` reports `??`; `git log --all -- <path>` is empty — the file was never committed, so no object exists at any revision. |
| 2 | `git stash list`, `git fsck --lost-found` | ruled out | Both empty. No dangling blob to recover. |
| 3 | `outputs/phase5_g005_implementation/baseline/` | ruled out | Directory holds 18 files; the target is not one of them. |
| 4 | `PX4-Autopilot/test/__pycache__/…cpython-38.pyc` | ruled out | Compiled 2026-10-09 **10:47:52**, i.e. 75 s *after* the source's own 10:46:37 mtime — it is bytecode of the post-edit file. It would also lose comments and exact formatting, so even the pre-edit `.pyc` could not yield byte-exact source. |
| 5 | Staged trees `/tmp/rt_fwd`, `/tmp/rt_fuzz_fwd`, `/tmp/mut2` | ruled out | Each is a partial tree from earlier patch rehearsals; the target is absent from all three. |
| 6 | `/tmp` pre-change captures: `phase5_binding_baseline.txt` (125 086 B, Sep 30), `phase5_candA_*.txt`, `phase5_probe_run.txt` | ruled out | These are test **run output** (`CHECK … PASS` lines), not source bytes. Useful as behavioural evidence; not a pre-image. |
| 7 | `/tmp/phase5_g005_implementation/pre_change/phase5_navigator_landing_binding_test.out` | ruled out | 155 bytes: `Ran 55 tests … OK` — a verdict, not the file. |
| 8 | Editor sidecars (`*.orig`, `*.bak`, `*~`, `*.rej`, `*.save`) under repo and `/tmp` | ruled out | None exist. |
| 9 | Archives / bundles (`*.tar`, `*.tar.gz`, `*.tgz`, `*.zip`, `*.bundle`) | ruled out | None under the repo or `/tmp`; no git bundle anywhere within depth 4. |
| 10 | Host-shared folder `/mnt/hgfs/vm_share` | ruled out | Contains `FixedWing_Phase34_Real_NxtPX4v2_20260820.tar.gz` (Aug 20). Listed without extracting: `tar tzf … \| grep -ci phase5` = **0**, and `grep -ci navigator_landing_binding` = **0**. It is a Phase 3/4 package that predates Phase 5 (which begins 2026-09-29) and therefore cannot contain this file at any revision. |

## Evidence that the file did pre-exist this revision

The absence of a pre-image is not the absence of the file. Both named gate capture sets contain a
stdout/stderr/driver triple for this exact test at earlier checkpoints:

- `outputs/phase5_g003_evidence/gate/phase5_03_phase5_navigator_landing_binding_test.{driver.json,stdout.bin,stderr.bin}`
- `outputs/phase5_g003_evidence/gate_branch_rework/phase5_03_…`
- `outputs/phase5_g004_evidence/gate/phase5_04_…`

So the suite existed and was run at G003 and G004, before this revision touched it.

## Conclusion — registered, not waived

No trustworthy pre-change bytes for `PX4-Autopilot/test/phase5_navigator_landing_binding_test.py`
exist anywhere reachable from this VM. Therefore:

1. The reverse patch for this path **deletes a pre-existing file**. That is not a full rollback, and
   must not be reported as one.
2. This limitation is **not** waived as acceptance-complete. It remains open for the independent
   implementation review to adjudicate.
3. The migration manifest must **forbid** treating that path as a new file of this revision.
4. Bidirectional patch success in `regenerate_patches.sh` is evidence only against the actually
   selected 18-file baseline. It does **not** show this file's own history is restored.
5. What *is* exactly reversible is this revision's guard admission, whose pre-image was captured in
   the same change before editing, and which is delivered as
   `guard_admission/forward.patch` + `guard_admission/reverse.patch`.

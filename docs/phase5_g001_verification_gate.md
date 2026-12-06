# Phase 5 G001 verification gate

Operational notes for `scripts/verify_phase5.py`, the fixed final verification command required by
Goal G001. Authority: the approved Phase 5 handoff plus the operator addendum
`.omx/plans/phase5-g001-baseline-waiver-20260929.md`.

## Running it

```bash
cd /home/raychill/FixedWing_Vision_Landing
/usr/bin/python3 scripts/verify_phase5.py
```

Exit status is `0` only for aggregate acceptance and `1` for any rejection. The full report is
printed as JSON and also written to `outputs/verify_phase5/report.json` together with the raw
stdout/stderr evidence bundle.

Options: `--evidence-dir`, `--ros-pythonpath`, `--timeout`. There is deliberately no option that
skips, ignores, or relaxes a failure.

The gate is safe to run repeatedly: it never starts SITL, Gazebo, roscore, roslaunch, or any
simulator, and a discovered Phase 5 module whose path names a simulator is refused rather than
run. What that screen does and does not establish is set out in the hardening notes. SITL and
real-aircraft acceptance remain separate operator-owned activities.

## Entrypoints

Nine fixed host-side Python suites, each recorded with exact cwd, argv, exit code, and complete
raw stdout/stderr byte streams with a separate SHA-256 per stream:

| Name | cwd | Suite |
| --- | --- | --- |
| `px4_phase3_ground_alignment_state` | `PX4-Autopilot` | Phase 3 static contract checks (waiver-eligible, see below) |
| `px4_phase3_ground_alignment_protocol` | `PX4-Autopilot` | Phase 3 MAVLink/uORB protocol guard |
| `ros_runway_state_estimator` | `ros_ws/src/runway_state_estimator` | `RunwayState` contract |
| `ros_fixedwing_visual_guidance` | `ros_ws/src/fixedwing_visual_guidance` | `GuidanceCommand` contract |
| `ros_px4_interface` | `ros_ws/src/px4_interface` | bridge, semantic adapter, messages |
| `ros_runway_vision` | `ros_ws/src/runway_vision` | inference and centreline contracts |
| `ros_bringup` | `ros_ws/src/bringup` | evidence recorders and launch wiring |
| `repo_tests` | repository root | Phase 1-4 contract, separation and wiring suites |
| `repo_scripts_tests` | repository root | Phase 4 native takeoff automation contracts |

Two things the inventory established, and which the gate depends on:

* Only `bringup` is wired into catkin (`catkin_add_nosetests`). The other four ROS packages hold
  runnable suites that `catkin_make run_tests` never sees, so the gate invokes them directly.
* `CLAUDE.md` advertises `python3 -m unittest discover scripts/tests` from `PX4-Autopilot`, but
  neither `PX4-Autopilot/scripts/` nor `PX4-Autopilot/tests/` exists. That command exits `0`
  having collected zero tests. Every entrypoint therefore requires a reviewed minimum number of
  collected tests (see below); an empty — or silently collapsed — suite can never count as a
  passing suite.

## Reviewed count floors

Each fixed entrypoint carries a reviewed lower bound on how many tests it must collect
(`REVIEWED_MINIMUM_TESTS`), recorded in the report as `minimum_tests` beside the observed count. A
suite that silently collects fewer tests than it did at review time is a *missing tests* failure,
not a pass.

The hazard is concrete, not hypothetical. While probing this gate, a module that terminated the
process during discovery left `repo_tests` reporting `Ran 1 test ... OK` and exiting `0`, and
nothing rejected it: the stream was internally consistent, the exit code was the success code, and
the observed counts were self-consistent. Only a floor sees that. The collapse is now rejected with
`no_tests_collected: repo_tests ran 1 tests but at least 155 is required`.

Floors are lower bounds, so adding tests keeps the gate green; removing any trips it and requires
review. The Phase 3 baseline entrypoint is pinned exactly by `REVIEWED_BASELINE_COUNTS` before its
floor is consulted, and its table entry exists only for completeness.

## Waived baseline exception

The Phase 3 static suite is expected to exit **nonzero**. Exactly three reviewed failures are
classified `waived_baseline`:

1. `test_front_contact_plane_matches_the_measured_rear_contact_depth` — the assertion for
   `<max_contacts>8</max_contacts>` at line 120 fails; `front_collision` carries
   `<max_contacts>1</max_contacts>` and `<min_depth>0.005</min_depth>`.
2. `test_front_steer_mapping_preserves_the_verified_phase3_sign` — the assertion for
   `<input_scaling>0.60</input_scaling>` at line 115 fails; the actual scaling is `-0.75`.
3. `test_phase4_passive_trace_is_built_and_sdf_is_synchronized` — `self.assertIn(token, sdf)` at
   line 109 fails for the exact token `frontWheelLink`.

Classification requires the reviewed counts (27 tests, 3 failures, 0 errors, 0 skips), exactly
those three test ids, and per-test semantic evidence: the reviewed source line, the reviewed
`AssertionError` message, and the observed conflicting value. A failure under one of those names
for a *different* reason is rejected, as is the appearance of any other failure, error, or skip.

The exception is pinned to a continuing-waiver fingerprint — the Phase 3 static test file hash,
both named Phase 3 SDF hashes, and the Gazebo submodule revision. If any of those changes without
renewed review the exception does not apply and verification fails. The match is against the exact
reviewed key set: a fingerprint carrying an extra component is rejected rather than treated as a
superset, so a component cannot be smuggled in beside the reviewed four.

Project and PX4 HEAD plus dirty-worktree state are recorded as kickoff provenance only; they are
not freeze points. Dirty state is recorded as the full `git status --porcelain` listing plus a
hash of it, not a bare count — two different dirty sets of equal size are indistinguishable by
count, so a path that changed or was lost would leave no trace.

It is recorded **per worktree** (`dirty_state_by_worktree`, for `project`, `px4` and `gazebo`),
because the three are separate git repositories stacked as submodules. A listing taken in the
outer project reports each submodule as a single ` M PX4-Autopilot` line: that announces that
something inside PX4 changed while saying nothing about what, and the SDF triad the waiver is
pinned to lives inside it. Measured on the reviewed tree, the outer listing shows one such line
while PX4 carries six dirty entries of its own and Gazebo one. The flat `dirty_state` key is
retained as the project worktree's entry, so a reader of an earlier report is not misled about
which worktree it describes.

The report keeps underlying suite status separate from aggregate acceptance: the raw PX4 exit
code stays nonzero and the three cases remain visible as waived failures. The suite is never
reported as passing.

## Phase 5 coverage requirement

The gate fails closed while Phase 5-specific automated tests are absent, so existing top-level
tests can never satisfy it. A module counts as Phase 5 coverage when it is a test module under a
Phase 5 test root and either

* lives in a directory named `phase5`, or
* has a Phase 5 token (`phase5`, `phase_5`) in its filename and matches a test-naming convention
  (`test_*.py` prefix or `*_test.py` suffix — both appear in this repository).

Filenames that merely mention landing, rollout, or vision are deliberately not matched: existing
Phase 3 files such as `test_phase3_landing_pause_contract.py` would otherwise let the gate claim
coverage that does not exist. A later goal that names its Phase 5 tests without a `phase5` token
must extend this rule deliberately, with review.

The accept path is verified, not assumed. Adding a throwaway passing module
`tests/test_phase5_gate_probe_tmp.py` and re-running the same fixed command produced exit `0` with
`accepted: true` and an empty reason list, while the three waived Phase 3 failures stayed visible
and the raw PX4 exit code stayed nonzero. That is the contract later goals rely on: the gate is
not a permanent-fail stub, and it turns green on the same command once Phase 5 tests exist. The
probe was deleted immediately afterwards. This is deliberately **not** automated as a test — a
test that creates a Phase 5 file would, if it ever crashed before cleanup, leave behind exactly
the artefact that satisfies the coverage rule, which is the false accept this gate exists to
prevent.

Each discovered module is run by path and must collect at least one test and pass.

The module is not run as `python -m unittest <module>`. That form imports the module and then
trusts the child's own stderr, so import-time code could write a synthetic
`Ran 1 test ... OK` and `sys.exit(0)` with no test ever running. Instead the gate runs a small
driver that loads the module, runs the tests itself, and records the counts it observed in a
separate JSON file. The run is accepted only if that file exists, reports no load error, loaded
at least one test, ran exactly as many as it loaded, and agrees with the summary on the stream.
A module that bails out during import is recorded as `SystemExit` and rejected. The driver loads
by file path, not by dotted name, because a test root such as `PX4-Autopilot/test` is not a valid
dotted module path.

Two hazards the rule protects against, both present in the working tree:

* The verifier's own deterministic tests (`tests/test_g001_phase5_verifier_gate.py`) exercise the
  gate, not the Phase 5 feature, and are excluded by name so they can never satisfy the coverage
  requirement.
* Stale bytecode from an abandoned earlier attempt survives without its source
  (`PX4-Autopilot/test/__pycache__/phase5_landing_vision_guidance_state_test.cpython-38.pyc`
  among others). Discovery reads `.py` sources only, so a `__pycache__` corpse is never coverage.

## Environment

The ROS packages' tests transitively import `rospy`/`roslib`, so the gate prepends
`/opt/ros/noetic/lib/python3/dist-packages` to `PYTHONPATH` for every entrypoint instead of
depending on the caller having sourced a ROS environment. Without it, suites fail for environment
reasons rather than real regressions.

A reentrancy guard marks child processes; a nested invocation refuses to run and exits nonzero.
The guard can only ever refuse, so it cannot be used to weaken the gate. Presence of the marker
is what matters, not its value — an empty-valued `PHASE5_VERIFY_ACTIVE` still refuses.

## Evidence bundle integrity

Streams are written as each entrypoint finishes, but `report.json` is written once at the end, so
an interrupted run would otherwise leave one run's raw bytes sitting beside an earlier run's
report — with recorded hashes that no longer describe the files on disk. A `run_incomplete`
marker is written before the first stream and removed only after `report.json` is in place;
`evidence_bundle_is_complete()` treats a bundle with the marker present as untrustworthy.
`report.json` itself is written to a temporary file and renamed, so a reader never sees a
half-written report. A refusal writes its own rejection report rather than exiting nonzero while
a previous run's `accepted: true` stays on disk.

Fixed stream names mean a rerun overwrites its own output, but a **driver result is named after
the module that produced it**, so a module that later disappears — a reverted probe, a renamed
test — leaves its driver JSON behind. The directory then describes two runs at once, and an
artifact from a module that no longer exists reads as evidence for a run the report says nothing
about. This happened for real: a deleted probe's driver JSON survived in the canonical bundle.
The gate therefore clears its own filename patterns (`*.stdout.bin`, `*.stderr.bin`,
`*.driver.json`) before writing anything; unrelated files in a user-supplied `--evidence-dir` are
left alone. The report records what was removed (`stale_files_removed`) and the bundle's final
contents (`files`), so a reviewer can see the directory holds exactly one run rather than having
to diff it against expectations.

A recorded stream hash describes the bytes of *its own* run and is not reproducible across runs:
`unittest` writes `Ran N tests in X.XXXs`, so two runs of the same unchanged suite produce
different stderr bytes. Verified by diffing two consecutive runs of the Phase 3 static suite with
the elapsed-time field normalised — identical otherwise. A hash that differs between two runs is
therefore not by itself evidence of tampering; re-derive against the bytes written in the run the
report describes.

## Hardening notes

Several of these came out of an adversarial review of the gate, and each has a test:

* Discovery matches a `phase5` directory **relative to the test root**, not anywhere in the
  absolute path. Testing every component would mean that cloning the repository under a directory
  named `phase5` turns every Phase 3/4 suite into Phase 5 coverage.
* The raw stream's `FAIL:`/`ERROR:` header count must reconcile with the summary counts. Parsing
  alone only recognises well-formed `FAIL: id (class)` headers, so a malformed or subtest-style
  header (`FAIL: test_a (cls) (i=1)`) was previously invisible.
* The summary line's **outcome must agree with the counts on that same line**. `unittest` writes
  `OK` only when nothing failed and `FAILED (...)` only when something did, so a stream saying one
  while counting the other is malformed, truncated or edited. Both directions were false accepts
  before this check: the Phase 3 stream rewritten to end in `OK (failures=3)` was still classified
  as the reviewed baseline, because every other check only looked at counts; and an ordinary suite
  whose last line is a bare `FAILED` (failures=0, errors=0) was accepted as **passing** — a failing
  run read as a green one. Found by independent review, not by this gate's own probes.
* Discovered Phase 5 modules are screened against the SITL hazard markers on their **path only**.
  Screening the full argv would flag every module, because the driver source embedded there
  mentions `unittest.TestLoader`, which lower-cases to contain the `.test` marker. The screen
  covers each fixed entrypoint's `cwd` too, so checking the repository out under a path that
  itself contains a hazard token fails every entrypoint — a refusal, not a silent pass.
* The marker list carries the bare token `sitl`, not just the spellings built from it. Listing
  only `px4_sitl`, `sitl_run` and `auto_sitl_test` is decoration: `tests/test_phase5_sitl_e2e.py`
  matches none of them, satisfies both Phase 5 discovery rules, and would have been executed by
  the gate that must never start SITL. Found by independent review — the earlier report claimed
  the screen was SITL-safe without a case that named SITL outright. Pinned by
  `test_a_phase5_module_named_for_sitl_is_screened_out` and, through the real composition, by
  `test_a_sitl_named_phase5_module_is_refused_and_never_executed`, which asserts the module is
  refused *before* execution — a module that ran and was then rejected has still run.
* Screening a discovered module's **source** as well as its path was tried and rejected. Marker
  presence cannot distinguish mentioning a simulator from starting one: applied to this
  repository's existing test modules it refuses 12 of 26, among them ordinary static wiring tests
  such as `tests/test_phase3_sitl_wiring.py` that name a launch file in an assertion without
  launching anything. A future Phase 5 test of that shape would have been refused, failing the
  gate closed against the goals it exists to serve. The path screen is the boundary: a module
  whose *name* declares SITL is out of scope for host-side automated tests, and one that merely
  mentions a simulator is not.
* A timeout records `streams_complete: false` and says so. What was captured is a prefix of
  unknown length, and an empty prefix hashes exactly like a genuinely silent process.
* A timed-out entrypoint is killed as a **process group** (`start_new_session` plus `killpg`), not
  merely as a direct child. `subprocess.run(timeout=...)` kills only the child, leaving anything
  it spawned reparented and still running — for this gate, a simulator or recorder outliving the
  verification that gave up on it. Measured with a `/proc`-based counter: the shipped path leaves
  `0` surviving grandchildren, the pre-fix path leaves `1`. (Measure this with `/proc`, not
  `pgrep -f`: `pgrep` matched nothing here while a live matching process existed, which silently
  turned an earlier attempt at this measurement into two uninformative zero readings.)
* The Gazebo submodule revision is reported as `null` when the submodule is not registered,
  rather than falling back to the enclosing PX4 repository's HEAD — a plausible-looking wrong
  hash is worse than no hash.

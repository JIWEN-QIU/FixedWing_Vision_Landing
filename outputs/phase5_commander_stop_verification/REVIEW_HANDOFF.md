# Reviewer handoff — Phase 5 Commander handshake and landing stop dwell

Plan step 12 asks for four things: the narrow diff, the command evidence, the acceptance mapping,
and the residual limits. They are here, in that order, with the file that carries each one. This
package is submitted for independent review; nothing in it is an approval, and no approval is
consumed by producing it.

## What changed, and where to read it

| Artifact | What it is |
|---|---|
| `narrow_diff.patch` | the change itself — 22 files, `diff -u` with `a/`/`b/` prefixes. `git apply -p1 --reverse` from the PX4 root checks cleanly against the tree it was generated from, which is what verifies the prefixes, the context and the added files' content; forward application onto a pristine baseline tree was not performed here (the baseline copies are in `baseline/`, and the two `GIT_BASELINE` files come from `git show HEAD:<path>`) |
| `narrow_diff.patch` SHA-256 | `11122a34a539824ae80fcd75cd05db80085b9afa4cb7a0468057d8d0e49444c6` (22 files, 11,757 lines, regenerated after the ninth round's last write to a file it carries, which is the new Commander scenario and the integration driver's list; `git apply -p1 --reverse --check` from the PX4 root is clean). The eighth round's delivered patch was `ab38740b9e8b04b922ad946b2433ad915d0138955884d00840c746b20cb21109` at 11,586 lines. The seventh round's delivered patch was `78fd7fd6b7b5c2b7c7f6efd2572d0ae7344fddfc6011aa328b6a7ca4335f92e0` at 10,440 lines, and the eighth round's first regeneration of it was `56ce8eb0…` at 11,545 lines, made before that check existed. The fourth round's patch is kept beside it as `narrow_diff_pre_round5.patch`, `bfaffb91b9b28e1eb42cbb11d4eeff9b74ef653238b1eff52d01278f7ab99c14`. **The fifth, sixth, seventh and eighth rounds' intermediate patch bytes are gone**: the generator rewrites the file in place, so each round's regeneration overwrote the revision this table cited until then, and no copy of any of them exists anywhere on the filesystem. The ninth round is subject to the same rule: the copy above is the only one, regenerated in place after the round's last write to a file the patch carries — which is why it postdates the mandated wording correction, the new scenario, the list sync and round 3's re-run. They are recorded as superseded rather than reproduced from memory; each round's delta is stated by file and anchor in `ACCEPTANCE.md`, from which it is fully recoverable |
| `narrow_diff.py` | how the patch is produced, and what it refuses to include |
| `narrow_diff.stdout.txt` | the generator's own output: the 22 changed, the 4 deliberately-unchanged, the 6 disclosed-but-undiffable |

The three-set taxonomy matters more than the count, and each is argued in `ACCEPTANCE.md`:

1. **Ten files diffed against `baseline/`** — copies taken before any production edit. Four further
   baseline files are byte-identical and are therefore absent from the patch; they are pre-existing
   dirty state this goal left alone.
2. **Two files diffed against git `HEAD`** — `src/modules/commander/CMakeLists.txt` and
   `src/modules/fw_mode_manager/CMakeLists.txt`. The generator asserts each change is additions-only
   before admitting it. Step 1 did not copy these files, so without this mechanism their one-line
   changes would have appeared in no diff at all.
3. **Six files named, hashed, and *not* diffed** — `test/phase5_navigator_landing_binding_harness.cpp`,
   `test/phase5_phase3_differential_harness.cpp`, `test/phase5_phase3_differential_test.py`,
   `test/phase5_navigator_landing_binding_test.py`, `test/phase5_session_record_snapshot_test.py` and
   `test/phase5_session_record_mutation_probe.py`.
   They are untracked (earlier Phase 5 goals created them and never committed them) and this goal
   edited them, so no pre-change text exists anywhere.
   **This is the one real hole in the diff, and it is the first thing worth a reviewer's
   scepticism** — see "Where this delivery is weak" below. Two of the first four changed again in the
   third rework round (the boundary case for the fourth review's R1), the fifth was added to this
   declaration in the fourth rework round, and the sixth in the fifth — each time because it had been
   edited by an earlier round without being declared, which an independent sweep of that round's
   package flagged and which is recorded in `ACCEPTANCE.md`. The hashes a reviewer needs are the ones
   in `narrow_diff.stdout.txt` and the `CARRIED` table in `ACCEPTANCE.md`, not any earlier pair.

## Command evidence

`mandated_sequence.json` is the record; `run_mandated_sequence.py` is the recorder; the seven
`0N_*.stdout.txt` files are the full output of each recorded command, written as each one finishes.
(A `mandated_sequence.stdout.txt` written by redirecting the recorder's console holds the transcript of
the interrupted round-5 run — steps 00–04 complete, then step 05's banner and no more. It is not the
record this table is read from, but it is where the relink is visible; see below.) Every entry carries
the real `cwd`, the real `argv`, the exit code, the wall time and the complete stdout.

| # | Command | cwd | Exit | Result |
|---|---|---|---|---|
| 00 | `ninja -C build/px4_sitl_test functional-Phase5ReleaseOrdering` | `PX4-Autopilot/` | 0 | four edges — `FixedWingModeManager.cpp.o`, `Phase5ReleaseOrderingTest.cpp.o`, the module archive and the fixture (2.5 s) |
| 00b | `ninja -C build/px4_sitl_test functional-Phase5CommanderDisarm` | `PX4-Autopilot/` | 0 | `ninja: no work to do` — **new this round**: the plan names the Commander functional target first, and the round's last write to the tree was round 3's own restore build, which relinked this fixture from the restored sources (0.5 s) |
| 01 | `python3 test/phase5_commander_disarm_test.py` | `PX4-Autopilot/` | 0 | `Ran 23 tests`, OK (1.6 s) |
| 02 | `python3 test/phase5_rollout_snapshot_test.py` | `PX4-Autopilot/` | 0 | `Ran 19 tests`, OK (1.0 s) |
| 03 | `make px4_sitl_default` | `PX4-Autopilot/` | 0 | compile only, no simulator; `[1/13]`–`[13/13]`, with `FixedWingModeManager.cpp.o` and `Commander.cpp.o` recompiled at the top — **what a restored source looks like to `make`** — then `libmodules__commander.a`, `libmodules__mavlink.a` and `bin/px4` (6.4 s) |
| 04 | `python3 tests/test_g001_phase5_verifier_gate.py` | repository root | 0 | `Ran 118 tests`, OK (9.5 s) |
| 05 | `python3 scripts/verify_phase5.py --evidence-dir outputs/phase5_commander_stop_verification` | repository root | 0 | **24 modules, 521 tests**, zero failures, zero skips; `aggregate_acceptance.accepted` true, `reasons: []` (471.8 s) |
| 06 | `python3 test/phase5_release_ordering_test.py` | `PX4-Autopilot/` | 0 | `Ran 4 tests`, OK — all six release-ordering scenarios, one process each, every log written by this run (5.3 s) |

**The table is the ninth round's run, and it is the only one this round made.** The round is
plan-driven rather than finding-driven (see `ACCEPTANCE.md`), and the order it was executed in is the
order the table shows: the wording correction, the new scenario and the list sync first; then round 3's
mutation record re-run in full, because the mandated edit moved the hash that record's third mutation
names; then this round's four mutations; then the step-5 harness rebuild; and the sequence last, so that
every entry postdates every write to a file the patch carries. That is why step 00b — the new step, the
Commander functional target the plan names first — finds no work: round 3's own restore build relinked
that fixture from the restored sources before the sequence started, and the recorder then re-verified
`fixtures_newer_than_their_sources` for both fixtures rather than resting on the absence of work.

**The counts are the same as the eighth round's, and the table says why rather than implying growth.**
24 modules and 521 tests: the new coverage is a *scenario* inside an existing fixture, so it moves the
scenario count (17 → 18) and the integration driver's fixed list, not the number of test methods the
verifier discovers. Step 03 recompiling `FixedWingModeManager.cpp.o` and `Commander.cpp.o` from the
restored sources is the same evidence the later runs of earlier rounds carried: what a restored source
looks like to `make`.

`problems: []`. No SITL, no hardware, no deployment: step 03 builds `bin/px4` and nothing launches it.
The recorder's freshness check (`fixtures_newer_than_their_sources`, true for both, with
`functional-Phase5CommanderDisarm` at mtime 1791714521.35 against a newest source of 1791714519.52) is
what attests that the binaries this run executed are builds of the revision this record describes; the
absence of work in steps 00 and 00b is not the evidence and was never meant to be. A reviewer should
treat any `0N_*.stdout.txt` here as this run's, never an earlier one's. What makes the binaries
attributable to these sources is the freshness check in the recorder and the wrapper's own
source-vs-binary test, not the absence of work. The three G001 baseline waivers appear in **this** run's
step 05 output rather than in a remembered one — `px4_phase3_ground_alignment_state` at
`raw_exit_code: 1` with the three `waived_failure_ids` and each one's `classification_reasons`, which are
the approved addendum's three items by number — and `waived_failures_still_visible` is non-empty, so the
waiver is visible in the record instead of hidden by it. All **eighteen** per-scenario logs were written
by this run, the new scenario's among them.

**Where the logs in this package come from is a mechanism, not a claim.** Both suites that write raw
per-scenario logs default to a fresh temporary directory, so the recorder sets the destination for each
by environment variable inside the recorded command: step 06 gets
`PHASE5_RELEASE_ORDERING_EVIDENCE_DIR=release_ordering_scenarios/`, and step 05 — whose verifier runs
the integration suite as one of its discovered modules — gets
`PHASE5_COMMANDER_INTEGRATION_EVIDENCE_DIR=scenario_logs/`. The recorder then reads both directories
back and requires every log in them to have been written *after the run started*, so a log surviving
from an earlier run, or from a binary that predates the sources, fails the sequence instead of being
reported as this run's evidence. That check exists because the delivery once shipped logs from a stale
binary (residual limit 11); before it, "these logs are the run's" rested on a path quoted out of
captured stdout.

The recorder does not accept an exit code as sufficient: it parses the test count back out of each
suite's output and treats a suite that ran nothing as a failure, and it requires the verifier's own
output to name all five suites it is required to discover, because a verifier that skips a suite and
one that passes it both exit 0. Step 06 adds a second reading of step 05's subject: the wrapper writes one log per
scenario into `release_ordering_scenarios/`, and the recorder requires all four to show
`ran: true, passed: true`, so a wrapper that exits 0 having skipped a scenario fails the sequence.
If the reviewer wants to re-run anything, `run_mandated_sequence.py` is the entry point and rewrites
`mandated_sequence.json` in place.

What follows is the history of earlier rounds' runs, kept because the ninth round's order only makes
sense against it and because each re-run happened for a reason a reader can check. The current
sequence's own notes are above; these are the earlier rounds'.

**This table was re-run in the fourth rework round, and the reason is itself evidence.** The entries
recorded after round 3 were produced at 16:15, before the round's own R1 edit landed at ~17:07 — steps
00–04 had been re-run afterwards and 05 and 06 had not, so the first entry claiming
the verifier had accepted was a record of the previous revision. Running the gate on the
revision it claimed to describe is what exposed a real defect: the differential suite's pre-change
build could not compile the navigator-binding driver, because the R1 test named two private members
(`_phase5_mission_finished_us`, `_phase5_loiter_since_us`) that the preserved pre-change header does
not have, and a build that does not compile fails the suite rather than reporting a divergence. The
driver now observes the same decision through what it decides — the session is still armed, with no
exit reason and its own identity — and reads no private member that both trees do not have. The suite
is green on the fixed revision (35 tests), it declares the one new divergence the R1 check introduces,
and the failure text it produced before the fix is quoted in `ACCEPTANCE.md`. A record that outlives
its sources is the same species as the stale-binary gate in "Where this delivery is weak" (item 11),
and it is written down here for the same reason: the sequence was believed and it was wrong.

**The table above is the run that completes against the delivered revision, and it is the one that
describes it.** The history matters, because each re-run happened for a reason a reader can check. The
entries recorded
after round 3 were produced at 16:15, before the round's own R1 edit landed at ~17:07.
The sequence was run again at 17:41–17:49, after the R1 correction's keep direction was found still
wrong — a completion outlived the loiter it answered — which edited `FixedWingModeManager.cpp` a
second time (the clearing moved into the pinned loiter branch, the explanation above it) and forced the
pinned session-record suite to be extended. That run is the one that did the `[4/4]` relink, and
`phase5_17_phase5_session_record_snapshot_test` appears in its verifier's green set at 16 tests — the
suite the intermediate revision had broken. The next run followed a defect in the recorder itself:
`FIXTURE_SOURCES` omitted `runway_takeoff/Phase5DisarmHandshake.h` from the Commander fixture's source
list, so the freshness check was made of an incomplete set and would have passed a binary left stale by
a handshake-header-only change. **The run before the current one followed the fifth review's R1, which
moved the assignment inside the branch the session-record suite pins:** `FixedWingModeManager.cpp` was
edited again (one assignment, its comments, and the `.hpp` comment on the member), the snapshot suite's
pin had to be extended to the new form, the harness gained a ninth mission-completion case, and the
differential declaration gained a fifth name. That run did the relink and finished steps 00–04, then
was interrupted during step 05 — it left behind the verifier's own `run_incomplete` marker, naming a
start of 02:12:01Z — and its console transcript is `mandated_sequence.stdout.txt`. The round-5 run after
it also did the relink, and its step 00 found the graph satisfied at 19:11:44. **The current run is round
7's third, and its step 00 found the graph satisfied because the *round* satisfied it rather than the run
before it** — the round rebuilt `functional-Phase5CommanderDisarm` by hand after the R1
correction to the acceptance header dirtied it, and rebuilt both fixtures again after the mutation re-runs
had rewritten their sources, which is visible here as step 03 recompiling this round's own four production
objects in the other build tree. Where
round 6 found its gap by inspecting `ninja -n`, this round found it the way the check is meant to work:
the sequence itself stopped the run and named the binary, on its first attempt. The recorder's freshness check is what attests that the fixtures
this run executed are builds of the revision this record describes, not the absence of work in its step
00. A reader comparing
this table with an earlier copy will find the same seven steps and the same cwd/argv, which is the
point: what changed is the revision they were run against, and the revision is identified by the hashes
rather than by the counts.

## Acceptance mapping

Criteria A–F as the plan states them, mapped to the evidence that decides each. Full argument in
`ACCEPTANCE.md`; this is the index.

| Criterion | Decided by | Where |
|---|---|---|
| **A** geometry validation installs the handshake before native takeoff; a rejected release leaves the ordinary preflight behaviour intact | 7 named refusal paths and `an_unaccepted_flight_takes_the_stock_path` in the harness; the boundary's half in the differential suite's declared divergence (9 named checks, pre-change build must fail exactly those) | criterion 1 |
| **B** `landed=true` before Arm and through a long Phase 3 alignment, `COM_DISARM_LAND` ordering, `COM_DISARM_PRFLT`, mission completion before and after takeoff | 18 executed scenarios in the real module, one process each; `the_preflight_window_ends_a_flight_that_sits_armed_on_the_ground` + `a_proven_alignment_holds_the_preflight_window_and_lets_it_run_down`; `mission_completion_does_not_end_a_live_rollout`; and after the third review's R3 the `AUTO_MISSION` path itself, executed at the manager's `Run()` by `scenario_manager_mission_completion` (nine cases; five of its checks are the differential suite's second declared divergence) — the fourth review's R1 replaced the state-gated latch with a pair of stamps and added the cases that drive both scheduling orders and the boundary at which the two stamps are equal; the fifth review's R1 then moved one of those stamps off the cycle's position sample, which is the intra-cycle schedule the pair had been compared on | criterion 2 |
| **C** speed < 0.3 m/s for ≥ 3 s, with threshold, staleness, `landed=false` and session changes resetting the dwell | `the_stop_dwell_is_measured_against_a_sample_that_is_still_current` and the group's nine declared checks in the delivered suite — the ninth, `a_clock_that_steps_back_without_moving_the_sample_still_restarts_it`, is this round's addition to it; bound `kSpeedSampleMaxAgeUs = 500'000`; compile-level red against the baseline header | criterion 3 |
| **D** invalid stop evidence alarms and cannot cause timer-only disarm | `a_lost_status_never_becomes_a_timer_disarm` (1000 s of silence); two executed hold scenarios; Commander's own WARN line in the recorded logs, and its *absence* where the rollout is accountable but deferring; after the third review's R1 the hold no longer depends on the publisher's `defer_disarm` at all, and a withdrawal without a stop is itself alarmed (`a_status_that_withdraws_the_deferral_without_a_stop_is_held_and_alarmed`) | criterion 4 |
| **E** suppression clears on disarm, abort, rearm, reboot, and a verified exit from Phase 5; manual/kill/emergency remain available | `a_disarm_clears_the_session`, `a_rearm_clears_the_session`, `leaving_phase5_clears_the_session`, bounded by `an_unaccountable_status_never_clears_the_session` and `a_persistent_mismatch_holds_and_alarms_without_ending_the_session`; reboot ends the session by the record not surviving, with no `CLEAR_REBOOT` branch and five checks pinning its absence; kill switch and commanded disarm **executed** through an active hold; `landing_disarm_calls == 2` on the source side. **The fourth review's R2 and R3 both landed here and narrowed this criterion**: the boot-nonce route is deleted, and a message can end a session only if it names this flight. **The ninth round records the clause as amended rather than as originally approved** — the approved sentence listed a *definite session mismatch*, the delivered policy holds and alarms on that status instead, and `operator_decision:baa4bced-5459-4ed5-979f-d50277933a7f` (option `amend_criterion_local_lifecycle`) amends the reading; the original sentence is not claimed to be satisfied literally, and no bare-mismatch clear path was added | criterion 5 |
| **F** the new suites are run and the verifier records cwd/argv/results | the table above, from `mandated_sequence.json` | criterion 6 |

## The second review's seven findings

The plan was rejected once, with seven bounded findings. Each is answered by a change in the
production code plus a check that fails when the change is reverted. The full argument is in
`ACCEPTANCE.md`; this is the index, and the mutation column names the executed evidence.

| # | Finding | What changed | Check that must notice | Mutation |
|---|---|---|---|---|
| R1 | a single status could end a held session | a session ends on Commander's lifecycle, or on a message whose condition has stood for `kSessionEndConfirmUs`; until then it holds and alarms | `a_single_mismatched_message_does_not_end_the_session`, `a_definite_session_mismatch_clears_the_session`, `leaving_phase5_clears_the_session` | 10 |
| R2 | the ACK was published before the decision it reports | the answer is computed *from the committed record*, after `evaluate`; an admissible request that did not commit is answered `REFUSAL_DEFERRED`, not accepted | `commander_commits_the_session_before_it_answers_the_request`, `a_rearm_while_the_boundary_asks_still_reports_the_clear`, `the_session_the_rearm_opened_is_admitted_on_the_next_cycle` | 11 |
| R3 | the approval was not bound to the release it named | `approval_bound` requires both `transaction_id` and `armed_generation` to be non-zero and equal to the installed record's | `an_approval_for_another_release_or_arm_cycle_does_not_authorize`; `an_approval_bound_to_another_release_does_not_disarm` | 4 |
| R4 | the stop was not re-validated where it was acted on | `still_stopped = stop_evidence_valid && approval_bound`, and the disarm branch re-reads armed, landed, session and that stop | `the_stop_is_revalidated_from_the_sample_the_approval_rests_on`; `an_approval_resting_on_a_stale_sample_does_not_disarm` | 5 |
| R5 | the binding came from the request it judged, and geometry carried receipt time for source time | the binding is the held record's identity, or the independently-read geometry's; both geometry stamps are carried and both are checked | `a_request_resting_on_geometry_the_publisher_did_not_stamp_is_refused`, `a_request_written_before_the_arm_cycle_is_refused`; `test_the_binding_is_never_sourced_from_the_request_it_judges` | 12 (and 3) |
| R6 | the handshake was serviced only when an auto-disarm was configured | the acceptance update is hoisted above the parameter guard and runs every cycle; the parameters still decide the disarm | `the_release_is_answered_independently_of_the_auto_disarm_parameters`; `the_release_is_answered_with_both_auto_disarms_disabled` | 6 |
| R7 | freshness without progress, and a latch that outlived its flight | the proof requires the alignment's own sequence to have moved within `kPhase3ProgressMaxAgeUs`; the latch and watermark are cleared when the arm cycle changes | `a_stalled_alignment_restores_the_ordinary_window`; `a_republished_alignment_frame_does_not_hold_the_preflight_window`; `a_new_alignment_is_proven_again_after_a_new_arm_cycle`; `test_the_phase3_activity_proof_is_bounded_and_local` | 7, 8 (and 9) |

**One thing R7 asked for that is not delivered, stated rather than deferred.** The proof is a bound
on *staleness*, not a proof of progress: a publisher that fabricates a new sequence every two seconds
would still hold the preflight window. Nothing on `ground_alignment_status` distinguishes that from a
real alignment without changing the Phase 3 source block this goal may not touch, so it is a residual
limit (below) and not an indefinite deferral — the bounded proof is implemented and its bound is
named.

## The third review's four findings

A second independent review rejected the delivery again. **Its findings are labelled R1–R4 in the
rework envelope and are unrelated to the R1–R7 above** — the labels collide; `ACCEPTANCE.md` says so
in the same words. Each finding named a place where the delivery's own tests agreed with the wrong
code, which is why every fix is paired with a check that fails when the fix is reverted.

| # | Finding | What changed | Check that must notice | Mutation |
|---|---|---|---|---|
| R1 (blocker) | a fresh, in-protocol, identity-matched status carrying `defer_disarm = false`, `disarm_ready = false` ended the hold and returned alarm `false`, so the stock landing timer ran under an accepted session | the hold is now the default inside an accepted post-takeoff session and only an approval lifts it (`blocked = post_takeoff && !approved`); the same status is read as the contradiction it is, through `handed_back_without_a_stop`, and alarms. **Its other half — a mismatched status ending the session after the confirmation window — was rejected by the fourth review's R3 and is deleted; see below** | `a_status_that_withdraws_the_deferral_without_a_stop_is_held_and_alarmed`; `a_withdrawn_deferral_on_an_unmeasurable_stop_is_held_and_alarmed` | 13 |
| R2 (major) | `time_regressed` was compared only against the dwell's *start*, so 1 s → 4 s → 3.5 s kept 2.5 s of credit for time not spent on the ground | `Phase5Rollout::State` carries `dwell_last_us` and the regression is measured against the last cycle as well as the start | `a_clock_that_steps_back_inside_the_dwell_restarts_it` (with the underflow half required to stay green) | 14 |
| R3 (blocker) | a normal mission completion commands `AUTO_LOITER`, which the chain test read as an exit, so every nominal flight dropped the protection exactly as the landing rollout began | `AUTO_LOITER` is admitted when, and only when, it is the mission's own ending. As this round left it: a `_phase5_mission_finished` latch set by `mission_result` seen armed and in `AUTO_MISSION`, cleared by disarm, read as `mission_finished_into_loiter`. **The state-gated latch was replaced by the fourth review's R1 with a pair of compared stamps** — the property is unchanged, the mechanism is not | `manager_mission_completion_keeps_the_session`; `manager_mission_completion_records_no_exit_reason`; `manager_mission_completion_survives_the_landing_transition`; the operator-exit and failure cases that must still close | none — see below |
| R4 (blocker) | both release gates were conditioned on `_landed`, so a land detector reporting airborne while the wheels were down reached `_runway_takeoff.init()` with no release from Commander | `_landed` is gone from both gates, and the comment above the first states why it must not return; the geometry gate that still carries it is pre-existing and no longer a way past the handshake | all four scenarios of `Phase5ReleaseOrderingTest.cpp`, which starts both real modules | 15, 16 |

**R3 has no mutation, and this package says so rather than implying coverage.** Its fix is the
*removal* of a dependence, the Commander-side harness constructs `Acceptance::Local` itself, and the
release-ordering fixture cannot enter `AUTO_MISSION` without a mode executor flying a mission — so
there is no production line whose deletion a check in this package could watch. What covers it is the
executed `scenario_manager_mission_completion` (eight cases at the manager's own `Run()`), its three
named checks, and the differential suite's second declared divergence, which requires the pre-change
build to fail exactly those three plus the R1 ordering check on top of the nine the missing handshake
costs it — four on top of nine, thirteen in all. The fourth
review's R1 found a scheduling order this round's mechanism could not survive, and that finding *is*
mutable — mutation 17 reddens the ordering check and mutation 18 the boundary check, each leaving the
other two of the three green.

## The fourth review's four findings

A third independent review rejected the delivery again. **Its findings are labelled R1–R4 in the
rework envelope and are unrelated to the R1–R4 above and to the R1–R7 of the second review** — the
labels collide for the third time, and `ACCEPTANCE.md` says so in the same words. Every fix is again
paired with a check that fails when the fix is reverted.

| # | Finding | What changed | Check that must notice | Mutation |
|---|---|---|---|---|
| R1 (blocker) | the completion latch was set only when the completion was read *while in `AUTO_MISSION`*, so the schedule where Commander's `AUTO_LOITER` is read before the manager sees the ending lost it — the session closed at the end of every nominal mission | the latch is the completion's own `mission_result.timestamp`, compared against the edge into loiter; the stamps are ordered by the flight, not by the reader. **Its second half was found by adversarial re-execution of this fix and is closed in the same round: the completion stamp was cleared on disarm and nowhere else, so it outlived the loiter it answered and a *later* loiter in the same armed flight was read as the mission's own — the same mis-association from the keep direction, where the session stops closing at all. The stamp is now cleared when its loiter ends** | `manager_mission_a_completion_read_on_the_transition_cycle_is_still_this_missions` (the ordering the state gate lost), `manager_mission_a_completion_stamped_at_the_transition_is_not_answered_by_it` (the comparison's own boundary — the ending stamped *at* the entry, where the strict `<` decides), with `manager_mission_a_completion_observed_outside_the_mission_is_not_one` the operator's loiter, which the check above closes on its own cycle before the comparison is consulted; and `manager_mission_a_second_loiter_is_not_answered_by_the_first_completion` for the keep direction | 17, 18, 23 |
| R2 (blocker) | an unvalidated boot nonce off the landing-geometry topic was taken as local reboot evidence and cleared a live session | the branch and its input are deleted, not narrowed: `evaluate()` no longer receives a boot nonce, `CLEAR_REBOOT` is retained on the surfaces and produced by nothing, and the reboot is handled where it is observable — a restarted process has no session to clear | `a_foreign_boot_never_ends_a_live_session`, with `an_invalid_geometry_verdict_never_ends_a_live_session` and `a_stale_geometry_verdict_never_ends_a_live_session` covering the invalid and transient cases the finding named | 19 |
| R3 (blocker) | a persistently mismatched — including all-zero-identity — status could clear the local session after one second, with no local confirmation that *this* flight's session had ended, releasing the landing auto-disarm to the ordinary timer | identity is required for the message-driven end (`status_identifies_us` **and** `!status.stop_evidence_alarm`); the `CLEAR_SESSION_MISMATCH` route is retired rather than re-timed; a status this side cannot account for holds and alarms indefinitely | `a_persistent_mismatch_holds_and_alarms_without_ending_the_session`, `a_zero_identity_status_never_ends_a_live_session`, with `a_single_mismatched_message_does_not_end_the_session` required to stay green | 20 |
| R4 (major) | the repeat path treated a different transaction as a duplicate and overwrote the installed binding, and no rule rejected an out-of-order transaction | the binding moves only forward and only on the requester's own counter: equal id is the ordinary re-ask, a later coherent attempt is adopted, everything else is refused explicitly as `REFUSAL_TRANSACTION_ORDER` | `an_earlier_attempt_never_replaces_the_installed_release` + the real-`Commander` scenario of the same name; `a_transaction_that_does_not_derive_from_its_attempt_is_refused` + its scenario; `a_later_attempt_is_adopted` required to stay green | 21, 22 |

**One defect in the verification fixture was found in this round and fixed, and it is disclosed because
it changes how the mandated evidence is produced.** `a_new_alignment_is_proven_again_after_a_new_arm_cycle`
failed once under load and passed three times standalone, with the disarm *reason* read as
`COMMAND_INTERNAL` instead of `LANDING`. The cause is a race inside the fixture, not in production:
Commander publishes `actuator_armed` (`Commander.cpp:2031`) and then `vehicle_status` (`:2039`) inside
the disarming cycle, and the fixture sampled the reason off the status once, immediately after it saw
the arm flag move. All thirteen reason assertions now wait on the status topic for the exact reason
(`Aircraft::waitForDisarmReason`), which is a **stronger** claim than sampling it. No production code
was touched and no claim in this package was weakened. Separately, the integration suite's declared
scenario list grew from fourteen to seventeen, and the suite fails if it drifts from the binary.

## The fifth review's finding

A fourth independent review returned **one** finding, and it is a blocker. **It is labelled R1 in the
rework envelope and is unrelated to the R1 of the second, third and fourth reviews** — the label has now
collided four times, and `ACCEPTANCE.md` says so in the same words.

| # | Finding | What changed | Check that must notice | Mutation |
|---|---|---|---|---|
| R1 (blocker) | `FixedWingModeManager.cpp:4045`, `:4088`: the mission completion was ordered against `mission_result.timestamp`, but the loiter entry was stamped from the cycle's position sample — the estimator's `_local_pos.timestamp`, published *before* the navigator's completion inside one iteration. A fixture on the unmodified module showed a nominal completion at a 5 ms sample lag being read as `CHAIN_EXIT`, the session entering `Invalid`, and the Commander protection becoming clearable with timer-only disarm restored | the entry is stamped from the `vehicle_status` that carried the transition (`:4061`), so the pair compared is the flight's own two publications — the navigator's result and Commander's answer to it — and their order is causal rather than incidental. The comparison, the latch's set site and the episode scoping are unchanged | `manager_mission_a_completion_older_than_the_cycle_sample_is_still_this_missions` (the finding's own schedule, executed through the module), with the ten other cases in the scenario required to stay green — the four contrasts the finding named among them | 24 |

**The finding was not new to this package, and that is the part worth a reviewer's attention.** Residual
item 4 of the fourth round names this exact window — a completion stamped between a position sample's
own time and the loiter observation, judged "not answered by this loiter" — and dismissed it as bounded
and "not proven zero". The bound was wrong: it assumed Commander answers the completion a cycle
*earlier* than the manager reads the loiter, and in the nominal case Commander answers on the *same*
cycle, having read the very completion the manager is about to read. So the review reproduced a defect
this delivery had already recorded rather than one it had missed, and the honest statement of the
consequence is that a residual resting on how long something *usually* takes is not a bound. Item 4 is
rewritten rather than deleted, in both this file and `ACCEPTANCE.md`.

**Three things were added so the correction is not just a re-pinned string.** The executed regression
(the harness's ninth mission-completion case, red on the unfixed source at exactly the reported
`state=3 reason=5` and green after); the differential declaration moved from four to five names, with
the suite's count assertion now requiring the pre-change build to fail exactly fourteen; and the
snapshot suite — whose pin on the branch contains the moved assignment and therefore *had* to change
again — asserts not only the new right-hand side but that the assignment has exactly one legal one and
that the pre-correction form is absent. The pin's mutation is the probe's twenty-third (all 23 caught);
the behaviour's mutation is 24. Both are needed and `ACCEPTANCE.md` says why: a pin caught only by
itself is a tautology, and behaviour caught only in a scratch tree leaves the delivered suite free to be
weakened.

## The sixth review's finding

A fifth independent review returned **one** finding, and it is a major one. **It is labelled R1 in the
rework envelope and is unrelated to the R1 of the second, third, fourth and fifth reviews** — the label
has now collided five times, and `ACCEPTANCE.md` says so in the same words.

| # | Finding | What changed | Check that must notice | Mutation |
|---|---|---|---|---|
| R1 (major) | `Phase5Rollout.cpp:1227–1252` checked the *current* sample's freshness and the clock, but never the **continuity** of the stop evidence. Against the production helper, a valid settled zero-speed sample at t = 1 s followed by no evaluation, then a valid settled sample at t = 5 s, produced `disarm_ready=1`, `dwell=4000000 us`, `alarm=0` — the first sample had expired past the 500,000 µs bound inside the gap, so one fresh sample on the far side cannot prove a continuous stop, yet Commander was free to consume the readiness and unlock automatically | `State` gains `dwell_sample_us`, the stamp of the last sample the running dwell consumed; the dwell is charged only for a stretch in which each sample's own coverage interval — its stamp up to `kSpeedSampleMaxAgeUs` past it — meets the next one's, and a break restarts the interval at `now_us` with elapsed zero rather than pausing it. The boundary is the *sample's*, the addition is on the recorded side (an unsigned wrap cannot manufacture a hole), and the comparison is inclusive to match `speedSampleFresh` | `a_paused_schedule_is_not_settled_time` and `the_bound_runs_again_from_the_resumption` (the finding's schedule and the cost of the pause), `the_arbiter_offers_the_consumer_no_disarm_across_the_gap`, `a_cadence_slower_than_the_bound_approves_nothing`, and — on the consumer's side — `a_readiness_the_evidence_does_not_cover_never_reaches_the_disarm`, which drives the **production arbiter** into the **production `Phase5DisarmAcceptance::evaluate`** and requires the premature readiness not to authorize a disarm | 25 |

**The finding is right, and the shape of it is that freshness and the clock are both about instants.**
The dwell is a claim about an *interval* — three seconds of continuously settled speed — and it was being
measured as the distance between two points with nothing requiring the interval to have been observed.
The hole appears whenever the arbiter's own cycle stops, which is what a scheduling pause, a blocked
task, or a publisher that went quiet and came back all look like from the inside, and the sample that
ends the hole is as fresh as any other. The number that comes out is `disarm_ready`, the only signal
between this arbiter and an automatic landing disarm.

**The regression is deliberately split across the two executables, because the consumer cannot make this
check on its own.** Commander sees a fresh stamp and a bool; the interval the dwell claims is not
re-derivable from either, which is why the fix is producer-side. But the finding's last clause asks that
Commander not *consume* the premature readiness, and the honest way to check that is not to hand the
acceptance policy a hand-written status — so `phase5_commander_disarm_harness.cpp` now compiles the
production `Phase5Rollout.cpp` and drives the real arbiter, feeding its verdict to the real acceptance
policy inside the same `Commander` fixture every other check uses. The check fails from either direction:
if the arbiter sets `disarm_ready` across the gap, or if the acceptance policy starts approving a
readiness this stale. Compiling the producer in also changed the harness's declared include set, which is
an exact-set pin, so that had to be declared rather than merely done.

**The mutation removes the rule and requires exactly five checks to notice** — the four rollout checks
plus the Commander check — with everything else green, including the ordinary approval and the
stale-sample, speed-rise, session-change, airborne and clock-regression restarts. The restore is
SHA-256-verified in a `finally` from the pre-mutation hash (`Phase5Rollout.cpp` back to `0bfd1ec1…`, the
sixth round's delivered revision; the seventh round re-ran this mutation against its own revision, back to
`deaf1477…`, with the anchor retargeted because round 7 refined the statement the mutation removes the
coverage bound from — same five checks false, same green set, so the ordering rule does not mask the
coverage rule) and both suites are re-run from the restored source afterwards.

**Two things this round deliberately did not do, and one it did not claim.** It did not widen
`stop_evidence_alarm` to continuity breaks — the alarm is the loss-of-*measurement* channel, and a
restart is a delay in a measurement that is still arriving, so folding it in would cost criterion 6 its
precision; the checks that pin that separation are named in `ACCEPTANCE.md`. It did not add a `Verdict`
field to carry the chain state out, because whole-tree differential compiles one harness against both
headers and a new verdict field would move the pinned `Verdict` declaration set. And it does **not** claim
that the rule covers the "publisher interrupted, then recovered" case by *this* mechanism: those two
checks were written as must-fail in the probe and moved to must-stay-green when the probe measured that
they stay green with the rule removed, because a publisher that goes quiet while the arbiter keeps
cycling is caught by **freshness** — the frozen stamp ages out within half a second. The rule's teeth are
on the hole freshness structurally cannot see: a current sample on each side of it. Both routes cover the
review's scenario; they are different mechanisms, and the probe's own docstring says so rather than
letting the record imply otherwise.

**The price of the rule is stated rather than engineered away.** An arbiter evaluating more slowly than
`kSpeedSampleMaxAgeUs` can never prove an interval and therefore never approves: 500 ms holds (inclusive),
500001 µs never does, and `a_cadence_slower_than_the_bound_approves_nothing` is the check that says so.
This is also why the harness's pre-existing dwell scenarios had to be **re-cadenced** this round — they
advanced a whole second between evaluations, and a whole second between evaluations *is* a stopped
schedule, so they were passing by asserting the defect. `Rig::run`/`Rig::pause` were added so each
scenario advances at the arbiter's cycle and writes its pause where it means it.

## The seventh review's two findings

A seventh independent review returned **two** findings, both major. **R1 and R2 here are the seventh
round's and are unrelated to the same labels in earlier rounds** — R1 has now collided seven times and R2
six; `ACCEPTANCE.md` says so in the same words.

| # | Finding | What changed | Check that must notice | Mutation |
|---|---|---|---|---|
| R1 (major) | `Phase5DisarmAcceptance.h:573` — with a status that is still **fresh**, `defer_disarm = true` and `disarm_ready = false`, an **expired speed sample** raised no Commander alarm. Against the production helper: `suppress = 1`, `alarm = 0`. The Commander must check speed-evidence validity independently and fold it into both the alarm and the evidence-fault state, and a valid-but-not-yet-stopped speed must not be misreported | The stop evidence is re-read rather than taken from the publisher's summary: `stop_evidence_readable` is `speed_valid && ground_speed_m_s >= 0.f && speedSampleFresh(...)`, `stop_evidence_unreadable` is that negated **on the ground**, and a single `evidence_fault` expression — three old disjuncts plus this one — drives `verdict.alarm` *and* the `STATE_EVIDENCE_FAULT` transition, so the state and the alarm cannot come apart. Readability is deliberately **not** the threshold: a readable speed above 0.3 m/s stays a plain hold, and `status.landed` (not `local.landed`) gates it so the air is not faulted | `a_deferral_over_an_expired_sample_holds_the_disarm_and_alarms` (the reviewed status exactly), `every_way_a_stop_sample_can_be_unreadable_is_held_and_alarmed` (no stamp / future stamp / `speed_valid=false` with NaN / valid with NaN / expired — all on a status whose release binding is *intact*, so the alarm can only be the new one), `a_current_sample_lifts_the_fault_without_approving_anything` (the fault is per-cycle, not latched), and the two false-positive guards `a_speed_still_above_the_bound_is_a_hold_and_not_a_fault` and `a_settled_sample_short_of_the_dwell_is_a_hold_and_not_a_fault` | 27 |
| R2 (major) | `Phase5Rollout.cpp:1253–1267` — the continuity check never refused a `speed_sample_us` that went **backwards**, so the dwell kept its start. Against the production helper, a sample stamp moving from 12900000 to 12800000 still returned `ready = 1`, `elapsed = 3000000`. A regressed stamp must zero the dwell while a **republished cached sample** keeps its normal handling | The ordering is its own test, gated on `state.dwell_active` and spelled `<` rather than `!=`: `sample_time_regressed` joins `chain_holds` as `!sample_time_regressed`, so a stamp below the one the dwell consumed restarts the interval at `now_us` with elapsed zero — a chain break, not a pause — while an equal stamp stays the ordinary republish. `Phase5Rollout.h`'s `dwell_sample_us` comment states the ordering requirement where an editor reads it | `a_sample_stamp_that_goes_backwards_restarts_the_dwell` and `the_bound_runs_again_after_a_stamp_that_went_backwards` (the finding's case and its cost), `a_regressed_stamp_is_refused_for_its_order_and_not_for_its_age` (the stamp is still *fresh* — the refusal is about order, not age), `a_republished_sample_keeps_the_dwell_it_already_holds` (the equal stamp must survive), and on the consumer's side `a_readiness_a_regressed_sample_cannot_carry_never_reaches_the_disarm`, which drives the **production arbiter** into the **production `Phase5DisarmAcceptance::evaluate`** | 26 |

**Both findings are right, and they are the same omission seen from the two ends of the handshake.** The
sixth round established that the dwell is a claim about an *interval* and gave the producer a rule about
which samples cover it. Both of this round's findings are about what that rule still took for granted:
that the samples arrive **in an order**, and that the interval is measured by someone whose measurement
**this side can actually read**. Neither is exotic — a publisher republishing a cached sample, a reader
seeing an older sample after a newer one, or a rollout deferring the decision while its speed estimator
has stopped are all ordinary — and in both cases the code was silent about the only input between the
arbiter and an automatic landing disarm.

**The producer's ordering rule is deliberately narrow, and the check that pins the narrowness is named.**
`<` and not `!=`, because an equal stamp is a sample that did not move; gated on `state.dwell_active`,
because a stamp behind a *recorded* stamp is only a complaint when there is one. `a_republished_sample_keeps_the_dwell_it_already_holds`
publishes one sample, reads it on ten consecutive cycles and requires the dwell to accumulate, then
resumes the estimator and requires the approval — so an `!=` spelling fails it, and mutation 26 confirms
that with the rule removed it is the *other* checks that go red and this one stays green. The finding's
numbers are the scenario's parameters: a 100,000 µs backwards step, and a dwell that had accumulated
exactly the 3 s bound. Delivered, the verdict is `disarm_ready = 0` with elapsed 0; with the rule removed
it is `disarm_ready = 1` with the elapsed it already held.

**The consumer's re-read is deliberately not the threshold, and the two guards that say so are the point
of the rule.** A readable sample above 0.3 m/s is a rollout being measured that has not stopped yet; an
alarm there would fire on every ordinary landing and mean nothing. `stop_evidence_valid` — what the
*approval* may rest on — is unchanged, because the finding asked for an independent validity check behind
the alarm, not for a change to the evidence the approval consumes. The fault term folds into the existing
`handed_back_without_a_stop` / `approval_refused` / unaccountable set through **one** expression used by
both the alarm and the state transition, which is what the header's own "the state follows the alarm"
invariant asks for. `status.landed`, not `local.landed`: a stop is something only a vehicle on the ground
can fail to have measured.

**One harness correction came with this round, and it is a correction rather than a relaxation.** Adding
R1 flipped exactly one pre-existing check, `a_foreign_boot_never_ends_a_live_session`. The cause was not
the rule: `runHeld()` re-stamped only `commander.status.timestamp`, not the `speed_sample_us` the status
carries, so from cycle 26 the status was a *cached* measurement with a fresh topic stamp — the very shape
the new rule faults — while the helper's own docstring promised "nothing here is measuring a freshness
bound by accident" and the check's own comment said "the status stays healthy here on purpose". The helper
now re-stamps the sample with the topic stamp, and the fault is stated by name where it is the subject
(`a_deferral_over_an_expired_sample_holds_the_disarm_and_alarms`). Three further checks in that block had
never asserted the state, so under the old helper their alarm and state were silently moving to the fault
after cycle 25 — coverage that existed by accident and was attributed to geometry. `ACCEPTANCE.md` records
the measurement in full.

**Counts and the mutation pair.** The rollout harness emits **122** checks (was 117) and the Commander
harness **87** (was 81); both captured from the harnesses' own `SUMMARY` lines in
`rollout_harness_summary.stdout.txt` and `commander_harness_summary.stdout.txt`. The five new rollout
checks are the claim group `the_stop_dwell_is_walked_through_the_samples_in_order`; the five new
Commander checks are `a_stop_this_side_cannot_read_holds_the_disarm_and_alarms`; the sixth,
`a_readiness_a_regressed_sample_cannot_carry_never_reaches_the_disarm`, is joined to
`only_a_matched_approval_reaches_the_landing_disarm` because it is R2's consumer end. Mutation 26 removes
the ordering rule and requires exactly four named checks to go red; mutation 27 removes the independent
re-read and requires exactly three. Each touch a different translation unit, so each failure list is a
statement about that rule alone, and both restore-verify by SHA-256 in a `finally` with both suites re-run
green afterwards. The two mutations double as the reproduction: the same red sets were observed directly
against the unfixed tree before the corrections were written, and the probes are the retained,
reproducible form of that measurement.



## The eighth review's two findings

An eighth independent review returned **two** findings, both major. **R1 and R2 here are the eighth
round's and are unrelated to the same labels in earlier rounds** — R1 has now collided eight times and R2
seven; `ACCEPTANCE.md` says so in the same words.

| # | Finding | What changed | Check that must notice | Mutation |
|---|---|---|---|---|
| R1 (major) | `FixedWingModeManager.cpp:3295–3301` — the boundary fixed `armed = true` and compared the **cached answer's** generation with itself; `:3324` installed an answer without checking Commander's current generation. If the mode manager never observed the disarm/rearm edge, a stale confirmation could still open the takeoff. Commander's current lifecycle must be bound as an independent fact, with executed release-boundary tests across a re-arm and across a missed edge | The `Flight` the release is judged against is read from Commander's own publication — `_vehicle_status.arming_state` and `_vehicle_status.armed_time` — and the binding is the **arm cycle**, checked at the install (`ack.armed_since_us != flight.armed_since_us`) and on every cycle the release is held (`flight.armed_since_us != installed_arm_since_us`), with an unstated cycle on either side lapsing rather than standing. The generation is deliberately **absent** from the hold: the only generation a boundary has is the one the answer echoed back, so holding against it compared the answer with itself | The hold path end to end in the cross-module fixture: `a_confirmation_from_a_cycle_the_boundary_never_saw_never_starts_the_roll` (the missed edge — disarm and re-arm both between two of the module's position-driven cycles) and `a_confirmation_that_outlives_its_arm_cycle_never_starts_the_roll` (a disarm inside one armed life, every *name* on the topic intact). The install path in the Commander harness: `an_acceptance_from_an_earlier_arm_cycle_does_not_release`, `an_acceptance_without_an_arm_cycle_does_not_release`, `an_acceptance_without_an_armed_generation_does_not_release` and `a_held_installation_lapses_when_the_arm_cycle_is_not_stated`, against the positive control `a_valid_current_request_from_the_armed_flight_is_admitted` | 29 (the hold), 30 (the install), 31 (the caller) |
| R2 (major) | `Phase5DisarmAcceptance.h:472` — the session's exit was handled **only** when `have_taken_off = true`, so a session accepted at the boundary and never flown could not be cleared by an abort or an exit from Phase 5. Reproduced against the production helper: four seconds of same-identity, fresh, inactive status still left `accepted = true`, and the takeoff latch then set and kept suppressing. The session needs an explicit, verifiable, session-bound termination evidence, and the path must be tested: exit before takeoff, stay armed, then take off outside Phase 5 | The landing session's own record is read for an ending *at the boundary* as well as after takeoff: `session_ended_at_the_boundary` is the record naming this flight and reporting `Idle` or `Invalid`, and it clears with `CLEAR_SESSION_ENDED`. The takeoff test moved into the first branch's **body** rather than staying in the shared conjunction, so the pre-takeoff branch is reachable. `Armed` with a silent status still falls through and stays held, and `valid` still does not travel on the view | `a_session_that_ends_before_takeoff_is_not_still_accepted` (the finding's case), `a_takeoff_after_an_exit_before_takeoff_is_the_stock_path` (the path the finding asked to be tested), and the guards that keep the rule narrow: `a_silent_status_alone_does_not_end_a_session_before_takeoff`, `a_session_waiting_for_its_handoff_is_not_ended_by_a_silent_status`, `a_record_from_another_flight_does_not_end_a_session`. The wiring is pinned separately by `test_commander_reads_the_session_record_the_exit_is_decided_on` | 28, and 32 for the wiring |

**Both findings are right, and they are the two ends of one omission.** The handshake was bound to a
*moment* on both sides — a generation the boundary had itself copied out of the answer (R1), and a
takeoff latch that had not been set yet (R2) — while its subject is a *life*: one armed cycle, one
landing session. Neither case is exotic. A disarm inside one armed life ends the cycle the acceptance was
granted in and clears no topic field, so nothing in the exchange moves; and a Phase 3 alignment aborted
or left before takeoff is the ordinary way an accepted session closes without ever flying. In both, the
code kept holding, and what it held was the landing auto-disarm — on a flight, in R2's case, that Phase 5
never released and whose stop it does not supervise.

**R1's coverage is split between the two executed routes, and the split is stated rather than blurred.**
The hold is executed with **both real modules** against each other, which is the third review's R4
coverage and the strongest evidence here: the fixture stages the missed edge by disarming and re-arming
between two of the module's cycles — the one shape in which an arm-*generation* comparison against a
value the boundary cached itself would agree with itself — with the roll closed first, because the gate
is only reachable with it closed, and that staging asserted to have moved nothing but the roll. The
install is executed by the Commander harness, which plays Commander, so what that half proves is the
production policy's judgement on an answer, not that a real Commander ever publishes one from a cycle it
has left. `ACCEPTANCE.md` records both halves and says which is which.

**One of the finding's clauses was written, measured non-discriminating, and removed rather than kept as
a check with no teeth.** The clause is "若 mode manager 未观察到 disarm/rearm 边沿". The first attempt
staged it as a fixture-side statement of Commander's current lifecycle; the measurement said the check
could not distinguish that fact from the arm edge the answer already carried, and nothing in the harness
could make them disagree without inventing a Commander that answers against its own lifecycle. It was
removed instead of narrowed until it reddened, because a check that cannot fail reads as coverage. What
is delivered is the arm cycle — a fact the answer cannot manufacture — which is the property the removed
check was reaching for, expressed as a fact rather than as a race. The round also records the smaller
version of the same observation: `_phase5_release_identity` moving is a *different* route to a refusal,
because a missed edge moves no name at all.

**Two test-side corrections came with this round, and both are corrections rather than relaxations.**
Adding R1 flipped four pre-existing cross-module checks, and the cause was the fixture: its scenario
stated an armed vehicle and left `vehicle_status.armed_time` at zero, which no armed vehicle does, so the
boundary's own read of the cycle could not match the answer's and the roll never started. The fixture now
states the arm cycle and echoes it in both the played status and the played confirmation — it stages the
message a real vehicle sends. Excusing a zero arm cycle in the predicate was rejected, because an
unstated cycle is exactly what R1 is about. Separately, `test/phase5_session_record_snapshot_test.py`
pins which files may consume the record's fields, and Commander is now that record's second *production*
consumer; `ROUND8_RECORD_CONSUMERS` names it, and two assertions narrow what may happen behind the door —
the exact field list Commander copies, and the absence of the session-record topic header from the
acceptance policy, which reads a view. That file pins production text and has now had to move in four
rounds; each time the choice was to extend rather than to loosen. Item 1's disclosure applies to both
files: neither has a pre-change copy, so the assertions are what a reviewer reads.

**Counts and the mutation set.** The Commander harness emits **95** checks (was 87) and the rollout
harness **123** (was 122, moved by the one check the sweep added rather than by a finding — see below);
both re-captured from the
harnesses' own `SUMMARY` lines by calling each suite's own `build_and_run_harness()`, so the number is the
one the suite executes. The nine new checks are eight in the Commander harness and one in the rollout
harness. The eight new checks are five in
`the_session_clears_on_local_lifecycle_and_on_a_verified_exit_only`, two in
`an_acceptance_is_bound_to_one_transaction_one_flight_and_one_arm_cycle` and one in
`the_release_protocol_rejects_anything_it_cannot_account_for`, and the set is derived rather than
asserted: every one of those names is absent from every artifact written before this round, and the six
round-7 additions that are also absent from those artifacts are the six the seventh round's record names.
The round's five mutations are one per half of each finding — 28 for the pre-takeoff exit, 29 and 30 for
the hold and the install sides of the arm-cycle binding, 31 for the caller that hands the hold its flight,
and 32 for the wiring that feeds the exit — and each was noticed by the checks it names and by no others,
with both fixtures re-run green and every restore verified by SHA-256 in a `finally`. Two of them are
worth a reviewer's attention in particular: **29** reddens only the missed-edge scenario, because the
disarm scenario is caught by a different surviving line (`!flight.armed`), which is isolation rather than
an oversight; and **32** reddens only the wiring pin, because the policy half is unaffected by how
Commander reads the record — which is exactly why the pin exists.

## The ninth round: an approved plan, an amended criterion, and the wording it corrected

This round came from an approved plan — `plan-301e2351-50d6-4893-9ae7-d131fb524363-96b835a7`, under the
overlay for task `301e2351-50d6-4893-9ae7-d131fb524363` — with a requirement supplement: an operator
decision, `operator_decision:baa4bced-5459-4ed5-979f-d50277933a7f`, option
`amend_criterion_local_lifecycle`. **There are no findings to summarise here, and none are invented to
fill the slot.** Three things were asked for, and each is recorded rather than argued.

**One: the criterion's reading, recorded as amended.** The approved sentence listed a *definite session
mismatch* among the ways suppression clears. The delivered policy holds and alarms on that status
instead — the branch was retired in the third rework round and `Phase5DisarmAcceptance.h:146-166` says
why — so **the original sentence is not claimed to be satisfied literally**. The approved files are
retained unmodified, no bare-mismatch clear path exists, and the amendment releases no new behaviour.
Criterion E in the mapping above carries the pointer; `ACCEPTANCE.md`'s ninth-round section carries the
full clause.

**Two: one bounded wording correction.** The phrase *definite mismatch* in
`test/phase5_commander_disarm_harness.cpp`, in the comment above the scenario about an unaccountable
status naming another flight and in that scenario's assertion message. The comment and the message
changed; the behaviour, the scenario name and the check name did not, and mutation 33 shows the check's
teeth are unchanged. The file moved to `ac3fa8393af5…`, which forced round 3's record to be re-run in
full (see "Does the test suite have teeth?").

**Three: one new executed scenario.** `a_foreign_status_holds_the_session_and_a_verified_exit_restarts_the_dwell`
— the eighteenth — establishes the hold and asserts the vehicle stayed armed through several
`COM_DISARM_LAND` windows, injects a status naming *another flight* for twice that bound and requires the
vehicle still to be armed, then sends the same message naming *this* flight and requires (i) no disarm
inside the confirmation window plus half a dwell, (ii) a disarm, (iii) no disarm before the first exit
publication plus the confirmation window plus a whole configured dwell, and (iv) the ordinary landing
reason. The third assertion is the one with teeth: the hold keeps the landing dwell *off* rather than
pausing it, so a clear that inherited an expired dwell would satisfy the rest while being the failure
the hold exists to prevent. Its log is five lines and is quoted in `ACCEPTANCE.md`. Plan step 5's
coverage question is answered in the negative and executed: `Phase5Rollout`'s dwell resets are already
covered, the harness prints `SUMMARY checks=123 failures=0`, and
`step5_rollout_dwell_reset.stdout.txt` is that run, with its cwd, argv and exit code.

**A reviewer's first stop should be the residual wording this round did *not* fix.**
`test/phase5_commander_disarm_test.py:39-42` still names as a property of the suite that "a status that
is current, in protocol and names another flight is definite and clears" — a claim the delivered policy
denies and that the suite's own `a_persistent_mismatch_holds_and_alarms_without_ending_the_session`
contradicts, while the bullet above it states the hold correctly.
`test/phase5_commander_disarm_harness.cpp:2196` repeats the claim in an assertion message whose scenario
name and assertion are the amended reading, and `:1495-1498`, the comment above
`an_approval_from_another_flight_does_not_authorize`, states it as a positive property — "A current
foreign status is definite, so it ends the session rather than holding it". The plan bounded the edit to
one block, so they are reported here rather than changed: the correction was bounded, not complete.
The third site is worth naming separately because it is the one this round's own mutation pass could not
have found: the check below it asserts only what the two readings agree on.

## Does the test suite have teeth?

Thirty-six mutations, each reverted and hash-verified, each noticed by the check that claims to cover
it: twelve from `mutation_evidence.py` (logs `mutation_1_*` through `mutation_12_*`, and
`mutation_evidence.stdout.txt` for the run), four from `mutation_evidence_rework_round2.py` (logs
`mutation_13_*` through `mutation_16_*`, and `mutation_evidence_rework_round2.stdout.txt`), six
from `mutation_evidence_rework_round3.py` (logs `mutation_17_*` through `mutation_22_*`, and
`mutation_evidence_rework_round3.stdout.txt`), one from `mutation_evidence_rework_round4.py`
(`mutation_23_*`, and `mutation_evidence_rework_round4.stdout.txt`), one from
`mutation_evidence_rework_round5.py` (`mutation_24_*`, and
`mutation_evidence_rework_round5.stdout.txt`), one from
`mutation_evidence_rework_round6.py` (`mutation_25_*`, and
`mutation_evidence_rework_round6.stdout.txt`), two from
`mutation_evidence_rework_round7.py` (`mutation_26_*` and `mutation_27_*`, and
`mutation_evidence_rework_round7.stdout.txt`, one per finding), five from
`mutation_evidence_rework_round8.py` (`mutation_28_*` through `mutation_32_*`, and
`mutation_evidence_rework_round8.stdout.txt`: the pre-takeoff exit, the release boundary's hold and
install sides, the caller that hands the hold its flight, and the wiring that feeds the exit), and four
from `mutation_evidence_rework_round9.py` (`mutation_33_*` through `mutation_36_*`, and
`mutation_evidence_rework_round9.stdout.txt`: the identity requirement on the message ending, the hold's
grip on the landing window, the confirmation window, and the fixed scenario list) — one per decision each review
turned on, with the round-3 script holding the same named-check accounting as round 2 and additionally
requiring the checks each mutation declares to *stay* green, so a mutation that reddens everything is
not read as isolation. Rounds 4, 5, 6, 7 and 8 import round 3's helpers rather than copying them, so the restore, the
hash verification and the `did_not_run` guard that their mutations run under are literally the code
round 3's record was produced with; each is a separate file rather than an edit to an earlier round
because that round's stdout is what *its* revision produced, and rewriting it in place would leave no
way to tell which revision it was about. All five restore in a `finally` block and verify the restore by SHA-256 before
reporting anything; a mutation
that fails to compile is reported as a broken mutation and fails the run rather than being misread as
"the scenario did not notice" off the previous build's binary. Rounds 3 and 4 were re-run in full
against the delivered revision after the round-4 edit that moved a comment out of the pinned loiter
branch (weakness 18), and again in round 5 after the correction itself moved the assignment that branch
contains, because a record that names the pre-mutation SHA-256 of a file is a claim about *that* file.
**The ninth round re-ran round 3 for exactly that reason**: the mandated wording correction moved
`test/phase5_commander_disarm_harness.cpp` to `ac3fa8393af5…`, and round 3's third mutation edits that
file, so its record named a revision that no longer existed on disk. Round 3 was re-run in full against
the delivered tree, and `stale_mutation_records_probe.py` — the read-only probe that compares every hash
a record prints against the file on disk — reports 33 records naming a hash with **0 stale**.
**The seventh round found that the sentence which used to stand here was wrong about one file, and fixed
it by making the re-run happen rather than by rewording the claim**: it said "the hashes rounds 3, 4, 5
and 6 now report are the delivered files' own" and listed `FixedWingModeManager.cpp` as `556647d2…`, but
round 5's own correction had moved that file to `bcadd74d…` after the last re-run of rounds 3 and 4 — so
rounds 3 and 4 were reporting the revision *before* the one the sixth round delivered, and that sentence
was false as it stood. The seventh round changed `Phase5DisarmAcceptance.h`, `Commander.cpp`,
`test/phase5_commander_disarm_harness.cpp` and `Phase5Rollout.{h,cpp}`, which between them every file
rounds 3 to 6 mutate, so all four scripts were re-run against the delivered tree: rounds 3, 4, 5 and 6
report the delivered hashes now (`FixedWingModeManager.cpp` `bcadd74d…`, `Phase5DisarmAcceptance.h`
`5ed23366…`, `Commander.cpp` `a93de2cf…`, `Phase5DisarmHandshake.h` `7f0a9b27…`, `Phase5Rollout.cpp`
`deaf1477…`, `test/phase5_commander_disarm_harness.cpp` `ed5300d1…`). **The sentence that stood here
about the round-2 record was wrong, and the eighth round corrected it by making the re-run happen rather
than by rewording the claim.** It said the round-2 record "was not re-run, because it does not mutate the
arbiter" — but mutation 14 *is* the arbiter's dwell clock, its file is `Phase5Rollout.cpp`, and the
record's three `before:` hashes (`Phase5DisarmAcceptance.h` `a4ac1bc4…`, `FixedWingModeManager.cpp`
`7b145fef…`, `Phase5Rollout.cpp` `4c804ab9…`) had been two rounds behind the tree since round 6 moved the
arbiter and round 7 moved the mode manager. The eighth round found it by sweeping the artifacts rather
than by reasoning about them — every hash any record prints, compared against the file on disk, retained
as `stale_mutation_records_probe.py` and its output — and that sweep also caught the round-1 aggregate
`mutation_evidence.stdout.txt`, which prints `pristine` hashes for `Phase5DisarmAcceptance.h` and
`Commander.cpp` and named both two revisions back. Both records were re-run against the delivered tree
and both are green; every hash either of them prints is now the delivered file's. Two of their anchors
had also stopped matching and were retargeted the way round 7's mutation 25 was (round 2's mutation 16,
whose reset gained the arm-edge line this round; round 1's mutation 11, whose `evaluate` call gained the
session argument), and one mutation needed more than a retarget: re-run, round 2's mutation 14 came back
toothless, because round 6's chain rule restarts the interval first on the shape the check staged. The
round added the check that stages the shape only that clause decides, and `ACCEPTANCE.md`'s eighth-round
section gives the measurement. That re-run is not a formality for round 5: mutation 24's *anchor*
is the corrected line, so a round that moved the line and did not re-run would have left a mutation that
no longer applies — which the script reports as a problem rather than as a pass. Round 6's mutation has
the same property in the other direction, and **round 7 is the round that exercised it**: mutation 25's
anchor *is* the rule round 7 refined, so the anchor had to be retargeted to the delivered text — keeping
the mutation to "the coverage bound and nothing else" — before it could be re-run at all. The retarget and
its result (the same five checks false, the same green set, so the ordering rule does not mask the coverage
rule) are stated in `ACCEPTANCE.md`'s seventh-round section. **The eighth round moved four of those files
again** — `FixedWingModeManager.cpp`, `Phase5DisarmAcceptance.h`, `Commander.cpp` and
`Phase5DisarmHandshake.h` — so rounds 3, 4, 5 and 7 were re-run in full against the delivered tree, in
that order, each green and each restoring and hash-verifying its own files in a `finally`. Every one of
them now names the delivered hash for every file it edits (`FixedWingModeManager.cpp` `594a0b6d…`,
`Phase5DisarmAcceptance.h` `3f8726c8…`, `Commander.cpp` `e145c380…`, `Phase5DisarmHandshake.h`
`5855ee0a…`, `test/phase5_commander_disarm_harness.cpp` `7e5f59eb…`), and the tree was verified
byte-identical to those hashes afterwards. **The round then swept for stale records instead of trusting
that reading had found them all, and two more turned up** — round 2's (`Phase5DisarmAcceptance.h`
`a4ac1bc4…`, `FixedWingModeManager.cpp` `7b145fef…`, `Phase5Rollout.cpp` `4c804ab9…`) and round 1's
aggregate (`pristine` hashes for the first two of those). Both were re-run against the delivered tree and
both end green. **Round 6 is the round that needed no re-run this time**, and that is measured rather
than assumed: its mutation is the only one that edits `Phase5Rollout.cpp`, and that file reads
`deaf1477…` on disk, unchanged by this round. Round 3's mutation 20 needed the same treatment round 6's
mutation 25 needed in the seventh round — its anchor *is* the `asks_to_end` condition this round narrowed
— so both the anchor and the replacement were retargeted to the delivered text, keeping the mutation to
"the status no longer has to identify this flight" and nothing else, with the retarget stated in the
script's own comment; round 2's mutation 16 and round 1's mutation 11 needed the same, for the same
reason (this round's edits are what their anchors named), and round 2's mutation 14 needed more: re-run,
it came back toothless, so the round added the check that stages the shape only the removed clause
decides and moved the row's target to it, asserting the original check to stay green — the numbers are in
`ACCEPTANCE.md`. One thing the re-runs do *not* do, and it is
worth a reviewer's attention: round 3 rebuilds the functional fixture while its sources are mutated and
restores them afterwards, so the fixture binary left on disk is a build of the *mutant* while `ninja`
regards it as newer than the restored sources. Both fixtures were force-relinked from the restored tree
earlier in the round — by touching the sources in `FIXTURE_SOURCES` first, because a plain `ninja`
invocation reports "no work to do" in exactly that state — and after the last mutation re-run the
release-ordering fixture needed it again: a dry run reported its link pending, `ninja` performed it, and
a dry run afterwards reports `ninja: no work to do` for both. `ACCEPTANCE.md` records the catch — the
sequence's own freshness check compares mtimes and would have passed it — and the relink this round
performed before the recorded run is stated in that run's step-00 row. Of the twelve, seven break a production
decision the module or the policy makes (R3, R4, R6 and both halves of R7 among them), two are
source-text seams that need no build, and three revert the second review's policy half (R1, R2, R5);
the round-2 four are one per decision the third review turned on, with envelope R3 the one that has no
mutation and says so; the round-3 six are one per half of the fourth review's four findings — two for
its R1, which is the finding that named two scheduling orders. The tables in `ACCEPTANCE.md` name each
mutation, the check that must notice it,
the failure text that was recorded, **and which kind of claim each row actually verifies** — scenario
name, test method, or specific check name — because those are not the same claim.

A reviewer should treat "this check noticed this mutation" as the claim being made here — not "this
check would notice any other mutation". Thirty-two mutations were tried, and they were chosen by the
author, so they cannot bound the fixture's sensitivity in general. The round-2 run also found two
defects in the mutation harness itself (a bare `unittest` method name that produced a false green, and
a failure parser that modelled a format the suites do not emit); both are described in `ACCEPTANCE.md`
and both are the same species as the defects this goal is about. Round 4's single mutation exists
because the R1 correction was re-executed adversarially after the round-3 record was written: the
question asked was not "does the named check pass" but "what does this decision do that no check
here watches", and the answer was the keep-direction mis-association above. Round 5's exists because
the same question was asked of the same correction a second time and the answer was the *clock* it was
compared on — which is also why the fourth round's residual item 4 is rewritten rather than deleted:
the adversarial re-execution was right, and this package had recorded the same defect as a bound. Round
6's is the first this package did **not** find by adversarial re-execution: the review found it, and the
honest reading of that is that three rounds of "what does this decision do that nobody watches" had been
asked of the *handshake* and the *loiter ordering* while the dwell's own measurement had only ever been
questioned about its endpoints. The probe also produced a result this package reports against itself:
two of the checks it was written to expect red stayed green, and rather than narrowing the mutation until
they went red, they were moved to the must-stay-green list with the mechanism written out — the third
time in this goal that a check's teeth were measured rather than assumed.

## Where this delivery is weak

Ordered by how much a reviewer should care.

1. **The stale-criterion wording survives in three places the ninth round was not allowed to touch.**
   The plan bounded the correction to one block of `test/phase5_commander_disarm_harness.cpp`, so
   `test/phase5_commander_disarm_test.py:39-42` still states, as one of three named properties of the
   suite, that "a status that is current, in protocol and names another flight is definite and clears" —
   the retired behaviour, asserted as intent, in a file whose own checks deny it and whose bullet above
   it states the hold correctly; `test/phase5_commander_disarm_harness.cpp:2196` repeats the claim in
   the assertion message of `an_unaccountable_status_never_clears_the_session`; and
   `test/phase5_commander_disarm_harness.cpp:1495-1498`, the comment above
   `an_approval_from_another_flight_does_not_authorize`, still reads "A current foreign status is
   definite, so it ends the session rather than holding it" — where the delivered policy holds and
   alarms on exactly that status, as the new scenario's foreign window demonstrates. That third site is
   silent under mutation because the check beneath it asserts only what the retired and the delivered
   reading share (`!disarm_authorized`, plus the hold for the stale route), so no check reddens for the
   contradiction; it was found by reading the file, not by the mutation pass. A reader who takes any of
   the three at its word takes away a design the code does not implement. **This is the same class of
   defect the round was asked to correct; the correction was bounded, not complete**, and the round
   reports it instead of widening its mandate.

2. **The ninth round's evidence is about a reading, not about code.** No production file changed: the
   only `src/` change is a scenario inside the functional fixture, and the only production-adjacent
   change is a comment and an assertion message. That is the constraint the plan set — the amendment is
   how a clause is read, not a behaviour change — and it is also the limit: nothing in this round shows
   any code needed changing, because none did. The prior eight rounds' evidence stands against the same
   production bytes, which is the point of the amendment rather than a gap in it.

3. **The new scenario plays the publisher.** It drives the production `handleAutoDisarm` inside the real
   `Commander` task on the host with nothing stubbed on Commander's side, but the rollout side is the
   fixture's, so what is proven is the policy and Commander's use of it — not that a real Phase 5
   rollout publishes these messages. The cross-module release-ordering fixture covers the release, not
   this.

4. **Six edited test files have no pre-change copy.** The navigator-binding harness and suite, the
   differential harness and suite, the session-record suite and the session-record mutation probe, were
   untracked, and step 1 did not copy them. Their new behaviour is reviewable; their delta is not, and
   cannot be reconstructed from this package. Their current SHA-256 is recorded so a reviewer can at
   least fix the revision. If the review requires the delta, it has to be reconstructed from an earlier
   tree, not from here. **The sixth is disclosed here because round 5 read the three sets against
   `git status` instead of trusting the list and found it in none of them** — the probe is untracked and
   this goal has edited it in most of its rounds. It is not a collected test (its name keeps it out of
   the suite it audits) and that does not exempt it: the set answers "which files did this goal change".
   This list has now been incomplete twice, for the same reason both times, which is why
   `narrow_diff.py` says so in its own docstring as well.
5. **The cross-module ordering is executed, but its schedule is chosen by the fixture.** The third
   review found that the two real modules were never run against each other, and that is now closed:
   `src/modules/fw_mode_manager/Phase5ReleaseOrderingTest.cpp` starts `commander_main()` and
   `fw_mode_manager_main()` together and observes the takeoff boundary's own frame pair across four
   scenarios — an unanswered geometry, the real Commander's confirmation, a refused installation, and
   a confirmation outliving its flight. What is still *not* done is an adversarial **schedule**: the
   fixture places the cycles, so it shows those orderings are respected, not that no thread
   interleaving can defeat them. The same-cycle argument from the source (no path reaches
   `_runway_takeoff.init()` without passing a release check earlier in the same function) is what
   covers that direction.
6. **`_mission_in_progress` is exercised at the manager, without a mode executor.** It is gated on
   `nav_state == AUTO_MISSION`, which no fixture here can reach by flying a mission. The third
   review's R3 is nonetheless executed end to end at the manager's own `Run()`:
   `scenario_manager_mission_completion` drives a real `mission_result` (`finished && !failure`) while
   armed and in `AUTO_MISSION` and observes the session survive into `AUTO_LOITER`, plus the failure,
   operator-exit and disarmed cases. The fifth review's R1 sharpens what "crafted" covers: the case it
   forced adds the *intra-cycle* relationship between the result and the position sample — the sample
   published before the completion — and the fixture places that too, so the executed claim is the
   module's handling of the ordering, not a running PX4 producing it. What it does not show is a real
   mode executor flying a real mission; the state and the result are crafted and the module's own
   handling is real.
7. **Reboot is covered on one of its two routes.** A restarted process losing the record is the
   production route and is not host-executable; what the test drives is a request naming another boot
   arriving against a held session.
8. **Commander has no boot nonce of its own.** `Local::identity`'s nonce is always a request's claim
   or the record's copy of one, so `CLEAR_REBOOT` is only reachable when some request names a
   different boot. A Commander-side nonce was not added; see `ACCEPTANCE.md` for why.
9. **A preflight correction needs Phase 3 to keep publishing, and to keep moving.** If
   `ground_alignment_status` stops while an alignment is genuinely running, the ordinary inactivity
   window resumes — the intended fail-closed direction, but a silent Phase 3 publisher is not
   distinguished from an idle one. The second review's R7 added the other half: the window is also
   held only while the alignment's own sequence number keeps moving, which bounds staleness and is
   *not* a proof of progress. A publisher that fabricates a new sequence every two seconds would still
   hold the window open, and nothing on `ground_alignment_status` distinguishes that from a real
   alignment without changing the Phase 3 source this goal may not touch.
10. **Two tests were added to a file in the `CARRIED` set**
   (`phase5_10_..._navigator_landing_binding_test`, 55 → 57), and the third, fourth and fifth rework
   rounds each then added a case to the harness and a check to that same test file **without changing
   the number of tests** — each new check is asserted inside an existing method, so the verifier's
   per-suite count stays 57 and is not a record of any of those rounds' changes. What records them is
   the cases, the checks and the harness's own `SUMMARY` count (1721 now, from 1720 before round 5's
   case — a number the verifier does not read), and the re-hashed `CARRIED` table in `ACCEPTANCE.md`.
   The file itself has no pre-change copy — see item 4.
11. **The per-scenario logs can be produced from a stale binary, and were.** The integration suite
   checks that its fixture binary is not older than `Phase5CommanderDisarmTest.cpp` — not that it is
   not older than `Commander.cpp` or `Phase5DisarmAcceptance.h`, which it also links. The retained
   logs from the earlier verifier run were written by a binary that predated the last write to the
   header, and the gate did not notice. Caught by a build-tree check rather than by the suite, and the
   logs were re-derived from a relinked binary with no change to the alarm claim (same nine lines,
   same per-scenario split). The gate is disclosed rather than widened; see `ACCEPTANCE.md`. A
   reviewer re-running the sequence should run `ninja -C build/px4_sitl_test -n
   functional-Phase5CommanderDisarm` first. **The seventh round added a second route to the same defect,
   and it narrows that advice.** Its mutation-record re-runs rebuild the Commander fixture while its
   sources are mutated and restore them afterwards, so the binary left behind is a build of the *mutant* —
   and `ninja -n` answers "no work to do" over it, because the restored sources are *older* than the
   binary. `ninja -n` is therefore necessary and not sufficient: it detects a binary older than its
   sources, not one built from sources that have since been restored to different content, and the
   sequence's own freshness check is an mtime comparison with the same blind spot. What closed it here was
   reasoning about what the re-run had built, then touching every source in `FIXTURE_SOURCES` and relinking
   both fixtures from the restored tree (both verified newer than every source they link with the
   sequence's own comparison). A reviewer who wants a *check* rather than a reflex has a task this round
   did not do: a content fingerprint of the sources compiled into each fixture, or a mutation harness that
   refuses to leave a mutant object behind. Recorded in `ACCEPTANCE.md`.
12. **One check in this round's own evidence claimed more than it proved, and the round records it
   rather than quietly re-running.** Mutation 18 removes the stamp comparison entirely — leaving "a
   completion was seen at all" — and on its first run it left
   `manager_mission_a_completion_observed_outside_the_mission_is_not_one` green. That scenario's loiter
   cycle closes the chain on its own, before the ending is read, so the comparison is never consulted
   there and the check was satisfied by the reader's own schedule: exactly the failure its comment
   claimed to rule out. **The comparison therefore had no check that could redden for it**, which the
   script reported as a missing tooth rather than as a pass. The boundary case
   (`manager_mission_a_completion_stamped_at_the_transition_is_not_answered_by_it` — the ending stamped
   at the instant of the entry and read on that cycle, the one shape where strict `<` decides) was
   added to reach it, and mutation 18 now reddens that check and only it, with 17 leaving it green. The
   two comments that asserted the old reading were rewritten to say what each case actually pins. It is
   the same species as the harness defects `ACCEPTANCE.md` records — a green result that was a fact
   about the test rather than about the code — and it is written down for the same reason they are.

The five items 13–17 come from the fourth round's adversarial re-execution of its own four fixes —
each was attacked separately, by compiling the production headers into throwaway probes and by
reverting the fix in a copy of the tree to see which check reddens. They are recorded because a
reviewer should not have to find them, not because any of them is a reason to reject the delivery.
The last two are the residue of an independent sweep of the round's own package, which is also where
the two defects it found in the package (a red suite, and a patch that no longer described the tree)
are recorded in `ACCEPTANCE.md`.

13. **The whole R2 revert-detection is model-coupled.** The three checks R2 is answered by are
   behavioural against the real `Acceptance::evaluate`, which is the claim that matters — but which
   identity Commander binds into `Local` is Commander-side wiring, and the harness models it in
   `refreshBinding()` rather than executing `Commander.cpp`. Reverting *only* the header and
   `Commander.cpp` leaves `a_foreign_boot_never_ends_a_live_session` green; mutation 19 therefore
   reverts the fixture's model of that line as well, and says so in its own description. No
   source-text assertion pins the absence of the branch, so this is disclosed rather than guarded. The
   real-`Commander` scenarios in `phase5_commander_disarm_integration_test.py` run the production
   branch for the decisions they cover — none of them injects a foreign boot, which is why this route
   is the one carried by a model.
14. **The R1 comparison is over two stamps of different origin — and this item was wrong twice, which
   is why it is kept in full.** As written: `mission_result.timestamp` is the navigator's own publish
   stamp; the loiter edge was stamped with the manager's `now`, which on the main path is
   `_local_pos.timestamp` — the EKF sample the cycle is running on, not the wall clock the manager is
   running at. A cycle that observes `AUTO_LOITER` while the sample it processed was published *before*
   the completion could judge a completion stamped in that gap as "not answered by it" and falsely close
   — the direction the finding was about. Two claims in the rest of the item did not hold. First, "the
   gap is bounded by the manager's poll interval and the estimator's publication period": the sample is
   published before the completion *inside the same iteration* in the nominal case, so the gap is not a
   tail at all — it is the ordinary case, and the fifth review reproduced it at 5 ms. Second, "it is not
   closed here because closing it means stamping the edge on a clock the harness cannot model": the
   clock was already in the message the branch reads. The driver has always stamped `vehicle_status`
   from its own cycle (`vstatus.timestamp`), so the transition's publication time was the one stamp of
   the pair that the fixture modelled natively; what the harness cannot model is the *estimator's*
   relationship to the navigator, and the correction removes the manager's dependence on it rather than
   modelling it. **It is closed now**: the entry is stamped from `_vehicle_status.timestamp`, the
   comparison is between the flight's own two publications, and the schedule is executed by
   `manager_mission_a_completion_older_than_the_cycle_sample_is_still_this_missions`. Both errors are
   recorded rather than corrected in place, because they are the same error — treating an ordering that
   holds "normally" as a bound, and then treating the harness's inability to model one clock as an
   inability to remove the need for it.
15. **The message-driven session end is still a topic field, deliberately.** A status that is fresh,
   in-protocol and names *this* flight's exact identity with `session_active = false` clears the local
   session after the one-second window. That is what R3 asked for and it is R3's "verified session
   exit": the identity match is the local confirmation, a single or flapping message does not clear, and
   anything the policy cannot account for holds and alarms indefinitely. But the identity fields are
   published (`Phase5LandingTarget`, `Phase5DisarmHandshakeRequest`, `Phase5RolloutStatus`), so a
   same-bus publisher can echo them, and unlike the approval path the end path re-checks no transaction,
   generation or stop sample. This is outside the non-adversarial security model this package assumes,
   and it is the one route by which a message lifts the suppression without independently verified exit
   evidence.
16. **`evaluate()` trusts its caller for admission.** It reads `admission.refusal == REFUSAL_NONE` and
   does not itself require `local.identity` to be non-zero, so a forged admission with `refusal = NONE`
   and an empty identity admits a session with no identity. Production always derives the refusal from
   `admitRequest`, and a source-text test asserts that call is made with `local.identity`, so the route
   is not reachable today — but the safety of `evaluate` depends on caller discipline rather than on a
   check inside it.
17. **The R4 ordering is not wrap-safe.** The binding moves when
   `admission.transaction_attempt > record.transaction_attempt`, which inverts after 2³² increments; a
   probe shows an attempt of 0 following one of 0xFFFFFFFF being adopted. `_phase5_release_attempt` is
   incremented at exactly one site and only when an already-installed release lapses, before
   `_runway_takeoff.init()` is reachable, so 2³² is not attainable pre-takeoff and the mutation
   literature here cannot reach it either. Latent rather than live; a saturating counter would remove
   it.
18. **A pinned source-text suite had to be changed by this round, and the change is an extension
   rather than a relaxation — but a reviewer should read it rather than take that on trust.**
   `test/phase5_session_record_snapshot_test.py::test_record_inputs_are_wired_from_the_arming_navigation_and_handoff_state`
   asserts the session record's inputs, `chain_ok` among them, in their exact source form; this record
   cites that assertion as evidence. The R1 keep-direction fix was first written — with its
   explanation — *inside* the loiter branch that assertion pins, which cannot work: the pin is on code,
   and the comment sat in the middle of the span it expects. The suite said so (`Ran 16 tests …
   FAILED (failures=1)`) on the corrected tree, inside the discovery root of the mandated gate. The
   alternative — teaching the pin to drop comments before comparing — was rejected because it would
   relax every assertion in that file at once, including the ones unrelated to this finding. What was
   done instead: the explanation moved above the branch, the branch is comment-free, and the pin
   asserts **both** clearings, so its expected text is a strict superset of the previous one and the
   suite is green at 16 tests. The delta is not reviewable from this package (item 4), so the assertion
   itself is what a reviewer has to read. The form it pins now — the assertion holds it as one string
   with runs of whitespace collapsed, and it is wrapped here for reading, not reworded:

   ```
   if (_vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER) {
     if (_phase5_previous_nav_state != vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER) {
       _phase5_loiter_since_us = now; } }
   else {
     if (_phase5_previous_nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER) {
       _phase5_mission_finished_us = 0; }
     _phase5_loiter_since_us = 0; }
   _phase5_previous_nav_state = _vehicle_status.nav_state;
   ```

   Everything above the `else` is what the earlier round already pinned; the completion clearing is the
   added half, and both are asserted verbatim.

   **The fifth round changed the same pin again, for the same structural reason, and again as an
   extension.** One line of the block above moved — the assignment it pinned was the very clock the
   finding was about — so item 18 would be false if it still quoted `= now;`. What is pinned now is that
   line as `_phase5_loiter_since_us = _vehicle_status.timestamp;`, and the round added two assertions
   rather than only re-pinning the string: `assertNotIn("_phase5_loiter_since_us = now;", normalized)`,
   so the pre-correction form cannot return, and a check that the assignment's right-hand side is
   exactly `{"_vehicle_status.timestamp"}` after `0` is excluded — that is, that there is exactly one
   stamp this line may be taken from, which is the property the finding was about and which a bare
   string pin does not express. The two assertions are quoted in `ACCEPTANCE.md`'s fifth-review section.
   The suite is green at 16 tests, and the probe's twenty-third mutation is what shows the pin fails for
   the change it names instead of the round asserting it. A reviewer should note the pattern, because it
   is the third time: this file pins production *text*, so every round that changes that text must
   change the pin, and each time the choice was to extend rather than to loosen. The file remains one of
   the six with no pre-change copy (item 4), so the assertion — not a diff — is what a reviewer reads.
19. **The independent sweep of this round ran against a tree this round was still writing.** Its
   structured report is part of this round's own working evidence, and one of its findings is a fact
   about itself: it observed the production file, the patch and this record changing under it and
   refused to certify a moving target, which is the correct reading and the reason its three actionable
   findings were re-checked by hand against the frozen revision instead of being accepted. Its
   attribution of the one flaky-looking suite result to the concurrent writer is right as well. **What
   that means for the review: that sweep's raw numbers are snapshots of intermediate revisions and are
   not evidence about this one.** The revision this package describes is the one identified by the
   hashes in `narrow_diff.stdout.txt` and the `CARRIED` table in `ACCEPTANCE.md`, and the gate is run
   last, against it.
20. **That sweep's per-finding verdicts — which arrived only after this round stopped writing — left
   four residuals standing against the delivered revision, and they are recorded rather than
   answered.** They are items 4–8 of the corresponding section of `ACCEPTANCE.md`, and the reason they
   are not fixed here is the envelope's own bound: each would be a production change outside the four
   findings. **Item (i) of this list is no longer a residual: the fifth review reproduced it as its
   blocker, and the fifth round closed it — the two stamps are now the flight's own two publications
   (item 14 above says what the earlier reading got wrong, twice).** The rest stand, so the list is
   updated rather than deleted. In brief: (i) ~~the two stamps compared are published by different
   owners — the navigator's publication time against the manager's cycle stamp, which is the EKF sample
   time on the main path — so a skew window exists that was not reproduced and is bounded by a control
   cycle~~ (**closed in round 5**); (ii) the
   correction's trade-off is that a departure from loiter now ends the episode even after a legitimately
   completed mission, which is consistent with plan step 11's approved clear paths but was not
   executed; (iii) the R2 checks are behavioural against the real policy while Commander's side of the
   binding is modelled in the harness, so a production-only revert of that wiring is caught by the
   three-file mutation rather than by the harness alone; (iv) R3's retained route — an identity-matched,
   in-protocol, fresh `session_active = false` — is the "verified session exit" the finding asked for,
   and R4's attempt comparison is not wrap-safe. A reviewer who wants any of them decided is asking a
   design question this round deliberately did not answer. The sweep's two *headline* R1 residuals
   describe the intermediate revision, not this one, and the sweep says so itself.
21. **A second, later sweep ran against the frozen revision, and four of its items are disclosed rather
   than fixed.** It reproduced the delivered revision's behaviour and confirmed R1(a)–(e), R2's
   substance, R3, R4 and all six numeric claims, and it is the sweep whose scope search the wider
   "nothing outside this goal's directories" claim rests on. Its remaining items, with what they do and
   do not weaken: **(i)** the R4 refusal executes in the Commander fixture, not by a real boundary
   observing a refusal — the cross-module fixture's four situations do not include a foreign
   transaction; **(ii)** "a different transaction is refused" is narrower than the finding's words,
   because a strictly *later* coherent attempt moves the binding forward by design
   (`Phase5DisarmAcceptance.h:394-404`), and that looseness is required — refusing every second
   transaction would hold the rollout for the flight; **(iii)** `narrow_diff.py` is whitelist-driven
   over `baseline/`, so the patch bounds the declared set and not the tree; **(iv)** the four R4 sources
   are untracked in the submodule, so their identity is the hashes in the artifact table and the
   `ADDED`/`CARRIED` disclosures rather than a commit; **(v)** the baseline SHA list and the retained
   copies differ by exactly two entries — `test/phase3_ground_alignment_state_test.py` listed with no
   copy, `runway_takeoff/CMakeLists.txt` copied with no line — and the thirteen that appear in both
   match byte for byte, so no claim here turns on either. The same sweep found a real defect in this
   package's own recorder: `FIXTURE_SOURCES` in `run_mandated_sequence.py` listed three sources for
   `functional-Phase5CommanderDisarm` and omitted `runway_takeoff/Phase5DisarmHandshake.h`, which the
   fixture includes at `Phase5CommanderDisarmTest.cpp:128`. The freshness check is made of that list,
   so a change to the handshake header alone would have left the binary stale and still passed. The
   header is now listed, the sequence was re-run against the corrected list, and the recorded
   `newest_source_mtime` is the header's rather than `Phase5DisarmAcceptance.h`'s. The asserted boolean
   held before and after — this was a hole in the guard, not a stale binary.

22. **A re-verification pass over this record's own prose found four kinds of statement that no longer
   matched the delivered artifact, and they are corrected rather than argued.** All four are prose in
   this package — no production source or test moved with them, and no artifact the verifier reads
   did, since what it reads is Python and the hashed sources; these two records enter its evidence
   bundle by name only — and every corrected number was re-derived from the frozen revision rather
   than from an earlier draft. **(i)** The differential suite's second declared divergence is **four**
   named checks, not three: this round's R1 fix added
   `manager_mission_a_completion_read_on_the_transition_cycle_is_still_this_missions` to
   `DECLARED_MISSION_COMPLETION_DIVERGENCE`, so the tuple is the three the third review named plus the
   R1 ordering check, and the count assertion is over the union of both tuples — 9 + 4 = 13. Two
   sentences in this file said "three" (the criterion-B row and the R3 note) and four places in
   `ACCEPTANCE.md` did: its criterion 2, its R1 section and its "Mission completion is executed against
   the real manager" residual-limit bullet state it outright, and the R3-source note in its mutation
   accounting did not state a count but left the reader to infer that the three named checks *are* the
   whole divergence — it now says the divergence "the R1 fix below extends to four names". **(ii)** `ACCEPTANCE.md`'s declaration bullets quoted the suite's count assertion
   as `baseline_failures == len(DECLARED_HANDSHAKE_HELD_CHECKS)`, which is not the assertion in the file
   — the suite compares against `len(declared)`, `declared` being the concatenation of both tuples, and
   the concatenation is deliberate so that neither cause can absorb the other's checks. The bullets now
   state the assertion as the code writes it, and say that the line-by-line comparison permits a
   differing name when it is in the declared set rather than "one of the nine". **(iii)** The sentence
   evidencing that the `CARRIED` files (five when this was written, six since the fifth round declared
   the mutation probe) were touched by this goal called them "the only untracked
   test files that mention this goal's own identifiers". That is false, and the sweep that produced the
   finding named the counterexamples: `test/phase5_rollout_snapshot_harness.cpp` (untracked, edited by
   this goal, in the patch as an `M`) carries `speed_sample_us` six times and
   `test/phase5_commander_disarm_harness.cpp` (untracked, added by this goal) three times, and neither
   is in the `CARRIED` set. The sentence now gives per-file counts that reproduce, states plainly that
   the token test does not separate the set from the rest of this goal's own edits, and rests the
   disclosure on the missing pre-change copy instead. **(iv)** The counts in that sentence
   (`asked_transaction` ×28, the member pair ×7) did not reproduce on the frozen tree, and are now the
   measured values: `phase5_disarm_handshake` ×13 and `asked_transaction` ×8 in the navigator harness,
   `speed_sample_us` ×3 and ×2 in the two differential files, and ×5 and ×5 for this goal's own member
   pair in the session-record suite. **(v)** Nothing in the gate's inputs moved: `scripts/verify_phase5.py`
   and `tests/test_g001_phase5_verifier_gate.py` walk Python only and name neither record file, so a
   prose correction cannot make the recorded verdict describe a revision other than the one it was run
   against. The G001 gate was re-run after these corrections: `Ran 118 tests`, OK, exit 0.
   **(vi)** The numbers in (i) moved again in the fifth round, in the same direction and for the same
   kind of reason: the fifth review's R1 added a fifth name to `DECLARED_MISSION_COMPLETION_DIVERGENCE`,
   so the delivered declaration is the nine held checks plus **five** mission-completion checks —
   9 + 5 = 14 — and the sentences (i) enumerates were updated a second time. The "four" and "13" in (i)
   are left as they stand, because they are the record of what that round corrected and what it
   believed; the current counts are in `ACCEPTANCE.md`'s declaration bullets, its criterion-2
   paragraph, the criterion-B row above, and its fifth-review section. That a count written in prose has
   now had to be corrected twice — once upward from three, once from four — is the argument for the
   property those bullets actually rest on: the suite *computes* the number
   (`baseline_failures == len(DECLARED_HANDSHAKE_HELD_CHECKS) + len(DECLARED_MISSION_COMPLETION_DIVERGENCE)`)
   and fails if a name moves without the declaration moving with it, so the prose is a convenience and
   the assertion is the claim.

23. **The sixth round's first run of the mandated sequence failed, on a suite that is not this goal's,
   and the failure is disclosed with its own evidence rather than re-run away.** Step 05 exited 1 with one
   problem: `phase5_07_phase5_landing_full_chain_test` reported `ran=27 failures=2`, naming
   `test_every_declared_check_ran_and_passed` and `test_the_send_bound_fails_closed_and_reaches_the_operator`.
   The suite belongs to the *other* Phase 5 program (`phase5_landing_heading`, the landing-vision send
   bound) and drives a live bridge over UDP inside a wall-clock-bounded window, so it starves on a loaded
   host — and round 6 had just finished a full-corpus mutation pass and a release-ordering rebuild on the
   same machine. Run alone, on the same tree and the same hour, it is `Ran 27 tests in 202.306s` / `OK` /
   `EXIT=0`. **Both of those runs are in the evidence directory** — `full_chain_first_run_failure.stdout.txt`
   and `full_chain_suite_in_isolation.stdout.txt` — because the second run overwrites
   `phase5_07_*.stdout.bin` and `report.json`, so without them the failure would be unreconstructable from
   this package. Two things bound the claim rather than overstate it. The suite *does* import one file this
   goal edited at module scope (`phase5_navigator_landing_binding_test`), so "nothing this goal touched" is
   false; the accurate statement is that **round 6** changed no file the suite imports, and the navigator
   module has been byte-stable since 18:56, before round 5's green sequence run at 19:12 and through both
   round-6 attempts. And the two checks are not meaningless — they are the suite's own "did everything
   declared actually run" checks, and they failed because the window starved, which is the correct
   fail-closed reading of a bridge that produced no frames. The second run exited 0 with `problems: []` and
   all 24 modules at zero failures and zero skips, and that is the run `report.json` describes. A reviewer
   who wants this suite's stability to be *proven* rather than argued has a task this round did not do:
   nothing here bounds its false-failure rate, and the honest position is that one run in two failed on this
   host under load.

## What this package does not claim

No simulator run, no flight, no hardware, no deployment. Every check here is a host execution of a
policy type, of the real `Commander` module, or of both real modules together, a compile, or a
source-level property. Nothing here is an adversarial schedule: the two-module fixture places the
cycles it observes, and no thread interleaving was hunted for. Envelope R3's mission completion is
driven at the manager's `Run()` with a crafted `mission_result`, not by a mode executor flying a
mission. Nothing in this package constitutes approval, and the Bridge's own review and completion
events are separate from it.

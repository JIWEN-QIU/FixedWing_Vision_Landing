# Phase 5 G008 — the blocked evidence-validity state

G007 closed the post-LAND rollout publisher: with the evidence-validity predicate unavailable, the
arbiter now falls back to a correct, observable native rollout instead of a verdict with no actuator
behind it. G008 is the stage that makes that blocked state **impossible to unblock by accident**.

## 1. The gap this closes

G007 §6 recorded Blocker 1 and asked for a decision. Reconnaissance for G008 found something the
G007 record had not noticed, and it is the reason this stage exists:

> Flipping `kPhase5EvidenceValidityPredicateAvailable` from `false` to `true` would be caught by
> **no Phase 5 test**.

That is not a stylistic gap. The constant is consumed at
`FixedWingModeManager.cpp:3207` as `const bool acceptable = kPhase5EvidenceValidityPredicateAvailable;`
— a *bare literal* standing in for the acceptance decision. Declaring it available therefore
accepts any arriving `ground_alignment_request_s` on boot-nonce equality alone, with fourteen
request fields unevaluated (`protocol_version`, `semantic_reference`, `sign_declaration`,
`sender_session_id`, `sequence`, both timestamps, both TTL bounds, `requested_authorization`,
`lateral_edge_risk` and `edge_recovery_authorized`, and the heading interval) and `relative_ttl_us`
unbounded. That is Phase 3's predicate **deleted**, not reused, and the arbiter's
`OWNER_VISION` branch would begin actuating the nose wheel on it.

The gap was verified, not assumed — see §4's mutation control: under the flip, the rollout suite
reports `Ran 17 tests ... OK` and the Phase 3 baseline is unchanged at 27/3/0. Both suites are
green on the mutated tree.

A second, smaller gap was found alongside it: the arbiter's own contract that *fresh is not the same
as validated* (`Phase5Rollout::Inputs` carries `evidence_fresh` and `evidence_valid` separately,
precisely so that a request that is current but unproven cannot be read as acceptance) had no test
that exercised the fresh-but-unvalidated shape. It was reachable only through the blocked path, and
nothing asserted what the blocked path must do.

## 2. What was changed

Four files, none of them Phase 3's.

**`PX4-Autopilot/test/phase5_rollout_snapshot_harness.cpp`** — added `unvalidatedEvidence()`, a
request that arrived this cycle, is inside the lease it declared, and is nevertheless one PX4 did not
validate, and `checkEvidenceValidation()` with five checks:

| Check | What it pins |
|---|---|
| `fresh_but_unvalidated_evidence_never_takes_the_wheel` | a request inside its lease is not a request PX4 accepted |
| `fresh_evidence_from_another_session_never_takes_the_wheel` | validity without the session binding is a heading from another flight |
| `unvalidated_evidence_releases_the_cached_heading` | a heading that can no longer be justified still costs its reset cycle |
| `a_permanent_unvalidated_stream_costs_one_reset_in_total` | re-arming the reset every cycle would hold the wheel neutral for the whole rollout |
| `recovery_requires_a_validated_request_and_not_merely_a_fresh_one` | resuming on a fresh-but-unvalidated request is the blocked predicate shipping as a silent visual handoff |

plus `VALUE reset_cycles_on_unvalidated_stream 1`. Harness total: `SUMMARY checks=75 failures=0`
(was 70).

**`PX4-Autopilot/test/phase5_rollout_snapshot_test.py`** — declared the corresponding claim
`a_fresh_request_is_not_a_validated_request`, added `reset_cycles_on_unvalidated_stream` to
`REQUIRED_VALUE_KEYS`, and pinned its value at 1 in
`test_the_release_cost_is_measured_not_assumed`. `Ran 17 tests ... OK`.

**`PX4-Autopilot/test/phase5_evidence_validity_state_test.py`** (new, 7 tests) — the guard over the
acceptance decision itself, described in §3.

**`ros_ws/src/phase5_landing_heading/tests/test_phase5_landing_heading_wiring.py`** — two added
assertions closing the two demonstrated holes in the gate node's coverage (29 tests → 31), described
at the end of §3.

No production source was modified. `GroundAlignment.{cpp,h}` are untouched, and so are the four
files pinned by `test_phase5_phase3_isolation.py`; the gate's `phase5_phase3_isolation` module passes
unchanged.

## 3. The design decision: what the guard is, and what it is not

The translation from a request to the arbiter's evidence inputs cannot be executed on the host — it
needs uORB subscriptions, parameters and a live `FixedWingModeManager`. So this guard is *textual*,
and it says so in its own docstring rather than implying a coverage it does not have. The first
version of it was written, then put through an independent adversarial pass that returned fourteen
claimed holes, four of them confirmed by verbatim reproduction against the file as it then stood
(§5 records the adjudication and its caveat). Every confirmed one is now closed and is a regression
test in `test_the_guard_is_not_vacuous` (eleven synthetic attacks in total, including the flip
itself) — a guard that stops biting fails there rather than in the field.

**Round one** — all one class of mistake, matching raw source text:

| Attack that defeated v1 | Why it worked | What closes it |
|---|---|---|
| A **comment** containing `if (acceptable && session_matches)` | the guard was a substring test | every structural test now runs on comment- and literal-stripped source, with offsets preserved |
| The refusal branch **commented out** | presence of the five retirement lines was checked by substring | same stripping: a commented-out statement is not a statement |
| The two branch bodies **swapped** | the granted and retired statements were counted, not located | the branches are found by brace matching and the statements are asserted *positionally* |
| A grant **appended after** the translation | the scan ended at a convenient statement | the whole enclosing function is scanned, and the arbiter's evidence inputs must be assigned exactly once each |
| `acceptable` = `request.px4_boot_nonce == session.px4_boot_nonce` | the rule accepted any expression naming the request and the session | `acceptable` must now **call into Phase 3** |

**Round two** — the attacks that survived round one, all found by the same pass:

| Attack that defeated v2 | Why it worked | What closes it |
|---|---|---|
| A restatement in a **sixth file** | the duplication rule scanned a hard-coded list of five paths | `phase5_sources()` discovers the Phase 5 surface: the runway_takeoff directory, every PX4 source named for Phase 5, and the Phase 5 ROS scripts |
| A restatement behind a **renamed receiver** (`const auto &req = request;`) | the rule matched the literal token `request.` | the rule now also matches Phase 3's own rule *constants* (`PROTOCOL_VERSION`, `LATERAL_EDGE_RISK_`, `kMinTtlUs`, …), which do not belong in Phase 5 whatever the receiver is called |
| A second ungated latch spelled `= (true);`, and an extra `_phase5_evidence_latched` grant | the checks counted *literal strings*, and one field was not counted at all | each of the three booleans is pinned by position **and** value from a whitespace/paren-tolerant pattern: exactly twice per cycle, true inside the acceptance branch, false inside the refusal branch, nowhere else |
| (the audit's sharpest finding) the suite **refused the very unblock it documents as sanctioned** | a state-pin test asserted the constant is `false`, so applying the sanctioned fix failed the suite — an internal contradiction with the test that says which shapes are permitted | not a code fix but a naming one: the pin is now stated as a pin, in both the test and the module docstring, so the two tests are understood as *permitted shape* and *reviewed transition* rather than as contradictory |

The `acceptable` rule is the substantive one. The plan forbids duplicating Phase 3's validity rules,
so the two rules close the space between them:

* `acceptable` must reach Phase 3's own code (`GroundAlignment::…`), so a hand-rolled predicate in
  Phase 5 is refused; and
* `test_phase5_does_not_restate_phase3_rules` refuses Phase 3's rule constants and request fields in
  Phase 5 sources, so the hand-rolled predicate cannot be written anyway.

Neither check is sufficient alone, and this is deliberately noted in the module: the duplication
rule's field-name half matches the `request` receiver, so a restatement that renames the receiver
*and* avoids Phase 3's constants is not caught by it — that shape is caught by the `acceptable` rule
instead, because it is a predicate written in Phase 5. A wider any-receiver match was tried and
removed: it reported the real tree in three places that are nothing of the kind
(`handoff.sender_session_id` in `LandingSession.cpp` and `status.protocol_version` in
`Phase5Rollout.h` read *other* messages that share a field name). A rule that fails on the tree it
describes is worse than no rule.

**The residual limit is stated, not hidden.** A determined author can always weaken the guard
itself, and that shows up as a diff to this file. What the guard guarantees is that the cheap,
plausible shortcuts are loud, and that the only quiet route is editing the thing whose purpose is to
be edited. That is not a substitute for review of that diff — and this stage did not unblock the
predicate, so the guarded state is exactly the state that shipped.

**Two more holes, in an existing test rather than in a node.** The same pass audited the ROS half of
the withhold-until-handoff property (acceptance criterion 1) and found that
`test_phase5_landing_heading_wiring.py` counted publish sites but never checked they were *guarded*:
deleting `if not self._gate.evaluate(time.monotonic()).open:` from `_guidance_callback` left a node
that forwards every guidance payload before the handoff, with the suite still green, and an aliased
second route to the gated topic (`self._bypass = self._gated_pub`) evaded the one-publish-site count.
The node itself was correct in both cases; the *test* was weak. Two assertions were added —
the callback must evaluate the gate and return before publishing, and `_gated_pub` may be used in
exactly two places — and each was shown to fail under exactly the mutation it was written for (§4).

## 4. Verification

`scripts/verify_phase5.py --evidence-dir outputs/phase5_g008_acceptance`:

* **Gate exit 0**, `aggregate_acceptance.accepted = true`, `reasons = []`.
* **Phase 5 coverage**: 11 modules discovered (was 10), **235 tests, 0 failures, 0 errors,
  0 skipped**, all present and passing. The new module is discovered by `phase5_named_test_module`
  and runs as `phase5_00_…` with `tests_run=7`; the strengthened wiring test runs as `phase5_09_…`
  with `tests_run=31` (was 29).
* **Phase 3 baseline**: `Ran 27 tests ... FAILED (failures=3)` with 0 errors — the reviewed
  27/3/0, classified `waived_baseline`, the three waived failures still visible by id.
* **G001 continuing-waiver fingerprint**: `matches = true`, all four observed components equal to
  the reviewed values (`phase3_state_test_sha256 = 9dc5f72e…9aab`, both SDF hashes `833e52ef…9df3`,
  gazebo submodule revision `8b972f4360f4db8327932ee134383baa6b15dd2c`).
* Revisions recorded: project head `3fa2d9e8…`, PX4 head `d2da5c6a…`.

### Mutation control

The claim "no Phase 5 test catches the flip" is a claim about the tree, so it was tested against the
tree rather than against a string the test built itself:

```bash
cd PX4-Autopilot
cp src/modules/fw_mode_manager/FixedWingModeManager.cpp "$BACKUP"
sha256sum src/modules/fw_mode_manager/FixedWingModeManager.cpp   # eb54f294…8781
# flip only the constant's initialiser: = false -> = true
python3 test/phase5_evidence_validity_state_test.py   # exit 1
python3 test/phase5_rollout_snapshot_test.py          # Ran 17 tests ... OK   (exit 0)
python3 test/phase3_ground_alignment_state_test.py    # Ran 27 tests ... FAILED (failures=3)
cp "$BACKUP" src/modules/fw_mode_manager/FixedWingModeManager.cpp
```

Results, with the mutated file at `c75ca70c…b8a6`:

* the new module **fails** (exit 1): the guard bites in the real tree;
* the rollout suite is **green** under the flip (exit 0) — the reconnaissance claim reproduces;
* the Phase 3 baseline is **unchanged** at 27/3/0 — it does not catch the flip either;
* **restore is byte-identical**: file `sha256` back to `eb54f294…8781`, and both the submodule's
  `git status --porcelain` and `git diff` hashes back to their pristine values
  (`89ceefc6…c1a6` / `4a92317b…ce1a`). The dirty worktree is preserved.

### Mutation control, gate node

The two new wiring assertions were put through the two mutations they were written for, on
`phase5_landing_heading_gate.py` (pristine `d79a7ca4…b4fe`):

* deleting the gate evaluation from `_guidance_callback`, leaving a node that forwards
  unconditionally → `test_the_forwarding_callback_consults_the_gate_before_publishing` **fails**
  (`'self._gate.evaluate(' not found in …`);
* adding `self._gated_bypass = self._gated_pub` → `test_the_gated_topic_has_no_second_route`
  **fails** (`0 != 1 : no attribute may alias the gated publisher …`).

Both were restored byte-identically (`sha256` back to `d79a7ca4…b4fe`). Under the mutations the
suite reports `Ran 31 tests … FAILED (failures=1)`; unmutated it is `Ran 31 tests … OK (skipped=2)`.

## 5. The independent adversarial pass

The guard was put through a workflow of three independent attackers, each with a different lens
(the flip itself; the checker's blind spots; the harness checks' independence from the arbiter's
defaults). Fourteen claimed holes came back, each with a reproduction. Ten were then handed to
separate agents instructed to **refute** them: **four were confirmed** by verbatim reproduction and
**six were refuted**.

**A methodological caveat, reported rather than smoothed over.** The module was rewritten *while the
audit was running* — the round-one hardening above — so several refutations were made against a
revision that had already closed the claim, and say so explicitly ("the claim was written against a
465-line version … that no longer exists"; "the shipped guard strips comments before every
structural test"). Four claims were never adjudicated at all. The audit is therefore strong evidence
about the version it started from and weak evidence about the version that shipped, and the two
should not be confused.

What the audit establishes regardless of adjudication is that every claimed hole arrived with a
demonstration, and the four that were *confirmed against the then-current file* are exactly the four
that round two then closed:

| Confirmed hole | Closed by |
|---|---|
| the refusal branch reduced to a comment (`grants(true)=1, refusals(false)=1`, all retirement substrings still present) | comment stripping; the branch is now parsed, not substring-matched |
| four lines appended after `const bool evidence_fresh`, none of them scanned | the whole enclosing function is scanned, and the arbiter's evidence inputs must be assigned exactly once each |
| the two branch bodies swapped, condition byte-identical | statements are asserted *positionally* inside brace-matched branches |
| a second ungated latch spelled `_phase5_evidence_valid = (true);` | the three booleans are pinned by position and value from a paren-tolerant pattern, so a spelling is no longer a defence |

The mutation control in §4 was run **three times** — before the hardening, after round one, and after
round two — so that "the hardened guard still catches the real flip" is an observation and not an
assumption.

## 6. What is still not fixed, and the decision it needs

**Blocker 1 — the evidence validity predicate.** Unchanged, and this stage deliberately does not
change it. `GroundAlignment::acceptRequest` remains private and non-static, the only published
verdict comes from a takeoff-only `update()`, and the text-preserving extraction that would reuse it
is refused by a Phase-5-owned guard,
`phase5_session_record_snapshot_test.py::test_record_does_not_edit_existing_phase3_alignment_sources`,
which fails on any `git status --porcelain` drift in `GroundAlignment.{cpp,h}`. With the plan's rule
that a new test failure requires review rather than a broader waiver, unblocking is a scope decision
and not an implementation choice. **Still open.** What G008 adds is that the decision can no longer
be made by accident: the flip is now loud, the half-state is refused, and the only quiet route is a
reviewed diff to the guard.

**§2.4 — the Phase 5 ROS chain cannot transmit.** Unchanged. It reuses the byte-pinned
`ground_alignment_bridge.py`, whose one-way handoff latch (`_handoff_complete`, set at lines 71-77
before `_adapter.adapt()` is reached) is armed by the same `px4_handoff_eligible` observation that
opens the Phase 5 gate, and whose only clear site is a PX4 boot-nonce change. The files that would
have to change are pinned by `test_phase5_phase3_isolation.py`. **Still open**, and it is why this
stage's verification is host-side: with the transport dead, no end-to-end visual rollout can be
exercised regardless of the arbiter. It blocks SITL acceptance only, not the test-based criteria.

**Blocker 2 — the stale-true `px4_handoff_eligible`.** Unchanged by this stage.

**Latent defect, new in this stage.** `publish_phase5_rollout_status()` reports
`status.evidence_fresh = _phase5_evidence_latched;` (line 3382) and
`status.evidence_valid = _phase5_evidence_valid;` (line 3383) — **without** the freshness
conjunction that the arbiter's inputs apply at lines 3230-3232. Reported freshness is therefore
"latched", with no clock comparison, so after a latch the status topic can say `fresh = true,
valid = true` for a request whose declared TTL has expired and which the arbiter is refusing as
stale — telling the consumer the opposite of what PX4 is doing. No test pins these two lines.

This is **latent, not active**: while the predicate is blocked nothing is ever latched, so the
status reports `false` today. That is also why it was not fixed here. The fix would be unverifiable
in the shipped state (no path exercises a latch), it requires deciding which semantics the status
should carry — last decision, or effective input — and that decision is consumed by the frozen ROS
chain. Recording it and stopping is the correct move; it must be resolved in the same change that
unblocks the predicate, at which point it becomes testable.

**Decision requested.** Whether to authorise the Phase-5-owned evidence topic and message, which
resolves §2.4 and Blocker 1 together and is the only remaining path to an end-to-end visual rollout;
and, if it is authorised, confirmation that the status topic's `evidence_fresh`/`evidence_valid`
should carry the *effective* values (the ones the arbiter uses) rather than the raw latch, which the
latent defect above assumes.

## 7. Boundary

SITL and real-aircraft acceptance remain outside this stage's authorization, as the handoff requires;
nothing here was run against a simulator or an aircraft. The new tests are host-side: the harness
compiles the production arbiter against simulated uORB/parameter inputs, and the guard reads source
text. No simulator was started, and no SITL entrypoint is reachable from the gate — enforced by
`assert_no_sitl_entrypoints`.

The dirty worktree is preserved and the G001 continuing-waiver fingerprint is unchanged and matching;
the gate records both. All mutation-control edits were restored byte-identically and verified by
`sha256` plus the submodule's `status`/`diff` hashes. No temporary process or background service was
left running, and the mutation-control script was removed after its commands were recorded in §4.

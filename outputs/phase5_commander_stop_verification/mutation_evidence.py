#!/usr/bin/env python3
"""Does the new Commander fixture actually have teeth? Twelve mutations, and the answer.

A functional fixture that brings up the real module can still be vacuous -- if its scenarios would
pass against *any* production code, it proves nothing about the code that is there. Each mutation
below breaks one decision the change exists for, and each names the one scenario that has to notice:

  1. `suppress_landing_disarm` is forced false. The rollout's request to hold the landing dwell is
     then ignored, and the dwell disarms a vehicle the rollout has not approved.
  2. `suppress_landing_disarm` is narrowed to fire only when the rollout is actively asking, so the
     silent case -- a rollout that stopped publishing, which is the dangerous direction -- hands the
     vehicle back to the timer.
  3. The release the rollout names is replaced with the one Commander installed, which is the state
     before the binding existed: every `disarm_ready` on the topic becomes this flight's approval,
     including one written for another attempt.
  4. The sample's own stamp is replaced with the read cycle, which is likewise the state before the
     stop was re-validated: a status that is perfectly fresh but rests on a measurement from a second
     ago is read as a vehicle standing still.
  5. The acceptance update is moved back inside the auto-disarm parameter guard, so a vehicle with
     both auto-disarms disabled is never answered and holds its takeoff forever.
  6. The progress bound on the alignment proof is raised past any plausible flight, so a frame that is
     merely republished refreshes the preflight window for as long as it is published.
  7. The identity latch is reset on the wrong comparison, so a new arm cycle does not clear it and the
     new flight's alignment is refused as another flight's for the rest of the vehicle's life.

Each mutation is applied to the production file it belongs to, the functional test is rebuilt, one
scenario is run, and the files are restored. The restore is verified by SHA-256 against each file's
own hash taken before the first mutation, and the restore happens in a `finally` block so an
interrupted run cannot leave production mutated. If the restore does not verify, the script says so
and exits non-zero rather than reporting a result.

Five more mutations are of other kinds and are recorded separately, because they need no ninja build:

  * Two are *source seams*. Their checks -- `test_the_binding_is_never_sourced_from_the_request_it_judges`
    and `test_the_phase3_activity_proof_is_bounded_and_local` -- assert properties of the *source text*
    of `Commander.cpp`: that the flight the admission judges against is Commander's own, and that the
    preflight correction is bounded by the alignment's own progress rather than by freshness. The
    mutation is a deletion in `Commander.cpp` and the check is the test itself. This is the artifact
    behind the acceptance record's claim that reverting the production line alone makes the seam test
    fail; the claim is otherwise just an assertion about a test nobody watched fail.
  * Three are *policy mutations*, and they are cheap because `phase5_commander_disarm_test.py`
    compiles `Phase5DisarmAcceptance.h` into its own host harness on every run. The mutation is a
    change to the policy or to Commander's source, and the check that must notice is a named check in
    that suite -- so what comes back is the specific claim going false, not a build error standing in
    for one. These cover the two findings whose defect is in the policy (R1) or in Commander's
    ordering and binding (R2, R5).

What a red run here means: the scenario noticed. What a green run would mean: the scenario would
have passed with the decision removed, and the "covered" claim in the delivery would be false.
"""

import hashlib
import re
import subprocess
import sys
from pathlib import Path

EVIDENCE_DIR = Path(__file__).resolve().parent
REPO_ROOT = EVIDENCE_DIR.parents[1]
PX4_DIR = REPO_ROOT / "PX4-Autopilot"

SUBJECT = PX4_DIR / "src" / "modules" / "commander" / "Phase5DisarmAcceptance.h"
COMMANDER = PX4_DIR / "src" / "modules" / "commander" / "Commander.cpp"
TARGET = "functional-Phase5CommanderDisarm"
BINARY = PX4_DIR / "build" / "px4_sitl_test" / TARGET
SUITE = "CommanderFixture"

# (label, edits, the scenario that must notice, the file to record), where each edit is a triple of
# the file, the text to find in it and the text to put there. A mutation carries a tuple of edits
# because a fact can be enforced in more than one place -- the release binding is checked by the
# policy *and* re-checked by the module -- and a mutation that weakened only one of them would leave
# the other still refusing, so the run would report "the scenario does not notice" about a scenario
# that does.
MUTATIONS = (
    (
        "suppression_removed",
        ((SUBJECT, "verdict.suppress_landing_disarm = blocked;",
          "verdict.suppress_landing_disarm = false;"),),
        "a_deferring_rollout_holds_the_dwell_until_it_approves_the_stop",
        "mutation_1_suppression_removed.stdout.txt",
    ),
    (
        # The hold narrowed to the case where the publisher is *currently* asking for it. `blocked` is
        # left alone, so the alarm still fires on a status this side cannot account for -- only the
        # suppression is given back, which is the timer-only path this mutation is about. Note the
        # difference from the later `mutation_13`, which narrows `blocked` itself and so loses the
        # alarm with it: this one is the surgical half.
        #
        # The replacement spells out `status_accountable && status.defer_disarm` rather than naming
        # the `rollout_asks` local the original line used. That local is gone -- the first rework round
        # made the hold unconditional on anything the publisher reports, because a publisher-reported
        # flag is a request it can withdraw -- and no copy of the pre-rework header survives, so the
        # condition it carried is reconstructed from what the recorded result forces. The
        # accountability conjunct is not decoration: a status that has aged out keeps its last
        # `defer_disarm`, so a mutation keyed on the bare flag is *green* under this scenario (measured;
        # that was the first attempt at repairing this line) and would therefore not be the coverage
        # this row claims. `status_accountable` is where freshness lives -- it requires
        # `status_usable`, the age bound, and this flight's identity -- so it is what makes the
        # narrowed hold end when the publisher stops publishing.
        "suppression_narrowed_to_the_asking_case",
        ((SUBJECT, "verdict.suppress_landing_disarm = blocked;",
          "verdict.suppress_landing_disarm = post_takeoff && !approved && status_accountable "
          "&& status.defer_disarm;"),),
        "a_rollout_that_goes_silent_does_not_hand_back_to_the_dwell",
        "mutation_2_suppression_narrowed.stdout.txt",
    ),
    (
        # The release the status names is overwritten with Commander's own record, which is what
        # reading only `disarm_ready` amounts to. An approval written for another attempt on the same
        # session then reads as this flight's.
        "approval_not_bound_to_the_named_release",
        ((COMMANDER,
          "\tstatus.disarm_transaction_id = status_message.disarm_transaction_id;\n"
          "\tstatus.disarm_armed_generation = status_message.disarm_armed_generation;",
          "\tstatus.disarm_transaction_id = _phase5_acceptance.transaction_id;\n"
          "\tstatus.disarm_armed_generation = _phase5_acceptance.armed_generation;"),),
        "an_approval_bound_to_another_release_does_not_disarm",
        "mutation_4_release_binding_ignored.stdout.txt",
    ),
    (
        # The publisher's own sample stamp is discarded and the read cycle put in its place, which is
        # the state before the stop was re-validated at all: freshness of the *message* stands in for
        # freshness of the measurement.
        "stop_sample_stamp_discarded",
        ((COMMANDER, "\tstatus.speed_sample_us = status_message.speed_sample_us;",
          "\tstatus.speed_sample_us = now;"),),
        "an_approval_resting_on_a_stale_sample_does_not_disarm",
        "mutation_5_stop_not_revalidated.stdout.txt",
    ),
    (
        # The acceptance read is put back inside the guard that asks whether an auto-disarm is
        # configured, so the release is answered only on vehicles that have one.
        "handshake_gated_on_the_auto_disarm_parameters",
        ((COMMANDER,
          "\tconst px4::Phase5DisarmAcceptance::Verdict phase5 = phase5_update_acceptance(now);",
          "\tpx4::Phase5DisarmAcceptance::Verdict phase5{};\n\n"
          "\tif (_param_com_disarm_land.get() > 0 || _param_com_disarm_prflt.get() > 0) {\n"
          "\t\tphase5 = phase5_update_acceptance(now);\n\t}"),),
        "the_release_is_answered_with_both_auto_disarms_disabled",
        "mutation_6_handshake_gated.stdout.txt",
    ),
    (
        # The progress half of the proof is removed and freshness left on its own, so a republished
        # frame holds the preflight window for as long as it is published.
        "alignment_proof_has_no_progress_bound",
        ((COMMANDER, "now - _phase3_alignment_sequence_us > kPhase3ProgressMaxAgeUs",
          "now - _phase3_alignment_sequence_us > 100'000'000ull"),),
        "a_republished_alignment_frame_does_not_hold_the_preflight_window",
        "mutation_7_no_progress_bound.stdout.txt",
    ),
    (
        # The latch is cleared on the arm cycle matching rather than differing, which is "a new arm
        # cycle does not clear it": the alignment the new flight starts is refused as another
        # flight's.
        "latch_not_reset_on_a_new_arm_cycle",
        ((COMMANDER,
          "if (_phase3_alignment_ever_active && _phase3_alignment_generation != _armed_generation) {",
          "if (_phase3_alignment_ever_active && _phase3_alignment_generation == _armed_generation) {"),),
        "a_new_alignment_is_proven_again_after_a_new_arm_cycle",
        "mutation_8_latch_not_reset.stdout.txt",
    ),
)


def sha256_of(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


# The source-text seams: (label, file to break, what to remove, the test that must notice, log).
#
# Each removes the exact production line its seam exists to catch, so a green result here would mean
# the seam test does not do what the acceptance record says it does. The first removes the branch
# that keeps the held flight when no request arrived -- the request cannot be the source of the
# identity the request is judged against. The second removes the bound on the alignment's *progress*,
# leaving only freshness, which is the preflight window a wedged publisher can hold open forever.
SEAM_MUTATIONS = (
    (
        "silent_cycle_renames_the_flight",
        COMMANDER,
        "\t\tlocal.identity = _phase5_acceptance.identity;\n",
        "Phase5CommanderDisarmTest.test_the_binding_is_never_sourced_from_the_request_it_judges",
        "mutation_3_seam_silent_cycle.stdout.txt",
    ),
    (
        "alignment_proof_bounded_by_freshness_alone",
        COMMANDER,
        "\tif (_phase3_alignment_sequence_us == 0 || now < _phase3_alignment_sequence_us\n"
        "\t    || now - _phase3_alignment_sequence_us > kPhase3ProgressMaxAgeUs) {\n"
        "\t\treturn false;\n\t}\n\n",
        "Phase5CommanderDisarmTest.test_the_phase3_activity_proof_is_bounded_and_local",
        "mutation_9_seam_activity_unbounded.stdout.txt",
    ),
)


# The policy mutations: (label, edits, the Python test that must notice, log).
#
# A different kind from either of the above, and cheaper. `Phase5DisarmAcceptance.h` is compiled into
# the host harness by `phase5_commander_disarm_test.py` on every run, so a mutation here needs no
# ninja build -- the suite builds its own subject. What the test then reports is which named check
# came out false, so the mutation shows up as the specific claim it breaks rather than as a build
# failure. These are the second review's findings that live in the policy rather than in the module:
# R1 (a single message must not be able to end a session) and, on the module side, R2 and R5.
POLICY_MUTATIONS = (
    (
        # R1. The confirmation window removed: the first status asking to end -- a single sample off a
        # latest-value topic -- ends the session on its own, which is the behaviour the finding names.
        "session_ended_by_a_single_message",
        ((SUBJECT,
          "\t\t\tif (now_us >= record.end_confirm_since_us\n"
          "\t\t\t    && now_us - record.end_confirm_since_us >= kSessionEndConfirmUs) {\n"
          "\t\t\t\tclearSession(record, end_reason, now_us);\n\t\t\t}\n",
          "\t\t\tclearSession(record, end_reason, now_us);\n"),),
        "Phase5CommanderDisarmTest.test_every_claim_holds",
        "mutation_10_session_ended_by_a_single_message.stdout.txt",
    ),
    (
        # R2. An acknowledgement is published before `evaluate` has decided anything, so the boundary
        # can be told the release is installed on a cycle where the session was cleared instead. The
        # later, correct answer remains, which is exactly the ordering the check is about: the first
        # answer a reader finds in the source is now the premature one.
        "ack_published_before_the_decision_it_reports",
        # The anchor is the delivered call, retargeted in the eighth round: that round gave `evaluate`
        # the session record as an argument, so the statement is now two lines and the one this mutation
        # replaced no longer exists. The mutation is unchanged in what it does -- the acknowledgement is
        # published before the decision it reports -- and the inserted statement is the delivered
        # publication, which is the same call the later site makes.
        ((COMMANDER,
          "\tconst Acceptance::Verdict verdict = Acceptance::evaluate(_phase5_acceptance, local, admission, status,\n"
          "\t\t\t\t\t\t\t\t session, now);",
          "\tif (request.received) {\n"
          "\t\tpublish_phase5_handshake_ack(request.transaction_id, refusal, "
          "refusal == Handshake::REFUSAL_NONE,\n"
          "\t\t\t\t\t     request.identity, _armed_generation, now);\n\t}\n\n"
          "\tconst Acceptance::Verdict verdict = Acceptance::evaluate(_phase5_acceptance, local, admission, status,\n"
          "\t\t\t\t\t\t\t\t session, now);"),),
        "Phase5CommanderDisarmTest.test_every_claim_holds",
        "mutation_11_ack_published_before_the_decision.stdout.txt",
    ),
    (
        # R5. The binding taken from the request it is used to judge, which is the defect the finding
        # describes: `matches` against itself agrees unconditionally, and the boot, session and
        # geometry identities all rest on it.
        "binding_sourced_from_the_request_it_judges",
        ((COMMANDER,
          "\tif (Acceptance::inSession(_phase5_acceptance.state)) {\n"
          "\t\tlocal.identity = _phase5_acceptance.identity;\n\n"
          "\t} else if (geometry.received && geometry.valid) {\n"
          "\t\tlocal.identity = geometry.identity;\n\t}\n",
          "\tlocal.identity = request.identity;\n"),),
        "Phase5CommanderDisarmTest.test_the_binding_is_never_sourced_from_the_request_it_judges",
        "mutation_12_binding_from_the_request.stdout.txt",
    ),
)


def build() -> str:
    command = "make px4_sitl_test && ninja -C build/px4_sitl_test %s" % TARGET
    completed = subprocess.run(
        ["bash", "-lc", command], cwd=str(PX4_DIR),
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=3600,
    )
    return "$ %s\n%s\n(exit %d)\n" % (command, completed.stdout.decode("utf-8", "replace"),
                                      completed.returncode)


def build_failed(text: str) -> bool:
    """A mutation that does not compile must never be reported as "the scenario did not notice".

    The binary from the previous build is still on disk when a build fails, so the scenario would run
    the *unmutated* module, pass, and read as a scenario with no teeth -- the opposite of the truth,
    and the one way this script could manufacture a false conclusion about its own coverage.
    """
    return not text.rstrip().endswith("(exit 0)")


def run_scenario(scenario: str) -> str:
    argv = [str(BINARY), "--gtest_filter=%s.%s" % (SUITE, scenario)]
    completed = subprocess.run(
        argv, cwd=str(PX4_DIR), stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=600,
    )
    body = completed.stdout.decode("utf-8", "replace")
    # The failure line is what the record is for; the runtime banner is noise.
    interesting = [line for line in body.splitlines()
                   if line.startswith("[  FAILED  ]") or line.startswith("[  PASSED  ]")
                   or "Failure" in line or line.strip().startswith("the ")
                   or line.startswith("[ RUN      ]") or "FAILED" in line]
    return "$ %s\n%s\n(exit %d)\n" % (" ".join(argv), "\n".join(interesting), completed.returncode)


def run_seam_test(test_name: str) -> str:
    argv = ["/usr/bin/python3", "test/phase5_commander_disarm_test.py", test_name]
    completed = subprocess.run(
        argv, cwd=str(PX4_DIR), stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=600,
    )
    body = completed.stdout.decode("utf-8", "replace")
    return "$ %s\n%s\n(exit %d)\n" % (" ".join(argv), body, completed.returncode)


def restore(originals):
    """Put every touched file back from the pre-mutation text, and say whether that verified."""
    for path, (text, _) in originals.items():
        path.write_text(text, encoding="utf-8")

    return all(sha256_of(path) == expected for path, (_, expected) in originals.items())


def main() -> int:
    for path in (SUBJECT, COMMANDER):
        if not path.is_file():
            raise SystemExit("no production file to mutate at %s" % path)

    # Every file this script touches, with the text and hash it must be returned to. The restore is
    # driven by this, not by bookkeeping at each mutation site.
    originals = {}
    for path in (SUBJECT, COMMANDER):
        originals[path] = (path.read_text(encoding="utf-8"), sha256_of(path))
        print("pristine %s sha256=%s" % (path.name, originals[path][1]))

    report = ["pristine: " + ", ".join("%s=%s" % (p.name, h) for p, (_, h) in originals.items()), ""]
    verdicts = []
    bad_builds = []

    try:
        for label, edits, scenario, log_name in MUTATIONS:
            # Always from the pristine text, so a mutation that carries several edits composes them
            # rather than stacking on the previous mutation's leftovers.
            mutated = {}

            for path, needle, replacement in edits:
                text = mutated.get(path, originals[path][0])
                count = text.count(needle)

                if count != 1:
                    raise SystemExit(
                        "mutation %r wants to replace %r, which occurs %d times in %s; the mutation "
                        "is stale" % (label, needle, count, path.name)
                    )

                mutated[path] = text.replace(needle, replacement)

            print("mutating: %s" % label, flush=True)

            for path, text in mutated.items():
                path.write_text(text, encoding="utf-8")

            record = ["=" * 78, "MUTATION %s" % label]
            record += ["  file:     %s\n  replaced: %s\n  with:     %s"
                       % (path.relative_to(PX4_DIR), needle, replacement)
                       for path, needle, replacement in edits]
            record += ["  scenario: %s" % scenario, "=" * 78, ""]

            built = build()
            record.append(built)
            built_ok = not build_failed(built)

            if built_ok:
                record.append(run_scenario(scenario))

            text = "\n".join(record + [""])
            (EVIDENCE_DIR / log_name).write_text(text, encoding="utf-8")
            report.append(text)

            if not built_ok:
                bad_builds.append(label)
                verdicts.append((label, scenario, "BROKEN"))
                print("  %s: the mutation did not build; see %s" % (label, log_name), flush=True)
                restore(originals)
                continue

            noticed = "[  FAILED  ]" in text
            verdicts.append((label, scenario, "RED" if noticed else "GREEN"))
            print("  %s: %s" % (scenario, "FAILED as required" if noticed
                                else "PASSED -- the scenario does not notice this mutation"))

            restore(originals)

        # Back to the real files before the seam mutations, so the two kinds of mutation never
        # overlap on disk.
        restore(originals)

        for label, path, needle, test_name, log_name in SEAM_MUTATIONS:
            original = originals[path][0]

            if original.count(needle) != 1:
                raise SystemExit(
                    "seam mutation %r wants to remove %r, which occurs %d times in %s; the mutation "
                    "is stale" % (label, needle, original.count(needle), path.name)
                )

            print("mutating: %s" % label, flush=True)
            path.write_text(original.replace(needle, ""), encoding="utf-8")

            text = "\n".join([
                "=" * 78,
                "SEAM MUTATION %s" % label,
                "  file:     %s" % path.relative_to(PX4_DIR),
                "  removed:  %r" % needle,
                "  test:     %s" % test_name,
                "=" * 78, "",
                run_seam_test(test_name), "",
            ])
            (EVIDENCE_DIR / log_name).write_text(text, encoding="utf-8")
            report.append(text)

            noticeable = "FAILED (" in text or "AssertionError" in text
            verdicts.append((label, test_name, "RED" if noticeable else "GREEN"))
            print("  %s: %s" % (test_name, "FAILED as required" if noticeable
                                else "PASSED -- the seam test does not notice this mutation"))

            restore(originals)

        for label, edits, test_name, log_name in POLICY_MUTATIONS:
            mutated = {}

            for path, needle, replacement in edits:
                text = mutated.get(path, originals[path][0])
                count = text.count(needle)

                if count != 1:
                    raise SystemExit(
                        "policy mutation %r wants to replace %r, which occurs %d times in %s; the "
                        "mutation is stale" % (label, needle, count, path.name)
                    )

                mutated[path] = text.replace(needle, replacement)

            print("mutating: %s" % label, flush=True)

            for path, text in mutated.items():
                path.write_text(text, encoding="utf-8")

            record = ["=" * 78, "POLICY MUTATION %s" % label]
            record += ["  file:     %s\n  replaced: %s\n  with:     %s"
                       % (path.relative_to(PX4_DIR), needle, replacement)
                       for path, needle, replacement in edits]
            record += ["  test:     %s" % test_name, "=" * 78, "",
                       run_seam_test(test_name), ""]
            text = "\n".join(record)
            (EVIDENCE_DIR / log_name).write_text(text, encoding="utf-8")
            report.append(text)

            # The same suite builds the policy into its own harness, so this is the check that names
            # the defect going false -- not a compile error standing in for one.
            noticeable = "FAILED (" in text or "AssertionError" in text
            verdicts.append((label, test_name, "RED" if noticeable else "GREEN"))
            print("  %s: %s" % (test_name, "FAILED as required" if noticeable
                                else "PASSED -- the check does not notice this mutation"))

            restore(originals)

    finally:
        # Unconditional, and before anything else is reported: an interrupted run must not leave the
        # production tree mutated.
        if not restore(originals):
            for path, (_, expected) in originals.items():
                restored = sha256_of(path)

                if restored != expected:
                    print("RESTORE FAILED: %s is now %s, was %s"
                          % (path, restored, expected), file=sys.stderr)

            return 2

        for path, (_, expected) in originals.items():
            print("restored %s sha256=%s (unchanged)" % (path.name, expected))

    # The mutated binary is still the one on disk; rebuild the real one so the tree's build outputs
    # match the tree's sources again.
    print("rebuilding the unmutated binary", flush=True)
    report.append(build())

    # The verdict goes into the file as well as the terminal. The per-mutation sections say what each
    # mutation did; this is the line that says what the run adds up to, and it was printed but not
    # persisted -- so the artifact a reviewer reads recorded twelve mutations and no conclusion. (The
    # round-2 script had the same omission, found when the two artifacts were compared.)
    summary = ["", "=" * 78, "verdicts:"]
    summary.extend("%-46s %-8s %s" % (label, state, scenario) for label, scenario, state in verdicts)

    if bad_builds:
        summary.append("these mutations did not compile, so nothing was concluded about them: %s"
                       % ", ".join(bad_builds))

    elif any(state != "RED" for _, _, state in verdicts):
        summary.append("at least one mutation was not noticed, so the check it names is not evidence "
                       "about the code it claims to cover")

    else:
        summary.append("every mutation was noticed by the check that claims to cover it")

    (EVIDENCE_DIR / "mutation_evidence.stdout.txt").write_text(
        "\n".join(report) + "\n" + "\n".join(summary) + "\n", encoding="utf-8")

    for label, scenario, state in verdicts:
        print("%-46s %-8s %s" % (label, state, scenario))

    if bad_builds:
        print("these mutations did not compile, so nothing was concluded about them: %s"
              % ", ".join(bad_builds), file=sys.stderr)
        return 3

    if any(state != "RED" for _, _, state in verdicts):
        print("at least one mutation was not noticed, so the check it names is not evidence about "
              "the code it claims to cover", file=sys.stderr)
        return 1

    print("every mutation was noticed by the check that claims to cover it")
    return 0


if __name__ == "__main__":
    sys.exit(main())

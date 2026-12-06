#!/usr/bin/env python3
"""Does the third rework round's coverage have teeth? Six mutations, one per decision it turned on.

The fourth review's four findings are, like the two rounds before them, *places where the delivery's
own tests agreed with the wrong code*. A green suite is therefore not evidence about any of them, and
each mutation below puts one decision back the way the finding describes it, names the check that has
to notice, and -- where the mutation could plausibly spill -- names the checks that have to stay green
so that "it noticed" is distinguishable from "everything went red".

  17. **The mission-completion latch is gated on the state the reader happens to see (finding R1).**
      This is the round-2 code, reconstructed: `_phase5_mission_finished_us` is set only when the
      completion is read while `nav_state == AUTO_MISSION`. The check that has to notice is
      `manager_mission_a_completion_read_on_the_transition_cycle_is_still_this_missions` -- the order
      in which the ending is read on the same cycle the loiter arrives. The complement, read one cycle
      earlier, has to stay green: that is the order the gated form survives, and a mutation that
      reddened both would not show which order the fix is about.

  18. **The ordering comparison is dropped (finding R1).** `mission_finished_into_loiter` is reduced to
      "a completion was seen", so a report that arrives *after* the vehicle is already loitering -- the
      operator's loiter, not the mission's ending -- is read as the mission's own. The check that has to
      notice is `manager_mission_a_completion_observed_outside_the_mission_is_not_one`; the R1 ordering
      check above has to stay green, for the same reason in the other direction.

      Together 17 and 18 are the two halves the finding asked to be covered, and each is red under
      exactly one of them -- which is what makes "both orders are covered" a measured statement rather
      than a claim about the presence of two check names.

  19. **The geometry boot is used as reboot evidence again (finding R2).** This one is *multi-site by
      construction*, and that is a fact about the code rather than a convenience: `evaluate()` never
      receives the geometry, so the deleted branch carried its own input. A one-part restore is inert
      -- putting the branch back in the policy while nothing fills the field would leave every run
      green and prove nothing -- so the mutation restores all three parts the fix removed: the field on
      `Local`, the branch in `evaluate` that clears on a disagreement, and the two lines that source it
      (production's, in `Commander.cpp`, and the test fixture's model of the same line in
      `refreshBinding()`). The check that has to notice is `a_foreign_boot_never_ends_a_live_session`.
      The fixture edit is disclosed here rather than hidden: the harness constructs `Acceptance::Local`
      itself, so a field nothing fills is a field every check would read as zero.

  20. **The message-driven session end stops requiring identity (finding R3).** The condition returns to
      "`status_usable && (!status_identifies_us || !status.session_active)`", which is the shape the
      finding describes: a status that names another flight -- or names none at all -- ends the session
      once the confirmation window has run out. Two checks have to notice,
      `a_persistent_mismatch_holds_and_alarms_without_ending_the_session` and
      `a_zero_identity_status_never_ends_a_live_session`, and `a_single_mismatched_message_does_not_end_
      the_session` has to stay green: the window is not what the finding was about.

  21. **The repeat path overwrites the installed binding (finding R4).** The three-way decision is
      replaced by the unconditional assignment it was: any different transaction that arrives while a
      session is held is written over the record's binding, in arrival order. This is run in **both**
      places the policy is executed -- the host harness check
      `an_earlier_attempt_never_replaces_the_installed_release`, and the real `Commander` scenario of
      the same name, which goes on to measure which release the landing auto-disarm actually acts on.
      The later-attempt adoption has to stay green: an unconditional overwrite still adopts, so a red
      there would mean the mutation is not the one it says it is.

  22. **The coherence check is removed from admission (finding R4).** A request whose transaction does
      not derive from the attempt on it is admitted under whichever of its two fields is read first.
      The real `Commander` scenario `a_transaction_that_does_not_derive_from_its_attempt_is_refused` has
      to notice, and so does the harness check of the same name; the ordering checks have to stay green,
      because the pair rather than the order is what this one is about.

Every mutation is applied to the production file it belongs to, the check it names is run, and every
edited file is restored. The restore is verified by SHA-256 against the hash taken before the first
mutation, in a `finally` block, so an interrupted run cannot leave the tree mutated. The functional
target is rebuilt from the restored source at the end and both wrappers are run, so what is left on
disk is the delivered revision and not a mutant of it.

Two guards are carried over from round 2 and one is added:

  * `did_not_run` refuses to read a loader error or a zero-test run as a red check;
  * a mutation whose rebuild fails is recorded as having produced no evidence, not as a red;
  * **the binary's mtime is checked against the moment the mutation was applied**, because "the
    rebuild ran" and "the source under test was rebuilt" are different claims. This is the same
    stale-binary failure the delivery's residual limits record, and the guard is here rather than only
    in the prose because a mutation run is where it would silently invert a result.
"""

import hashlib
import subprocess
import sys
import time
from pathlib import Path

EVIDENCE_DIR = Path(__file__).resolve().parent
REPO_ROOT = EVIDENCE_DIR.parents[1]
PX4_DIR = REPO_ROOT / "PX4-Autopilot"

HEADER = "src/modules/commander/Phase5DisarmAcceptance.h"
MANAGER = "src/modules/fw_mode_manager/FixedWingModeManager.cpp"
HANDSHAKE = "src/modules/fw_mode_manager/runway_takeoff/Phase5DisarmHandshake.h"
COMMANDER = "src/modules/commander/Commander.cpp"
COMMANDER_HARNESS = "test/phase5_commander_disarm_harness.cpp"

COMMANDER_HARNESS_SUITE = "test/phase5_commander_disarm_test.py"
COMMANDER_HARNESS_CHECK = "Phase5CommanderDisarmTest.test_every_claim_holds"
BINDING_SUITE = "test/phase5_navigator_landing_binding_test.py"
BINDING_CHECK = "Phase5NavigatorLandingBindingTest.test_every_binding_check_passed"

TARGET = "functional-Phase5CommanderDisarm"
BINARY = PX4_DIR / "build" / "px4_sitl_test" / TARGET
FIXTURE_SUITE = "CommanderFixture"

# The two of the seventeen the R4 mutations are about. The other fifteen are run as well -- a mutation
# that broke them would be a mutation of something else -- and every scenario that went red is recorded,
# but only the ones named in `must_fail` are required.
EARLIER = "an_earlier_attempt_does_not_replace_the_installed_release"
LATER = "a_later_attempt_is_adopted_and_the_earlier_one_stops_being_installed"
INCOHERENT = "a_transaction_that_does_not_derive_from_its_attempt_is_refused"

ALL_SCENARIOS = (
    "the_stock_landing_dwell_disarms_with_no_phase5_session",
    "a_flight_that_never_takes_off_is_not_ended_by_the_landing_dwell",
    "the_preflight_window_ends_a_flight_that_sits_armed_on_the_ground",
    "a_proven_alignment_holds_the_preflight_window_and_lets_it_run_down",
    "a_deferring_rollout_holds_the_dwell_until_it_approves_the_stop",
    "a_rollout_that_goes_silent_does_not_hand_back_to_the_dwell",
    "the_kill_switch_disarms_through_an_active_phase5_hold",
    "a_commanded_disarm_is_not_gated_on_the_rollout",
    "an_unmeasurable_stop_holds_the_dwell_with_no_way_through",
    "an_approval_bound_to_another_release_does_not_disarm",
    "an_approval_resting_on_a_stale_sample_does_not_disarm",
    "the_release_is_answered_with_both_auto_disarms_disabled",
    "a_republished_alignment_frame_does_not_hold_the_preflight_window",
    "a_new_alignment_is_proven_again_after_a_new_arm_cycle",
    EARLIER,
    LATER,
    INCOHERENT,
)

LATCH_GATED = (
    "\t\tif (_control_mode.flag_armed && mission_result.finished && !mission_result.failure) {\n"
)

LATCH_GATED_WITH_STATE = (
    "\t\tif (_control_mode.flag_armed && mission_result.finished && !mission_result.failure\n"
    "\t\t    && _vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION) {\n"
)

LOITER_COMPARE = (
    "\tconst bool mission_finished_into_loiter = _phase5_mission_finished_us != 0 && _phase5_loiter_since_us != 0\n"
    "\t\t\t&& _phase5_mission_finished_us < _phase5_loiter_since_us;\n"
)

LOITER_COMPARE_DROPPED = "\tconst bool mission_finished_into_loiter = _phase5_mission_finished_us != 0;\n"

LOCAL_FIELDS = "\t\tbool armed{false};\n\t\tuint64_t armed_generation{0};\n"

LOCAL_FIELDS_WITH_BOOT = (
    "\t\tbool armed{false};\n"
    "\t\tuint64_t armed_generation{0};\n"
    "\t\t// Restored by the mutation: the boot the landing-geometry topic last named, unvalidated.\n"
    "\t\tuint64_t boot_nonce{0};\n"
)

ADMISSION_BANNER = "\t\t// ------------------------------------------------------------------------- 2. Admission\n"

BOOT_BRANCH = (
    "\t\t// Restored by the mutation: a geometry verdict that disagrees about the boot ends the\n"
    "\t\t// session, on the same terms the deleted branch used -- no validity, version or freshness\n"
    "\t\t// check on the verdict the boot was read off.\n"
    "\t\tif (inSession(record.state) && local.boot_nonce != 0 && record.identity.px4_boot_nonce != 0\n"
    "\t\t    && local.boot_nonce != record.identity.px4_boot_nonce) {\n"
    "\t\t\tclearSession(record, CLEAR_REBOOT, now_us);\n"
    "\t\t}\n"
    "\n"
    + ADMISSION_BANNER
)

COMMANDER_BINDING = (
    "\t} else if (geometry.received && geometry.valid) {\n"
    "\t\tlocal.identity = geometry.identity;\n"
    "\t}\n"
)

COMMANDER_BINDING_WITH_BOOT = (
    COMMANDER_BINDING
    + "\n"
    "\t// Restored by the mutation: Commander's own copy of the topic's boot, as local reboot evidence.\n"
    "\tlocal.boot_nonce = _phase5_geometry_identity.px4_boot_nonce;\n"
)

HARNESS_BINDING = (
    "\t\t} else if (geometry.received && geometry.valid) {\n"
    "\t\t\tlocal.identity = geometry.identity;\n"
    "\t\t}\n"
    "\t}\n"
)

HARNESS_BINDING_WITH_BOOT = (
    "\t\t} else if (geometry.received && geometry.valid) {\n"
    "\t\t\tlocal.identity = geometry.identity;\n"
    "\t\t}\n"
    "\n"
    "\t\t// The mutation's third part: the fixture's model of Commander's own read of the boot.\n"
    "\t\tlocal.boot_nonce = geometry.identity.px4_boot_nonce;\n"
    "\t}\n"
)

# Retargeted in the eighth round. The condition this anchors is the one the eighth round restructured:
# the takeoff test moved from the shared condition into the branch that answers in `CLEAR_LEFT_PHASE5`,
# because before takeoff the same silence means the opposite and a second branch (`session_ended_at_the_boundary`,
# the eighth review's R2) now decides it from the landing session's own record. The mutation's meaning is
# unchanged and its width is deliberately unchanged: it still drops *only* the identity requirement from the
# condition that asks to end, restoring the round-2 shape `status_usable && (!status_identifies_us ||
# !status.session_active)`, so a status that names another flight -- or names none at all -- ends the session
# once the confirmation window has run out. `status_usable` is the delivered header's own name for "a status
# this side can read", and it stayed in the source through the restructure. What this record's hashes and
# failure lists are about is the eighth round's revision, which is why this round was re-run rather than
# reworded: the anchor moved, and a mutation whose anchor no longer matches the source measures nothing.
ASKS_TO_END = (
    "\t\tif (inSession(record.state) && status_identifies_us\n"
    "\t\t    && !status.session_active && !status.stop_evidence_alarm) {\n"
)

# The replacement is retargeted with the anchor: the takeoff test is *not* put back into the shared
# condition, because putting it back would change the mutation into two edits (drop the identity
# requirement, and re-widen the condition the eighth round narrowed) and the record would no longer be
# about one thing. What it removes is exactly what the finding named -- the requirement that the status
# identifies this flight -- and nothing else.
ASKS_TO_END_WITHOUT_IDENTITY = (
    "\t\tif (inSession(record.state) && status_usable\n"
    "\t\t    && (!status_identifies_us || !status.session_active) && !status.stop_evidence_alarm) {\n"
)

REPEAT_PATH = (
    "\t\t\tif (admission.transaction_id == record.transaction_id) {\n"
    "\t\t\t\t// Re-affirmed. Not an assignment, deliberately: the two are already equal, and writing\n"
    "\t\t\t\t// one over the other would hide that the case that matters here is \"nothing changed\".\n"
    "\n"
    "\t\t\t} else if (admission.transaction_attempt > record.transaction_attempt\n"
    "\t\t\t\t   && Handshake::attemptIsCoherent(record.identity, admission.transaction_id,\n"
    "\t\t\t\t\t\t\t\t   admission.transaction_attempt)) {\n"
    "\t\t\t\t// A later attempt at the release. Coherence is re-checked here rather than inherited\n"
    "\t\t\t\t// from the admission: `admitRequest` checked the id against the *request's* identity,\n"
    "\t\t\t\t// and what is being moved is this record's binding, so the id has to be the one the\n"
    "\t\t\t\t// binding's own identity derives for that attempt. The two identities agree during a\n"
    "\t\t\t\t// session -- which is why this is a check and not a second binding -- but the check is\n"
    "\t\t\t\t// what makes that a fact rather than an assumption.\n"
    "\t\t\t\trecord.transaction_id = admission.transaction_id;\n"
    "\t\t\t\trecord.transaction_attempt = admission.transaction_attempt;\n"
    "\n"
    "\t\t\t} else {\n"
    "\t\t\t\tverdict.transaction_refused = true;\n"
    "\t\t\t}\n"
)

REPEAT_PATH_UNCONDITIONAL = (
    "\t\t\trecord.transaction_id = admission.transaction_id;\n"
    "\t\t\trecord.transaction_attempt = admission.transaction_attempt;\n"
)

COHERENCE_CHECK = (
    "\t\tif (!attemptIsCoherent(request.identity, request.transaction_id, request.attempt)) {\n"
    "\t\t\treturn REFUSAL_TRANSACTION_ORDER;\n"
    "\t\t}\n"
    "\n"
    "\t\treturn REFUSAL_NONE;\n"
)

COHERENCE_CHECK_REMOVED = "\t\treturn REFUSAL_NONE;\n"

MUTATIONS = (
    {
        "label": "mutation_17_mission_latch_gated_on_the_current_state",
        "finding": "R1",
        "edits": [(MANAGER, LATCH_GATED, LATCH_GATED_WITH_STATE)],
        "binding": True,
        "must_fail": ("manager_mission_a_completion_read_on_the_transition_cycle_is_still_this_missions",),
        "must_stay_green": (
            "manager_mission_a_completion_observed_outside_the_mission_is_not_one",
            "manager_mission_a_completion_stamped_at_the_transition_is_not_answered_by_it",
        ),
        "means": (
            "the completion is latched only if the module happens to read it while the vehicle is "
            "still in AUTO_MISSION, so the order in which Commander's loiter arrives first loses it "
            "and the session is closed at the end of every nominal mission"
        ),
    },
    {
        "label": "mutation_18_loiter_ordering_comparison_dropped",
        "finding": "R1",
        "edits": [(MANAGER, LOITER_COMPARE, LOITER_COMPARE_DROPPED)],
        "binding": True,
        "must_fail": ("manager_mission_a_completion_stamped_at_the_transition_is_not_answered_by_it",),
        "must_stay_green": (
            "manager_mission_a_completion_observed_outside_the_mission_is_not_one",
            "manager_mission_a_completion_read_on_the_transition_cycle_is_still_this_missions",
        ),
        "means": (
            "any completion seen during an armed flight makes the loiter the mission's own, so an "
            "ending stamped at this flight's entry into loiter -- not strictly before it -- is read as "
            "the entry having answered it, and the chain is kept open over a loiter the mission never "
            "commanded"
        ),
    },
    {
        "label": "mutation_19_geometry_boot_restored_as_reboot_evidence",
        "finding": "R2",
        "edits": [
            (HEADER, LOCAL_FIELDS, LOCAL_FIELDS_WITH_BOOT),
            (HEADER, ADMISSION_BANNER, BOOT_BRANCH),
            (COMMANDER, COMMANDER_BINDING, COMMANDER_BINDING_WITH_BOOT),
            (COMMANDER_HARNESS, HARNESS_BINDING, HARNESS_BINDING_WITH_BOOT),
        ],
        "commander_harness": True,
        "must_fail": ("a_foreign_boot_never_ends_a_live_session",),
        "must_stay_green": (
            "an_invalid_geometry_verdict_never_ends_a_live_session",
            "a_stale_geometry_verdict_never_ends_a_live_session",
            "a_zero_identity_status_never_ends_a_live_session",
        ),
        "means": (
            "the landing-geometry topic's boot nonce, read with no validity, version or freshness "
            "check, ends a live session -- so a single foreign or empty boot on that topic clears the "
            "suppression, releases the landing auto-disarm back to the ordinary timer, and reports "
            "nothing"
        ),
    },
    {
        "label": "mutation_20_message_end_stops_requiring_identity",
        "finding": "R3",
        "edits": [(HEADER, ASKS_TO_END, ASKS_TO_END_WITHOUT_IDENTITY)],
        "commander_harness": True,
        "must_fail": (
            "a_persistent_mismatch_holds_and_alarms_without_ending_the_session",
            "a_zero_identity_status_never_ends_a_live_session",
        ),
        "must_stay_green": ("a_single_mismatched_message_does_not_end_the_session",),
        "means": (
            "a status that names another flight, or names none at all, ends the session once the "
            "confirmation window has run out, without this side ever verifying that the session it "
            "holds is the one that ended"
        ),
    },
    {
        "label": "mutation_21_repeat_path_overwrites_the_installed_binding",
        "finding": "R4",
        "edits": [(HEADER, REPEAT_PATH, REPEAT_PATH_UNCONDITIONAL)],
        "commander_harness": True,
        "functional": True,
        "must_fail": (
            "an_earlier_attempt_never_replaces_the_installed_release",
            EARLIER,
        ),
        "must_stay_green": ("a_later_attempt_is_adopted", LATER),
        "means": (
            "any different transaction arriving while a session is held is written over the record's "
            "binding, so an earlier attempt replayed off a latest-value topic becomes the release the "
            "landing auto-disarm is matched against"
        ),
    },
    {
        "label": "mutation_22_admission_coherence_check_removed",
        "finding": "R4",
        "edits": [(HANDSHAKE, COHERENCE_CHECK, COHERENCE_CHECK_REMOVED)],
        "commander_harness": True,
        "functional": True,
        "must_fail": (
            "a_transaction_that_does_not_derive_from_its_attempt_is_refused",
            INCOHERENT,
        ),
        "must_stay_green": ("an_earlier_attempt_never_replaces_the_installed_release", EARLIER),
        "means": (
            "a request whose transaction does not derive from the attempt on it is admitted, so the "
            "pair stops naming a release and a fabricated id is installed under whichever field was "
            "read first"
        ),
    },
)


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def run(argv, cwd, timeout):
    completed = subprocess.run(
        argv, cwd=str(cwd), stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=timeout,
    )
    return completed.returncode, completed.stdout.decode("utf-8", "replace")


def build():
    return run(["ninja", "-C", "build/px4_sitl_test", TARGET], PX4_DIR, 1800)


def run_fixture_scenario(scenario):
    return run([str(BINARY), "--gtest_filter=%s.%s" % (FIXTURE_SUITE, scenario)], PX4_DIR, 600)


def run_suite_check(suite, method):
    return run(["/usr/bin/python3", suite, method], PX4_DIR, 900)


def apply_edits(mutation):
    """Apply every edit and return the file's content before them, keyed by path, for the restore.

    A path may carry more than one edit -- `mutation_19` needs two in the policy header -- so the
    pristine text is read once, all of that path's edits are applied to the in-memory copy in order,
    and the file is written once. Every needle is asserted to occur exactly once in the text it is
    applied to, so a mutation that stopped matching the source says so instead of quietly doing
    nothing, and the restore is the captured text rather than an inverse-replacement reconstruction.
    """
    pristine = {}
    working = {}

    for path_relative, needle, replacement in mutation["edits"]:
        path = PX4_DIR / path_relative

        if path_relative not in working:
            pristine[path_relative] = path.read_text(encoding="utf-8")
            working[path_relative] = pristine[path_relative]

        count = working[path_relative].count(needle)

        if count != 1:
            raise AssertionError(
                "%s wants to replace text occurring once in %s and found it %d times; the mutation is "
                "stale against the source it claims to be about -- needle=%r"
                % (mutation["label"], path_relative, count, needle)
            )

        working[path_relative] = working[path_relative].replace(needle, replacement)

    for path_relative, text in working.items():
        (PX4_DIR / path_relative).write_text(text, encoding="utf-8")

    return pristine


def did_not_run(text):
    """Why the suite's exit code is not evidence about the named check, or None if it is."""
    if "unittest.loader._FailedTest" in text:
        return "unittest could not resolve the named check, so no check executed"

    if "has no attribute" in text:
        return ("unittest resolved the name against __main__ and found nothing, so no check "
                "executed")

    if "Ran 0 tests" in text:
        return "the suite ran zero tests"

    return None


def failed_checks_in(text):
    """The names of the checks that went false, read back out of the harness the suite ran.

    Three shapes, and each is anchored where it is emitted rather than matched loosely, for the reason
    round 2's version of this function records: a traceback echoes the source line that raised, so a
    loose match parses a message template as its own failure.

      * `CHECK <name> FAIL` -- the two compiled harnesses, one line per failed claim;
      * `AssertionError: False is not true : <name>: <reason>` -- the Commander harness's per-claim
        assertion;
      * `... checks failed: ['<name>', ...]` -- the binding harness and the differential suite collect
        their failures and assert the aggregate.
    """
    names = set()

    for line in text.splitlines():
        stripped = line.strip()

        if stripped.startswith("CHECK ") and stripped.endswith(" FAIL"):
            names.add(stripped.split()[1])

        marker = "AssertionError: False is not true : "

        if stripped.startswith(marker):
            claim = stripped[len(marker):]
            name = claim.split(":", 1)[0].strip()

            if name:
                names.add(name)

        marker = "checks failed:"

        if marker in stripped:
            body = stripped.split(marker, 1)[1].strip()

            if body.startswith("[") and body.endswith("]"):
                inner = body[1:-1]
                names.update(part.strip().strip("'\"") for part in inner.split(",") if part.strip())

    return sorted(names)


def main():
    paths = sorted({edit[0] for mutation in MUTATIONS for edit in mutation["edits"]})
    pristine = {relative: sha256(PX4_DIR / relative) for relative in paths}
    report = []
    problems = []

    for mutation in MUTATIONS:
        lines = [
            "mutation: %s (finding %s)" % (mutation["label"], mutation["finding"]),
            "means:    %s" % mutation["means"],
            "",
        ]

        for path_relative, needle, replacement in mutation["edits"]:
            lines.append("file:     %s" % path_relative)
            lines.append("before:   sha256=%s" % pristine[path_relative])
            lines.append("replaced: %r" % needle)
            lines.append("with:     %r" % replacement)
            lines.append("")

        observed_failures = set()
        applied_at = time.time()
        originals = {}

        try:
            originals = apply_edits(mutation)

            if mutation.get("functional"):
                code, build_output = build()
                lines.append("build:    exit=%d" % code)
                lines.append(build_output.strip())
                lines.append("")

                binary_rebuilt = BINARY.is_file() and BINARY.stat().st_mtime >= applied_at - 2

                if code != 0 or not binary_rebuilt:
                    problems.append(
                        "%s produced no evidence: build exit=%d, binary rebuilt=%s"
                        % (mutation["label"], code, binary_rebuilt))
                    lines.append("evidence: VOID -- the fixture was not rebuilt from the mutant, so no "
                                 "scenario result below is about the mutation")
                    lines.append("")

                else:
                    for scenario in ALL_SCENARIOS:
                        scenario_code, output = run_fixture_scenario(scenario)
                        lines.append("scenario: %s exit=%d" % (scenario, scenario_code))
                        lines.extend("    %s" % line for line in output.strip().splitlines()
                                     if "Failure" in line or "Expected" in line
                                     or "[  FAILED  ]" in line or "error:" in line
                                     or "timed out" in line)
                        lines.append("")

                        if scenario_code != 0:
                            observed_failures.add(scenario)

            if mutation.get("commander_harness"):
                code, output = run_suite_check(COMMANDER_HARNESS_SUITE, COMMANDER_HARNESS_CHECK)
                lines.append("suite:    %s %s exit=%d" % (COMMANDER_HARNESS_SUITE,
                                                          COMMANDER_HARNESS_CHECK, code))
                lines.extend("    %s" % line for line in output.strip().splitlines()
                             if "CHECK " in line or "AssertionError" in line
                             or "Failed" in line or "failed" in line or "FAILED" in line)
                lines.append("")
                found = failed_checks_in(output)
                lines.append("checks that went false: %s" % (", ".join(found) or "(none reported)"))
                lines.append("")
                observed_failures.update(found)
                never_ran = did_not_run(output)

                if never_ran is not None:
                    problems.append("%s: the Commander harness never ran -- %s, so its exit code (%d) "
                                    "is not evidence about the mutation"
                                    % (mutation["label"], never_ran, code))
                    lines.append("ran:      NO -- %s" % never_ran)

            if mutation.get("binding"):
                code, output = run_suite_check(BINDING_SUITE, BINDING_CHECK)
                lines.append("suite:    %s %s exit=%d" % (BINDING_SUITE, BINDING_CHECK, code))
                lines.extend("    %s" % line for line in output.strip().splitlines()
                             if "CHECK " in line or "AssertionError" in line
                             or "Failed" in line or "failed" in line or "FAILED" in line)
                lines.append("")
                found = failed_checks_in(output)
                lines.append("checks that went false: %s" % (", ".join(found) or "(none reported)"))
                lines.append("")
                observed_failures.update(found)
                never_ran = did_not_run(output)

                if never_ran is not None:
                    problems.append("%s: the binding harness never ran -- %s, so its exit code (%d) is "
                                    "not evidence about the mutation"
                                    % (mutation["label"], never_ran, code))
                    lines.append("ran:      NO -- %s" % never_ran)

        finally:
            for path_relative, original in originals.items():
                (PX4_DIR / path_relative).write_text(original, encoding="utf-8")

        for path_relative in {edit[0] for edit in mutation["edits"]}:
            restored = sha256(PX4_DIR / path_relative)

            if restored != pristine[path_relative]:
                problems.append("%s: restore of %s did not verify (want %s, got %s)"
                                % (mutation["label"], path_relative, pristine[path_relative], restored))
                lines.append("restore:  FAILED %s sha256=%s (want %s)"
                             % (path_relative, restored, pristine[path_relative]))

            else:
                lines.append("restore:  %s sha256=%s (verified)" % (path_relative, restored))

        for check in mutation["must_fail"]:
            if check not in observed_failures:
                problems.append("%s: %s stayed green under the mutation"
                                % (mutation["label"], check))
                lines.append("teeth:    NO -- %s passed with the decision removed" % check)

        for check in mutation.get("must_stay_green", ()):
            if check in observed_failures:
                problems.append(
                    "%s: %s also went red, so the mutation does not isolate the half of the decision "
                    "the finding is about" % (mutation["label"], check))
                lines.append("isolation: NO -- %s also went red" % check)

        lines.append("")
        report.append("\n".join(lines))
        (EVIDENCE_DIR / ("%s.stdout.txt" % mutation["label"])).write_text(
            "\n".join(lines) + "\n", encoding="utf-8")

    # Rebuild from the restored source and run both wrappers, so the tree left behind is the delivered
    # revision and it is green on it.
    code, build_output = build()
    final_lines = ["after the restores: build exit=%d" % code, build_output.strip(), ""]

    if code != 0:
        problems.append("the rebuild from the restored source failed")

    for relative, expected in pristine.items():
        if sha256(PX4_DIR / relative) != expected:
            problems.append("%s is not the pre-mutation revision after the restores" % relative)

    for suite, method in ((COMMANDER_HARNESS_SUITE, COMMANDER_HARNESS_CHECK), (BINDING_SUITE, BINDING_CHECK)):
        wrapper_code, wrapper_output = run_suite_check(suite, method)
        final_lines.append("%s %s: exit=%d" % (suite, method, wrapper_code))
        final_lines.extend("    %s" % line for line in wrapper_output.strip().splitlines()[-4:])

        if wrapper_code != 0:
            problems.append("%s is not green after the restores" % suite)

    report.append("\n".join(final_lines))

    verdict = ["", "=" * 78]

    if problems:
        verdict.append("PROBLEMS:")
        verdict.extend("  - %s" % problem for problem in problems)

    else:
        verdict.append("every mutation was noticed by the check it names, the isolation held, and the "
                       "tree is restored and green")

    summary = "\n\n".join(report) + "\n" + "\n".join(verdict) + "\n"
    (EVIDENCE_DIR / "mutation_evidence_rework_round3.stdout.txt").write_text(summary, encoding="utf-8")
    print(summary)

    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())

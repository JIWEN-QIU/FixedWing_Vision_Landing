#!/usr/bin/env python3
"""Fixed Phase 5 verification gate (Goal G001).

Authority: the approved Phase 5 handoff plus the operator addendum
`.omx/plans/phase5-g001-baseline-waiver-20260929.md`.

What this gate does:

* Runs the applicable existing PX4 and ROS automated test entrypoints, recording the exact
  cwd and argv, the process exit code, and the complete raw stdout and stderr byte streams
  with a separate SHA-256 for each.
* Fails closed when Phase 5-specific automated tests are absent. Existing top-level Python
  tests alone can never satisfy this gate.
* Never starts SITL, Gazebo, roscore, roslaunch, or any real-aircraft action.
* Classifies exactly three named Phase 3 kickoff-baseline failures as ``waived_baseline``
  and nothing else. The raw PX4 runner exit code is preserved and stays nonzero, and the
  three cases remain visible as waived failures in the report.
* Exposes no generic "ignore failures" switch.

Exit status: 0 only for aggregate acceptance, 1 for any rejection.

The classification and parsing stages are pure functions over already-captured bytes so that
`tests/test_g001_phase5_verifier_gate.py` can prove their behaviour deterministically without
executing any suite.
"""

from __future__ import annotations

import argparse
import datetime
import hashlib
import json
import os
import re
import signal
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

REPO_ROOT = Path(__file__).resolve().parents[1]
PX4_ROOT = REPO_ROOT / "PX4-Autopilot"

PYTHON = "/usr/bin/python3"
DEFAULT_ROS_PYTHONPATH = "/opt/ros/noetic/lib/python3/dist-packages"
DEFAULT_EVIDENCE_DIR = REPO_ROOT / "outputs" / "verify_phase5"
DEFAULT_TIMEOUT_SECONDS = 1800

# Reentrancy guard. This gate runs the repository test suites, and those suites contain the
# verifier's own deterministic tests. Without a guard, any test that invoked the gate would
# recurse without bound. The marker is set for every child process; a nested invocation refuses
# to run and exits nonzero, so the guard can only ever fail closed.
PHASE5_VERIFY_ENV_MARKER = "PHASE5_VERIFY_ACTIVE"

GAZEBO_SUBMODULE_PATH = "Tools/simulation/gazebo-classic/sitl_gazebo-classic"
# The three worktrees the approved plan asks provenance for. They are separate git repositories
# stacked as submodules, so a status listing taken in one of them says nothing about the others.
GAZEBO_ROOT = PX4_ROOT / GAZEBO_SUBMODULE_PATH
PHASE3_MODEL_DIR = PX4_ROOT / GAZEBO_SUBMODULE_PATH / "models" / "phase3_steerable_plane"

PHASE3_STATE_TEST = PX4_ROOT / "test" / "phase3_ground_alignment_state_test.py"
PHASE3_SDF = PHASE3_MODEL_DIR / "phase3_steerable_plane.sdf"
PHASE3_SDF_LAST_GENERATED = PHASE3_MODEL_DIR / "phase3_steerable_plane.sdf.last_generated"

# --------------------------------------------------------------------------------------------
# Continuing-waiver fingerprint.
#
# Reviewed values transcribed from `.omx/plans/phase5-g001-baseline-waiver-20260929.md`. The
# addendum states that if this fingerprint changes without renewed review the exception does
# not apply and verification fails. Project/PX4 HEAD and dirty state are deliberately NOT part
# of the fingerprint: they are kickoff provenance, not freeze points for later Phase 5 work.
# --------------------------------------------------------------------------------------------
REVIEWED_WAIVER_FINGERPRINT: Dict[str, str] = {
    "phase3_state_test_sha256": "9dc5f72e23002bcb4a9dd313b0ad2098ff46a2d0199add9bc35c2d3df53e9aab",
    "phase3_sdf_sha256": "833e52ef4b7f76b7dfe272445f27af248862640b0a6ae501465a183ed6449df3",
    "phase3_sdf_last_generated_sha256": "833e52ef4b7f76b7dfe272445f27af248862640b0a6ae501465a183ed6449df3",
    "gazebo_submodule_revision": "8b972f4360f4db8327932ee134383baa6b15dd2c",
}

# Kickoff provenance recorded by the addendum. Compared against the live checkout and reported,
# but never used to gate acceptance.
KICKOFF_PROVENANCE: Dict[str, str] = {
    "project_head": "3fa2d9e82100cd49e5d5db4fdf486d654f532761",
    "px4_head": "d2da5c6aff70c98deca17329032f42747dd1a791",
    "gazebo_submodule_revision": "8b972f4360f4db8327932ee134383baa6b15dd2c",
}


# --------------------------------------------------------------------------------------------
# Entrypoints
# --------------------------------------------------------------------------------------------


@dataclass(frozen=True)
class Entrypoint:
    """One fixed, auditable test invocation. cwd + argv are the recorded command."""

    name: str
    cwd: Path
    argv: Tuple[str, ...]
    covers: str
    # The Phase 3 kickoff-baseline suite is the only entrypoint whose nonzero exit may be
    # classified as waived_baseline; every other entrypoint must exit 0.
    baseline_waiver_eligible: bool = False


def build_entrypoints(python: str = PYTHON) -> Tuple[Entrypoint, ...]:
    """The fixed final verification command set.

    Derived from the G001 inventory of existing PX4 and ROS entrypoints. Every entrypoint is a
    pure host-side Python suite; none of them launches SITL, Gazebo, roscore, or roslaunch
    (guarded by :func:`assert_no_sitl_entrypoints`).
    """
    discover = ("-m", "unittest", "discover", "-p", "test_*.py")
    ros_ws = REPO_ROOT / "ros_ws" / "src"
    return (
        Entrypoint(
            name="px4_phase3_ground_alignment_state",
            cwd=PX4_ROOT,
            argv=(python, "test/phase3_ground_alignment_state_test.py"),
            covers="Phase 3 PX4 static host contract checks over GroundAlignment, "
            "fw_mode_manager, attitude control, MAVLink, msg and the Phase 3 SDF triad.",
            baseline_waiver_eligible=True,
        ),
        Entrypoint(
            name="px4_phase3_ground_alignment_protocol",
            cwd=PX4_ROOT,
            argv=(python, "test/phase3_ground_alignment_protocol_test.py"),
            covers="Phase 3 ground-alignment MAVLink protocol/round-trip contract.",
        ),
        Entrypoint(
            name="ros_runway_state_estimator",
            cwd=ros_ws / "runway_state_estimator",
            argv=(python,) + discover + ("-s", "tests"),
            covers="RunwayState contract: freshness, stability, validity, edge risk.",
        ),
        Entrypoint(
            name="ros_fixedwing_visual_guidance",
            cwd=ros_ws / "fixedwing_visual_guidance",
            argv=(python,) + discover + ("-s", "tests"),
            covers="GuidanceCommand contract and heading controller.",
        ),
        Entrypoint(
            name="ros_px4_interface",
            cwd=ros_ws / "px4_interface",
            argv=(python,) + discover + ("-s", "tests"),
            covers="ROS-to-MAVLink bridge, semantic adapter and custom messages.",
        ),
        Entrypoint(
            name="ros_runway_vision",
            cwd=ros_ws / "runway_vision",
            argv=(python,) + discover + ("-s", "tests"),
            covers="Runway vision inference and centreline selection contracts.",
        ),
        Entrypoint(
            name="ros_bringup",
            cwd=ros_ws / "bringup",
            argv=(python,) + discover + ("-s", "test"),
            covers="Bringup evidence recorders and Phase 3/4 launch wiring.",
        ),
        Entrypoint(
            name="repo_tests",
            cwd=REPO_ROOT,
            argv=(python,) + discover + ("-s", "tests"),
            covers="Top-level Phase 1-4 contract, separation and SITL wiring suites.",
        ),
        Entrypoint(
            name="repo_scripts_tests",
            cwd=REPO_ROOT,
            argv=(python,) + discover + ("-s", "scripts/tests"),
            covers="Phase 4 native takeoff automation contract suites.",
        ),
    )


# Markers that would indicate a configured entrypoint launches a simulator. The verifier must
# never include such a command; SITL acceptance is a separate operator-owned activity.
SITL_HAZARD_MARKERS: Tuple[str, ...] = (
    ".launch",
    ".test",  # PX4 rostest scenario files, e.g. test/mavros_posix_tests_missions.test
    "rostest",
    "roslaunch",
    "roscore",
    "rosbag",
    "gazebo",
    "mavros",
    "mavsdk",
    # The bare token is what actually covers the space. The specific spellings that follow are
    # kept because their violation messages are more precise, but a screen that knows only them is
    # defeated by any other arrangement of the same four letters: a Phase 5 module named
    # `tests/test_phase5_sitl_e2e.py` matched none of them, satisfied both Phase 5 discovery
    # rules, and would have been executed by the gate it was supposed to be screened out of.
    "sitl",
    "px4_sitl",
    "make px4",
    "run.sh",
    "auto_sitl_test",
    "native_sdf_recovery",
    "sitl_run",
    # Launch entrypoints that actually exist in this repository. `run.sh` and
    # `run_stock_reference.sh` are the documented SITL launchers, `scripts/auto_sitl_test.py` and
    # `scripts/native_sdf_recovery_run.py` are the automated conductors, and the
    # `native_sdf_recovery_gazebo_*` recorders attach to a running simulator.
    "run_stock_reference",
    "auto_sitl",
    "sitl_run.sh",
    "gazebo-classic",
)


def assert_no_sitl_entrypoints(entrypoints: Sequence[Entrypoint]) -> List[str]:
    """Return violation strings for any entrypoint that could start a simulator.

    An empty list means the command set is SITL-free.
    """
    violations: List[str] = []
    for entrypoint in entrypoints:
        haystack = " ".join((str(entrypoint.cwd),) + tuple(entrypoint.argv)).lower()
        for marker in SITL_HAZARD_MARKERS:
            if marker in haystack:
                violations.append(f"{entrypoint.name}: argv/cwd contains SITL hazard marker {marker!r}")
    return violations


# --------------------------------------------------------------------------------------------
# Phase 5-specific test discovery
# --------------------------------------------------------------------------------------------

# The G001 verifier's own deterministic self-test. It exercises the verifier, not the Phase 5
# feature, so it must never be counted as Phase 5 coverage.
VERIFIER_SELF_TEST_BASENAME = "test_g001_phase5_verifier_gate.py"

# A Phase 5 test module is recognised by a Phase 5 token in its filename, or by living in a
# directory named `phase5`. Both test-naming conventions used in this repository are accepted:
# the dominant `test_*.py` prefix and the `*_test.py` suffix (which an earlier attempt at this
# work used, e.g. `phase5_landing_vision_guidance_state_test.py`).
#
# Deliberately NOT matched: filenames that merely mention landing, rollout or vision. Existing
# Phase 3 files such as `test_phase3_landing_pause_contract.py` contain "landing", and matching
# them would let the gate claim Phase 5 coverage that does not exist.
PHASE5_NAME_TOKENS: Tuple[str, ...] = ("phase5", "phase_5")
PHASE5_DIRECTORY_NAME = "phase5"


def _is_test_module_name(filename: str) -> bool:
    return filename.startswith("test_") or filename.endswith("_test.py")


def phase5_discovery_rule(path: Path, root: Optional[Path] = None) -> Optional[str]:
    """Which Phase 5 discovery rule matches ``path``, or ``None`` if it is not Phase 5 coverage.

    Directory matching is scoped to the test root rather than the absolute path. Testing every
    component of an absolute path would mean that merely *checking the repository out* under a
    directory named ``phase5`` reconstitutes the rule for the whole tree — every Phase 3 and
    Phase 4 suite would suddenly count as Phase 5 coverage, and the fail-closed requirement that
    Phase 5 tests exist would be satisfied by tests that have nothing to do with Phase 5.
    """
    search_root = REPO_ROOT if root is None else root
    if path.suffix != ".py" or path.name == VERIFIER_SELF_TEST_BASENAME:
        return None
    if not _is_test_module_name(path.name):
        return None
    try:
        parts = path.relative_to(search_root).parts
    except ValueError:
        return None  # not under the tree this rule is scoped to
    if any(part == PHASE5_DIRECTORY_NAME for part in parts[:-1]):
        return "inside_phase5_directory"
    lowered = path.name.lower()
    if any(token in lowered for token in PHASE5_NAME_TOKENS):
        return "phase5_named_test_module"
    return None


def phase5_test_roots(repo_root: Path = REPO_ROOT) -> Tuple[Path, ...]:
    """Directories searched for Phase 5-specific automated tests."""
    roots: List[Path] = [
        repo_root / "tests",
        repo_root / "PX4-Autopilot" / "test",
        repo_root / "PX4-Autopilot" / "scripts" / "tests",
        repo_root / "PX4-Autopilot" / "tests",
    ]
    ros_ws = repo_root / "ros_ws" / "src"
    for package in sorted(ros_ws.iterdir()) if ros_ws.is_dir() else []:
        for candidate in (package / "tests", package / "test"):
            if candidate.is_dir():
                roots.append(candidate)
    return tuple(roots)


def discover_phase5_tests(repo_root: Path = REPO_ROOT) -> List[Dict[str, object]]:
    """Find Phase 5-specific automated test modules under the Phase 5 test roots.

    The rule is deliberately narrow so that no pre-existing Phase 3/Phase 4 test can satisfy it:
    "Phase 5 tests are present" must never be claimable by the existing suites. Each module is
    run by path, so no collection pattern has to be guessed.
    """
    found: Dict[str, Dict[str, object]] = {}
    for root in phase5_test_roots(repo_root):
        if not root.is_dir():
            continue
        for path in sorted(root.rglob("*.py")):
            rule = phase5_discovery_rule(path, root)
            if rule is None:
                continue
            resolved = str(path.resolve())
            found[resolved] = {
                "path": resolved,
                "directory": str(path.parent),
                "relpath": str(path.relative_to(repo_root)),
                "rule": rule,
            }
    return [found[key] for key in sorted(found)]


# --------------------------------------------------------------------------------------------
# unittest output parsing
# --------------------------------------------------------------------------------------------

BLOCK_SEPARATOR = "=" * 70
RAN_RE = re.compile(r"^Ran (\d+) tests? in ", re.MULTILINE)
TEST_ID_RE = re.compile(r"^(FAIL|ERROR): (\S+) \((\S+)\)\s*$", re.MULTILINE)
SUMMARY_LINE_RE = re.compile(r"^(OK|FAILED)(?: \(([^)]*)\))?$")


@dataclass(frozen=True)
class UnittestSummary:
    """Structured view of one unittest run's stderr stream."""

    ran: int
    failures: int
    errors: int
    skips: int
    failing_ids: Tuple[str, ...]
    error_ids: Tuple[str, ...]
    outcome: str  # "OK" or "FAILED"
    unexpected_keys: Tuple[str, ...]

    @property
    def is_clean(self) -> bool:
        return self.outcome == "OK" and self.failures == 0 and self.errors == 0

    def as_dict(self) -> Dict[str, object]:
        return {
            "ran": self.ran,
            "failures": self.failures,
            "errors": self.errors,
            "skips": self.skips,
            "outcome": self.outcome,
            "failing_ids": list(self.failing_ids),
            "error_ids": list(self.error_ids),
            "unexpected_summary_keys": list(self.unexpected_keys),
        }


def count_block_headers(stderr_text: str) -> Tuple[int, int]:
    """Count ``FAIL:``/``ERROR:`` block headers at column 0, tolerating malformed headers.

    Deliberately looser than :func:`split_failure_blocks`: it matches on the header prefix alone
    and does not require the ``(class)`` suffix. Both real unittest headers and damaged ones are
    therefore counted, which is what lets the caller detect a block that parsing would drop.
    """
    fail_headers = len(re.findall(r"(?m)^FAIL: ", stderr_text))
    error_headers = len(re.findall(r"(?m)^ERROR: ", stderr_text))
    return fail_headers, error_headers


def split_failure_blocks(stderr_text: str) -> Dict[str, str]:
    """Map failing test id -> its traceback block text.

    Blocks are separated by unittest's 70-character ``=`` rule. The traceback text is exactly
    what carries the semantic assertion evidence used for baseline classification.
    """
    blocks: Dict[str, str] = {}
    for chunk in stderr_text.split(f"\n{BLOCK_SEPARATOR}\n"):
        match = re.match(r"\s*(FAIL|ERROR): (\S+) \((\S+)\)", chunk)
        if match:
            blocks[match.group(2)] = chunk
    return blocks


def parse_unittest_output(stderr_bytes: bytes) -> Optional[UnittestSummary]:
    """Parse a unittest stderr stream, or return ``None`` if it is incomplete/truncated.

    A complete unittest stream always ends with ``OK`` or ``FAILED (...)`` and contains a
    ``Ran N tests`` line. Missing either means the run was truncated or crashed, which the
    addendum requires us to treat as a hard failure rather than an absence of failures.
    """
    text = stderr_bytes.decode("utf-8", errors="replace")

    ran_match = RAN_RE.search(text)
    if ran_match is None:
        return None

    trailing = [line.strip() for line in text.splitlines() if line.strip()]
    if not trailing:
        return None
    summary_match = SUMMARY_LINE_RE.match(trailing[-1])
    if summary_match is None:
        return None

    outcome = summary_match.group(1)
    counts: Dict[str, int] = {}
    unexpected: List[str] = []
    raw_counts = summary_match.group(2)
    if raw_counts:
        for item in raw_counts.split(","):
            item = item.strip()
            if not item:
                continue
            if "=" not in item:
                unexpected.append(item)
                continue
            key, _, value = item.partition("=")
            key = key.strip()
            try:
                parsed_value = int(value.strip())
            except ValueError:
                unexpected.append(item)
                continue
            # "expected failures" / "unexpected successes" are their own keys upstream; any key
            # outside the reviewed three is drift and must be surfaced.
            if key not in ("failures", "errors", "skipped"):
                unexpected.append(item)
                continue
            counts[key] = parsed_value

    failing_ids: List[str] = []
    error_ids: List[str] = []
    for kind, test_id, _qualified in TEST_ID_RE.findall(text):
        if kind == "FAIL":
            failing_ids.append(test_id)
        else:
            error_ids.append(test_id)

    return UnittestSummary(
        ran=int(ran_match.group(1)),
        failures=counts.get("failures", 0),
        errors=counts.get("errors", 0),
        skips=counts.get("skipped", 0),
        failing_ids=tuple(sorted(set(failing_ids))),
        error_ids=tuple(sorted(set(error_ids))),
        outcome=outcome,
        unexpected_keys=tuple(unexpected),
    )


# --------------------------------------------------------------------------------------------
# Waived baseline signatures
# --------------------------------------------------------------------------------------------


def unittest_outcome_contradiction(summary: UnittestSummary) -> Optional[str]:
    """Return a reason when the summary line contradicts the counts it carries, else ``None``.

    ``unittest`` writes ``OK`` only when nothing failed and ``FAILED (...)`` only when something
    did, so a stream that says one thing while counting the other is self-contradictory —
    truncated, edited, or emitted by something that is not unittest at all. Both directions were
    real false accepts without this check:

    * the Phase 3 stream rewritten to end in ``OK (failures=3)`` was still classified as the
      reviewed baseline, because every other check only ever looked at the counts; and
    * an ordinary suite whose last line is a bare ``FAILED`` — failures=0, errors=0 — was accepted
      as *passing*, which is the more dangerous direction: a failing run reported as a green one.

    The counts were already reconciled against the raw ``FAIL:``/``ERROR:`` block headers on the
    baseline path; this reconciles them against the outcome the stream itself declares.
    """
    if summary.outcome == "OK" and (summary.failures or summary.errors):
        return (
            "unittest_outcome_contradiction: the summary line reports OK while the same line "
            f"counts failures={summary.failures} errors={summary.errors}"
        )
    if summary.outcome == "FAILED" and not summary.failures and not summary.errors:
        return (
            "unittest_outcome_contradiction: the summary line reports FAILED while the same line "
            "counts no failures and no errors"
        )
    return None


@dataclass(frozen=True)
class WaivedSignature:
    """One reviewed Phase 3 kickoff-baseline failure.

    ``assertion_token`` is the exact ``AssertionError`` message prefix produced by the reviewed
    assertion; ``required_evidence`` are substrings that must be present in the same traceback
    block. Together they pin the failure to the reviewed semantic cause rather than to the test
    name alone, so a differently-caused failure under the same name is rejected.
    """

    test_id: str
    source_relpath: str
    line_number: int
    assertion_token: str
    required_evidence: Tuple[str, ...]
    classification_reason: str


WAIVED_SIGNATURES: Tuple[WaivedSignature, ...] = (
    WaivedSignature(
        test_id="test_front_contact_plane_matches_the_measured_rear_contact_depth",
        source_relpath="test/phase3_ground_alignment_state_test.py",
        line_number=120,
        assertion_token="'<max_contacts>8</max_contacts>' not found in",
        required_evidence=(
            "<collision name='front_wheel_collision'>",
            "<max_contacts>1</max_contacts>",
            "<min_depth>0.005</min_depth>",
        ),
        classification_reason=(
            "front_collision carries <max_contacts>1</max_contacts> and <min_depth>0.005</min_depth>, "
            "so the reviewed assertion for <max_contacts>8</max_contacts> at line 120 fails "
            "(operator_addendum item 1)."
        ),
    ),
    WaivedSignature(
        test_id="test_front_steer_mapping_preserves_the_verified_phase3_sign",
        source_relpath="test/phase3_ground_alignment_state_test.py",
        line_number=115,
        assertion_token="'<input_scaling>0.60</input_scaling>' not found in",
        required_evidence=("<input_scaling>-0.75</input_scaling>",),
        classification_reason=(
            "the front_steer channel's actual <input_scaling> is -0.75, so the reviewed assertion "
            "for <input_scaling>0.60</input_scaling> at line 115 fails (operator_addendum item 2)."
        ),
    ),
    WaivedSignature(
        test_id="test_phase4_passive_trace_is_built_and_sdf_is_synchronized",
        source_relpath="test/phase3_ground_alignment_state_test.py",
        line_number=109,
        assertion_token="'frontWheelLink' not found in",
        required_evidence=(),
        classification_reason=(
            "the reviewed self.assertIn(token, sdf) iteration fails for the exact token "
            "'frontWheelLink' at line 109; this is not a general waiver for other missing SDF "
            "symbols or different assertions (operator_addendum item 3)."
        ),
    ),
)

REVIEWED_BASELINE_COUNTS = {"ran": 27, "failures": 3, "errors": 0, "skips": 0}

# Reviewed test-count floors for the fixed entrypoints, as measured on the frozen revision. A
# suite that silently collects far fewer tests than it did at review time is a *missing tests*
# failure, not a pass. `unittest discover` reports whatever the truncated run managed to print, so
# a module that terminates the process during collection (or a discovery root that quietly stops
# matching) can leave a 132-test suite reporting `Ran 1 test ... OK` and exiting 0 -- observed
# while probing this gate. Parse-level guards do not see it, because the stream is internally
# consistent and the exit code is the success code.
#
# Floors are lower bounds: adding tests keeps the gate green, removing any trips it and requires
# review. The Phase 3 baseline entrypoint is pinned exactly by REVIEWED_BASELINE_COUNTS before its
# floor is ever consulted; its entry here is for table completeness.
REVIEWED_MINIMUM_TESTS: Dict[str, int] = {
    "px4_phase3_ground_alignment_state": 27,
    "px4_phase3_ground_alignment_protocol": 4,
    "ros_runway_state_estimator": 18,
    "ros_fixedwing_visual_guidance": 20,
    "ros_px4_interface": 27,
    "ros_runway_vision": 7,
    "ros_bringup": 14,
    "repo_tests": 155,
    "repo_scripts_tests": 187,
}

CLASSIFICATION_WAIVED = "waived_baseline"
CLASSIFICATION_REJECTED = "rejected"

# Rejection reason raised when no Phase 5-specific automated test module exists. Acceptance
# criterion 2 hinges on this: the gate must fail closed rather than pass on existing top-level
# Python tests alone.
PHASE5_ABSENT_REASON_PREFIX = "phase5_tests_absent:"


def classify_phase3_baseline_suite(
    *,
    stderr_bytes: bytes,
    exit_code: Optional[int],
    fingerprint_matches: bool,
) -> Dict[str, object]:
    """Classify the Phase 3 static suite as exactly the reviewed baseline, or reject it.

    Returns ``{"classification", "reasons", "parsed", "waived_ids"}``. There is no "clean"
    outcome: the addendum requires that any drift — including the failures disappearing — makes
    the exception inapplicable, so the only accepted result is the reviewed one.
    """
    reasons: List[str] = []
    summary = parse_unittest_output(stderr_bytes)
    if summary is None:
        return {
            "classification": CLASSIFICATION_REJECTED,
            "reasons": ["output_incomplete_or_truncated: no parseable unittest summary in stderr"],
            "parsed": None,
            "waived_ids": [],
        }

    contradiction = unittest_outcome_contradiction(summary)
    if contradiction:
        reasons.append(contradiction)

    if not fingerprint_matches:
        reasons.append("continuing_waiver_fingerprint_changed")

    # The reviewed baseline is a *nonzero* exit. A zero exit means the suite no longer reports
    # the three reviewed failures, so the exception has nothing left to waive. Checked here
    # rather than by the caller so the raw exit code is part of the same reviewed verdict.
    if exit_code == 0:
        reasons.append(
            "raw_exit_code_drift: the Phase 3 baseline suite exited 0, which is not the reviewed baseline"
        )

    observed_counts = {
        "ran": summary.ran,
        "failures": summary.failures,
        "errors": summary.errors,
        "skips": summary.skips,
    }
    if observed_counts != REVIEWED_BASELINE_COUNTS:
        reasons.append(
            "baseline_counts_drift: observed "
            f"{observed_counts} but the reviewed baseline is {REVIEWED_BASELINE_COUNTS}"
        )

    expected_ids = {signature.test_id for signature in WAIVED_SIGNATURES}
    observed_ids = set(summary.failing_ids)
    if observed_ids != expected_ids:
        reasons.append(
            "baseline_failure_set_drift: observed "
            f"{sorted(observed_ids)} but the reviewed set is {sorted(expected_ids)}"
        )
    if summary.errors or summary.error_ids:
        # Both the summary count and the individual ERROR blocks are checked: a run whose count
        # and blocks disagree is itself evidence of a malformed or partially captured stream.
        reasons.append(
            f"unexpected_errors: count={summary.errors} ids={list(summary.error_ids)}"
        )
    if summary.skips:
        reasons.append(f"unexpected_skips: {summary.skips}")
    if summary.unexpected_keys:
        reasons.append(f"unexpected_summary_keys: {list(summary.unexpected_keys)}")

    text = stderr_bytes.decode("utf-8", errors="replace")
    fail_headers, error_headers = count_block_headers(text)
    if fail_headers != summary.failures or error_headers != summary.errors:
        # Counts alone are not enough. `split_failure_blocks` only recognises well-formed
        # `FAIL: id (class)` headers, so a block that is malformed, truncated mid-header, or
        # injected is invisible to every check above while still being a genuine second failure.
        # Requiring the raw header count to agree with the summary closes that seam.
        reasons.append(
            "baseline_block_count_mismatch: the stream carries "
            f"{fail_headers} FAIL and {error_headers} ERROR block headers but its summary claims "
            f"failures={summary.failures} errors={summary.errors}; an unaccounted block means the "
            "stream is malformed, truncated, or tampered with"
        )

    blocks = split_failure_blocks(text)
    for signature in WAIVED_SIGNATURES:
        block = blocks.get(signature.test_id)
        if block is None:
            reasons.append(f"baseline_signature_drift: no traceback block for {signature.test_id}")
            continue
        location = f'File "{signature.source_relpath}", line {signature.line_number}, in {signature.test_id}'
        if location not in block:
            reasons.append(f"baseline_signature_drift: {signature.test_id} did not fail at {location}")
        if signature.assertion_token not in block:
            reasons.append(
                f"baseline_signature_drift: {signature.test_id} lacks reviewed assertion "
                f"{signature.assertion_token!r}"
            )
        for evidence in signature.required_evidence:
            if evidence not in block:
                reasons.append(
                    f"baseline_signature_drift: {signature.test_id} lacks reviewed evidence {evidence!r}"
                )

    if reasons:
        return {
            "classification": CLASSIFICATION_REJECTED,
            "reasons": reasons,
            "parsed": summary.as_dict(),
            "waived_ids": [],
        }
    return {
        "classification": CLASSIFICATION_WAIVED,
        "reasons": [signature.classification_reason for signature in WAIVED_SIGNATURES],
        "parsed": summary.as_dict(),
        "waived_ids": sorted(expected_ids),
    }


# --------------------------------------------------------------------------------------------
# Execution helpers
# --------------------------------------------------------------------------------------------


def sha256_bytes(payload: bytes) -> str:
    return hashlib.sha256(payload).hexdigest()


def sha256_file(path: Path) -> Optional[str]:
    try:
        return sha256_bytes(path.read_bytes())
    except OSError:
        return None


def run_git(args: Sequence[str], cwd: Path) -> Optional[str]:
    try:
        completed = subprocess.run(
            ["git"] + list(args), cwd=str(cwd), capture_output=True, text=True, timeout=120
        )
    except (OSError, subprocess.SubprocessError):
        return None
    if completed.returncode != 0:
        return None
    return completed.stdout.strip()


def observed_gazebo_submodule_revision() -> Optional[str]:
    """Revision of the Gazebo-classic submodule that owns the Phase 3 SDF triad.

    Returns ``None`` when the submodule is not registered or not checked out. There is
    deliberately no fallback to the enclosing PX4 repository's HEAD: that would report PX4's own
    commit as the submodule revision, which is a different repository and a different value.
    Reporting a plausible-looking wrong hash is worse than reporting none, since the fingerprint
    comparison is what makes the mismatch visible. ``None`` simply fails the comparison.
    """
    status = run_git(["submodule", "status", "--", GAZEBO_SUBMODULE_PATH], PX4_ROOT)
    if not status:
        return None
    fields = status.lstrip("+- ").split()
    return fields[0] if fields else None


def observed_dirty_state(root: Path = REPO_ROOT) -> Dict[str, object]:
    """Kickoff provenance for one worktree: the dirty listing itself, not merely how many entries.

    ``root`` is required to be the worktree of interest, because the project, PX4 and Gazebo are
    three separate repositories. A listing taken in the outer project reports each submodule as a
    single ``modified content`` line and says nothing about what changed inside it, so the inner
    worktrees have to be asked directly.

    Deliberately excluded from the continuing-waiver fingerprint — the addendum makes dirty state
    provenance, not a freeze point, so later Phase 5 work may dirty the tree further.
    """
    porcelain = run_git(["status", "--porcelain"], root)
    if porcelain is None:
        return {"available": False, "entries": [], "sha256": None, "entry_count": None}
    lines = [line for line in porcelain.splitlines() if line.strip()]
    return {
        "available": True,
        "entry_count": len(lines),
        "sha256": hashlib.sha256(("\n".join(lines) + "\n").encode("utf-8")).hexdigest(),
        "entries": lines,
    }


def observed_dirty_state_by_worktree(project: Optional[Dict[str, object]] = None) -> Dict[str, object]:
    """Dirty state for each of the three worktrees the plan names, recorded separately.

    ``project`` lets the caller pass an already-collected listing rather than paying for the same
    ``git status`` twice.
    """
    return {
        "project": observed_dirty_state(REPO_ROOT) if project is None else project,
        "px4": observed_dirty_state(PX4_ROOT),
        "gazebo": observed_dirty_state(GAZEBO_ROOT),
    }


def compute_waiver_fingerprint() -> Dict[str, Optional[str]]:
    return {
        "phase3_state_test_sha256": sha256_file(PHASE3_STATE_TEST),
        "phase3_sdf_sha256": sha256_file(PHASE3_SDF),
        "phase3_sdf_last_generated_sha256": sha256_file(PHASE3_SDF_LAST_GENERATED),
        "gazebo_submodule_revision": observed_gazebo_submodule_revision(),
    }


def fingerprint_matches(fingerprint: Dict[str, Optional[str]]) -> bool:
    """True only if the observed fingerprint is exactly the reviewed one.

    The comparison is an exact set match in both directions. Checking only that the reviewed keys
    agree would let an unreviewed component be added to the fingerprint — silently widening what
    the continuing waiver is pinned to — while every reviewed value still matched.
    """
    if set(fingerprint) != set(REVIEWED_WAIVER_FINGERPRINT):
        return False
    return all(fingerprint[key] == value for key, value in REVIEWED_WAIVER_FINGERPRINT.items())


def build_environment(ros_pythonpath: str) -> Dict[str, str]:
    """Environment for every entrypoint.

    The ROS packages' tests transitively import ``rospy``/``roslib``, so the ROS Python path
    must be explicit. It is prepended to any inherited value; nothing is removed.
    """
    environment = os.environ.copy()
    existing = environment.get("PYTHONPATH", "")
    parts = [ros_pythonpath] + [part for part in existing.split(os.pathsep) if part and part != ros_pythonpath]
    environment["PYTHONPATH"] = os.pathsep.join(parts)
    environment["ROS_DISTRO"] = environment.get("ROS_DISTRO", "noetic")
    environment[PHASE5_VERIFY_ENV_MARKER] = "1"
    return environment


def terminate_process_group(process: subprocess.Popen) -> None:
    """Kill a timed-out child and every process it spawned.

    ``subprocess.run`` kills only the direct child. Anything that child started is reparented and
    keeps running, which for this gate would mean leaving a simulator or recorder alive after the
    verification that was supposed to be watching it already gave up.
    """
    try:
        os.killpg(os.getpgid(process.pid), signal.SIGKILL)
    except (ProcessLookupError, PermissionError, OSError):
        process.kill()
    try:
        process.wait(timeout=30)
    except subprocess.TimeoutExpired:  # pragma: no cover - SIGKILL should not be survivable
        pass


def run_entrypoint(
    entrypoint: Entrypoint,
    *,
    environment: Dict[str, str],
    timeout: float,
) -> Tuple[Dict[str, object], bytes, bytes]:
    """Run one entrypoint, preserving raw stdout/stderr bytes and the process exit code.

    Returns ``(record, stdout_bytes, stderr_bytes)``. The raw bytes are returned unmodified so
    the caller can write them to the evidence bundle and classify against exactly what the
    process emitted.
    """
    record: Dict[str, object] = {
        "name": entrypoint.name,
        "cwd": str(entrypoint.cwd),
        "argv": list(entrypoint.argv),
        "covers": entrypoint.covers,
        "baseline_waiver_eligible": entrypoint.baseline_waiver_eligible,
    }
    try:
        process = subprocess.Popen(
            list(entrypoint.argv),
            cwd=str(entrypoint.cwd),
            env=environment,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            # Own process group, so a timeout can take the whole tree down. Killing only the
            # direct child would leave anything it spawned reparented and still running -- a
            # stray simulator or recorder left behind by a timed-out gate is exactly the kind of
            # process this repository must not leak.
            start_new_session=True,
        )
    except OSError as error:
        record.update(
            {
                "exit_code": None,
                "timed_out": False,
                "stdout_bytes": 0,
                "stderr_bytes": 0,
                "stdout_sha256": sha256_bytes(b""),
                "stderr_sha256": sha256_bytes(b""),
                "streams_complete": False,
                "execution_error": f"{type(error).__name__}: {error}",
            }
        )
        return record, b"", b""

    try:
        stdout, stderr = process.communicate(timeout=timeout)
    except subprocess.TimeoutExpired as expired:
        terminate_process_group(process)
        stdout = expired.stdout or b""
        stderr = expired.stderr or b""
        record.update(
            {
                "exit_code": None,
                "timed_out": True,
                "stdout_bytes": len(stdout),
                "stderr_bytes": len(stderr),
                "stdout_sha256": sha256_bytes(stdout),
                "stderr_sha256": sha256_bytes(stderr),
                # The addendum requires complete output. What was captured before the deadline is
                # a prefix of unknown length, and a prefix must never be presented as the run's
                # raw output without saying so -- an empty prefix in particular hashes exactly
                # like a genuinely silent process.
                "streams_complete": False,
                "streams_note": (
                    "truncated prefix captured before the timeout deadline; the child's full "
                    "output was never read and the recorded hashes cover only these bytes"
                ),
                "execution_error": f"timeout after {timeout}s",
            }
        )
        return record, stdout, stderr

    record.update(
        {
            "exit_code": process.returncode,
            "timed_out": False,
            "stdout_bytes": len(stdout),
            "stderr_bytes": len(stderr),
            "stdout_sha256": sha256_bytes(stdout),
            "stderr_sha256": sha256_bytes(stderr),
            "streams_complete": True,
            "execution_error": None,
        }
    )
    return record, stdout, stderr


def write_stream(evidence_dir: Path, entrypoint_name: str, stream: str, payload: bytes) -> str:
    path = evidence_dir / f"{entrypoint_name}.{stream}.bin"
    path.write_bytes(payload)
    return path.name


# --------------------------------------------------------------------------------------------
# Aggregate evaluation
# --------------------------------------------------------------------------------------------


def evaluate_entrypoint(
    record: Dict[str, object],
    *,
    stdout: bytes,
    stderr: bytes,
    fingerprint_ok: bool,
    minimum_tests: int = 1,
    require_driver: bool = False,
) -> Dict[str, object]:
    """Decide whether one entrypoint's observed result is acceptable, with a reason.

    ``minimum_tests`` guards the sharpest false-accept hazard: ``unittest discover`` over an
    importable directory that contains no test modules exits **0** and prints ``Ran 0 tests``.
    A suite that ran nothing must never count as a suite that passed. (A *nonexistent* start
    directory is not this hazard — it raises ImportError and exits 1, which already fails.)
    This matters here because ``CLAUDE.md`` documents test commands for directories that do not
    exist in this checkout; an empty or mistyped target must fail rather than pass vacuously.

    ``require_driver`` additionally demands the independent driver evidence, for suites that run
    project test modules: the count the driver loaded and ran must agree with the summary the
    child printed, so a module cannot manufacture its own passing verdict at import time.
    """
    name = str(record["name"])
    exit_code = record.get("exit_code")
    execution_error = record.get("execution_error")

    if execution_error:
        return {"acceptable": False, "classification": CLASSIFICATION_REJECTED, "reasons": [str(execution_error)]}

    if record.get("baseline_waiver_eligible"):
        verdict = classify_phase3_baseline_suite(
            stderr_bytes=stderr, exit_code=exit_code, fingerprint_matches=fingerprint_ok
        )
        # The addendum requires the raw runner exit code to stay nonzero and the three cases to
        # remain visible; both are folded into the classification above.
        verdict["acceptable"] = verdict["classification"] == CLASSIFICATION_WAIVED
        return verdict

    if exit_code != 0:
        # Parse the stream anyway: a rejection that names what actually failed is reviewable,
        # and one that says only "exited 1" forces a reader back to the raw bytes.
        failed = parse_unittest_output(stderr)
        detail = ""
        if failed is not None:
            detail = (
                f"; it reported ran={failed.ran} failures={failed.failures} "
                f"errors={failed.errors} skips={failed.skips} failing_ids={list(failed.failing_ids)}"
            )
        return {
            "acceptable": False,
            "classification": CLASSIFICATION_REJECTED,
            "reasons": [f"nonzero_exit: {name} exited {exit_code}{detail}"],
            "parsed": failed.as_dict() if failed is not None else None,
        }
    summary = parse_unittest_output(stderr)
    if summary is None:
        return {
            "acceptable": False,
            "classification": CLASSIFICATION_REJECTED,
            "reasons": [f"output_incomplete_or_truncated: no parseable unittest summary for {name}"],
            "parsed": None,
        }
    contradiction = unittest_outcome_contradiction(summary)
    if contradiction:
        # Checked before the counts: a bare `FAILED` with no count keys reports failures=0, so the
        # count checks below would wave it straight through as a pass.
        return {
            "acceptable": False,
            "classification": CLASSIFICATION_REJECTED,
            "reasons": [f"{contradiction} ({name})"],
            "parsed": summary.as_dict(),
        }
    if summary.failures or summary.errors or summary.skips:
        # Name the category that actually tripped: a skip-only suite reported as "failures"
        # sends a reader looking for a failure that does not exist.
        kinds = [
            label
            for label, count in (("failures", summary.failures), ("errors", summary.errors), ("skips", summary.skips))
            if count
        ]
        return {
            "acceptable": False,
            "classification": CLASSIFICATION_REJECTED,
            "reasons": [
                f"unexpected_{'_and_'.join(kinds)}: {name} reported failures={summary.failures} "
                f"errors={summary.errors} skips={summary.skips}"
            ],
            "parsed": summary.as_dict(),
        }
    if summary.ran < minimum_tests:
        return {
            "acceptable": False,
            "classification": CLASSIFICATION_REJECTED,
            "reasons": [
                f"no_tests_collected: {name} ran {summary.ran} tests but at least {minimum_tests} "
                "is required; an empty suite must never count as a passing suite"
            ],
            "parsed": summary.as_dict(),
        }

    if summary.unexpected_keys:
        # The baseline path already rejects these; a summary key this gate does not understand is
        # drift wherever it appears, and silently ignoring it here would be a hole in exactly the
        # shape the gate exists to close.
        return {
            "acceptable": False,
            "classification": CLASSIFICATION_REJECTED,
            "reasons": [f"unexpected_summary_keys: {name} reported {list(summary.unexpected_keys)}"],
            "parsed": summary.as_dict(),
        }

    if require_driver:
        driver = record.get("driver_result")
        if not isinstance(driver, dict):
            return {
                "acceptable": False,
                "classification": CLASSIFICATION_REJECTED,
                "reasons": [
                    f"driver_evidence_missing: {name} produced no independent driver result, so the "
                    "reported summary cannot be corroborated and no test is proven to have run"
                ],
                "parsed": summary.as_dict(),
            }
        if driver.get("load_error"):
            return {
                "acceptable": False,
                "classification": CLASSIFICATION_REJECTED,
                "reasons": [f"driver_load_error: {name}: {driver['load_error']}"],
                "parsed": summary.as_dict(),
            }
        loaded = driver.get("loaded")
        tests_run = driver.get("tests_run")
        if not isinstance(loaded, int) or loaded < minimum_tests:
            return {
                "acceptable": False,
                "classification": CLASSIFICATION_REJECTED,
                "reasons": [
                    f"driver_loaded_no_tests: {name} loaded {loaded!r} tests but at least "
                    f"{minimum_tests} is required"
                ],
                "parsed": summary.as_dict(),
            }
        # The driver's count and the child's printed summary must describe the same run. A module
        # that writes its own "Ran N tests ... OK" at import time disagrees with the driver here.
        if tests_run != loaded or (summary.ran, summary.failures, summary.errors) != (
            tests_run,
            driver.get("failures"),
            driver.get("errors"),
        ):
            return {
                "acceptable": False,
                "classification": CLASSIFICATION_REJECTED,
                "reasons": [
                    f"driver_summary_disagreement: {name} driver saw loaded={loaded} run={tests_run} "
                    f"failures={driver.get('failures')} errors={driver.get('errors')} but the stream "
                    f"reported ran={summary.ran} failures={summary.failures} errors={summary.errors}"
                ],
                "parsed": summary.as_dict(),
            }

    return {"acceptable": True, "classification": "passed", "reasons": [], "parsed": summary.as_dict()}


# --------------------------------------------------------------------------------------------
# Main
# --------------------------------------------------------------------------------------------


def aggregate_reasons(
    *,
    entrypoint_records: Sequence[Dict[str, object]],
    phase5_modules: Sequence[Dict[str, object]],
    phase5_runs: Sequence[Dict[str, object]],
    fingerprint_ok: bool,
) -> List[str]:
    """Pure decision function: the complete list of reasons the gate must reject.

    An empty list means aggregate acceptance. Kept side-effect free so the fail-closed
    behaviour — in particular that absent Phase 5 coverage is always a rejection — is provable
    deterministically without executing any suite.
    """
    reasons: List[str] = []
    if not fingerprint_ok:
        reasons.append("continuing_waiver_fingerprint_changed")
    for record in entrypoint_records:
        verdict = record["verdict"]
        if not verdict["acceptable"]:  # type: ignore[index]
            reasons.append(f"{record['name']}: " + "; ".join(verdict["reasons"]))  # type: ignore[index]
    if not phase5_modules:
        reasons.append(
            f"{PHASE5_ABSENT_REASON_PREFIX} no Phase 5-specific automated test module was discovered, "
            "so the gate fails closed rather than passing on existing top-level Python tests"
        )
    for record in phase5_runs:
        verdict = record["verdict"]
        if not verdict["acceptable"]:  # type: ignore[index]
            reasons.append(f"{record['name']}: " + "; ".join(verdict["reasons"]))  # type: ignore[index]
    return reasons


def parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Fixed Phase 5 verification gate (G001). Fails closed; no failure-skipping options.",
    )
    parser.add_argument(
        "--evidence-dir",
        default=str(DEFAULT_EVIDENCE_DIR),
        help="Directory for the raw stdout/stderr evidence bundle and report.json.",
    )
    parser.add_argument(
        "--ros-pythonpath",
        default=DEFAULT_ROS_PYTHONPATH,
        help="ROS dist-packages path prepended to PYTHONPATH for every entrypoint.",
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=DEFAULT_TIMEOUT_SECONDS,
        help="Per-entrypoint timeout in seconds.",
    )
    return parser.parse_args(argv)


# --------------------------------------------------------------------------------------------
# Phase 5 module driver.
#
# `python -m unittest <module>` imports the module and then trusts the child's own stderr for the
# verdict. A module whose import-time code writes a synthetic unittest summary and exits 0 would
# therefore be accepted with no test ever having run. The driver removes that seam: it loads the
# tests itself, runs them, and reports the counts it observed into a separate JSON file. The
# gate requires that file to exist and to agree with the human-readable stderr stream, so the
# verdict rests on the driver's independent count rather than on text the module can emit.
# --------------------------------------------------------------------------------------------
PHASE5_DRIVER_SOURCE = r'''
import importlib.util, json, os, sys, unittest

target, result_path = sys.argv[1], sys.argv[2]
payload = {"loaded": 0, "tests_run": 0, "failures": 0, "errors": 0, "skipped": 0, "success": False}

# Loaded by file path rather than by dotted name: discovery returns paths, and a test root such
# as `PX4-Autopilot/test` is not a valid dotted module path at all. Loading by path also mirrors
# what `python -m unittest <path>` does, so import-time code still runs exactly as it would.
target = os.path.abspath(target)
for entry in (os.getcwd(), os.path.dirname(target)):
    if entry not in sys.path:
        sys.path.insert(0, entry)

try:
    spec = importlib.util.spec_from_file_location("_phase5_target_under_test", target)
    module = importlib.util.module_from_spec(spec)
    sys.modules["_phase5_target_under_test"] = module
    spec.loader.exec_module(module)
    suite = unittest.TestLoader().loadTestsFromModule(module)
    payload["loaded"] = suite.countTestCases()
except BaseException as error:
    # Includes SystemExit: a module that bails out during import must not look like a pass.
    payload["load_error"] = "%s: %s" % (type(error).__name__, error)
else:
    result = unittest.TextTestRunner(stream=sys.stderr, verbosity=1).run(suite)
    payload["tests_run"] = result.testsRun
    payload["failures"] = len(result.failures)
    payload["errors"] = len(result.errors)
    payload["skipped"] = len(result.skipped)
    payload["success"] = result.wasSuccessful()

with open(result_path, "w", encoding="utf-8") as handle:
    json.dump(payload, handle, sort_keys=True)
sys.exit(0 if payload.get("success") else 1)
'''


def read_driver_result(result_path: Path) -> Optional[Dict[str, object]]:
    """Read the driver's JSON verdict, or ``None`` if it is missing or unreadable."""
    try:
        return json.loads(result_path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


def build_report(
    *,
    entrypoints: Sequence[Entrypoint],
    environment: Dict[str, str],
    evidence_dir: Path,
    timeout: float,
    fingerprint: Dict[str, Optional[str]],
    fingerprint_ok: bool,
    now_utc: str,
) -> Dict[str, object]:
    """Run every entrypoint once and assemble the full verification report.

    Split out of :func:`main` so the report can be produced by a caller that supplies a fake
    evidence directory, while still exercising the real execution path.
    """
    project_dirty_state = observed_dirty_state(REPO_ROOT)
    dirty_state_by_worktree = observed_dirty_state_by_worktree(project_dirty_state)
    results: List[Dict[str, object]] = []
    for entrypoint in entrypoints:
        record, stdout, stderr = run_entrypoint(entrypoint, environment=environment, timeout=timeout)
        record["stdout_evidence_file"] = write_stream(evidence_dir, entrypoint.name, "stdout", stdout)
        record["stderr_evidence_file"] = write_stream(evidence_dir, entrypoint.name, "stderr", stderr)
        # Recorded on the record as well as enforced, so a reviewer can compare the floor against
        # what actually ran without having to reconstruct the table from the source.
        minimum_tests = REVIEWED_MINIMUM_TESTS.get(entrypoint.name, 1)
        record["minimum_tests"] = minimum_tests
        record["verdict"] = evaluate_entrypoint(
            record,
            stdout=stdout,
            stderr=stderr,
            fingerprint_ok=fingerprint_ok,
            minimum_tests=minimum_tests,
        )
        results.append(record)

    # Phase 5-specific coverage must exist and pass. Existing top-level tests can never satisfy it.
    phase5_modules = discover_phase5_tests()
    phase5_runs: List[Dict[str, object]] = []
    for index, module in enumerate(phase5_modules):
        spec = Entrypoint(
            name=f"phase5_{index:02d}_{Path(str(module['relpath'])).stem}",
            cwd=REPO_ROOT,
            argv=(
                PYTHON,
                "-c",
                PHASE5_DRIVER_SOURCE,
                str(module["relpath"]),
                str(evidence_dir / f"phase5_{index:02d}_{Path(str(module['relpath'])).stem}.driver.json"),
            ),
            covers="Phase 5-specific landing/rollout heading automated tests.",
        )
        # Discovered modules are executed by this gate, so they get the same SITL screening the
        # fixed entrypoints get. A Phase 5 module whose path collides with a hazard marker is
        # refused rather than run: the gate's mandate is that it never starts a simulator, and a
        # collision is exactly the case where that cannot be established from the name alone.
        #
        # Screened on the module path alone, never on `spec.argv`: the driver source is embedded
        # in that argv and mentions `unittest.TestLoader`, which lower-cases to contain the
        # ".test" marker and would flag every discovered module. Screening the module's *source*
        # instead was tried and rejected — see the hardening notes in
        # `docs/phase5_g001_verification_gate.md`; on this repository's existing test corpus it
        # refuses 12 of 26 modules, among them ordinary static wiring tests that merely name a
        # launch file, because marker presence cannot distinguish mentioning a simulator from
        # starting one.
        violations = assert_no_sitl_entrypoints(
            [Entrypoint(name=spec.name, cwd=REPO_ROOT, argv=(str(module["relpath"]),), covers=spec.covers)]
        )
        if violations:
            record: Dict[str, object] = {
                "name": spec.name,
                "cwd": str(spec.cwd),
                "argv": list(spec.argv),
                "covers": spec.covers,
                "phase5_module": module,
                "exit_code": None,
                "execution_error": "; ".join(violations),
            }
            record["verdict"] = evaluate_entrypoint(
                record, stdout=b"", stderr=b"", fingerprint_ok=fingerprint_ok, minimum_tests=1
            )
            phase5_runs.append(record)
            continue
        result_path = Path(str(spec.argv[-1]))
        record, stdout, stderr = run_entrypoint(spec, environment=environment, timeout=timeout)
        record["covers"] = spec.covers
        record["phase5_module"] = module
        record["stdout_evidence_file"] = write_stream(evidence_dir, spec.name, "stdout", stdout)
        record["stderr_evidence_file"] = write_stream(evidence_dir, spec.name, "stderr", stderr)
        record["driver_result"] = read_driver_result(result_path)
        record["verdict"] = evaluate_entrypoint(
            record,
            stdout=stdout,
            stderr=stderr,
            fingerprint_ok=fingerprint_ok,
            minimum_tests=1,
            require_driver=True,
        )
        phase5_runs.append(record)

    reasons = aggregate_reasons(
        entrypoint_records=results,
        phase5_modules=phase5_modules,
        phase5_runs=phase5_runs,
        fingerprint_ok=fingerprint_ok,
    )
    accepted = not reasons

    waived_visible = [
        {
            "entrypoint": record["name"],
            "raw_exit_code": record["exit_code"],
            "waived_failure_ids": record["verdict"]["waived_ids"],  # type: ignore[index]
            "classification_reasons": record["verdict"]["reasons"],  # type: ignore[index]
        }
        for record in results
        if record["verdict"]["classification"] == CLASSIFICATION_WAIVED  # type: ignore[index]
    ]

    return {
        "schema": "phase5_verification_report/v1",
        "generated_at_utc": now_utc,
        "sources": {
            "plan": ".omx/plans/ralplan-handoff-phase5-landing-heading-v3.json",
            "test_spec": ".omx/plans/test-spec-phase5-landing-heading.md",
            "operator_addendum": ".omx/plans/phase5-g001-baseline-waiver-20260929.md",
        },
        "environment": {
            "python": PYTHON,
            "ros_pythonpath": environment.get("PYTHONPATH", ""),
        },
        "revisions": {
            "note": "kickoff provenance only; HEAD and dirty state are not freeze points",
            "kickoff": KICKOFF_PROVENANCE,
            "observed": {
                "project_head": run_git(["rev-parse", "HEAD"], REPO_ROOT),
                "px4_head": run_git(["rev-parse", "HEAD"], PX4_ROOT),
                "gazebo_submodule_revision": observed_gazebo_submodule_revision(),
                # The addendum asks for dirty worktree *state*, not a summary of it. A bare count
                # cannot be audited: two different dirty sets of equal size produce the same
                # number, so a path that changed or was lost leaves no trace. Record the listing
                # and a hash of it, which is enough to detect any difference later.
                #
                # Recorded per worktree. The outer project's listing collapses each submodule to
                # one "modified content" line, so taking it as *the* dirty state reports that PX4
                # and Gazebo changed while concealing what changed in them — and those two hold
                # the SDF triad the waiver is pinned to. `dirty_state` is retained as the project
                # worktree's entry for continuity with earlier reports.
                "dirty_state": project_dirty_state,
                "dirty_state_by_worktree": dirty_state_by_worktree,
            },
        },
        "continuing_waiver_fingerprint": {
            "reviewed": REVIEWED_WAIVER_FINGERPRINT,
            "observed": fingerprint,
            "matches": fingerprint_ok,
        },
        "underlying_suite_status": {
            "px3_state_raw_exit_code_nonzero": any(
                record["name"] == "px4_phase3_ground_alignment_state" and record["exit_code"] != 0
                for record in results
            ),
            "waived_failures_still_visible": waived_visible,
            "entrypoint_exit_codes": {str(record["name"]): record["exit_code"] for record in results},
        },
        "entrypoints": results,
        "phase5_coverage": {
            "discovered_modules": phase5_modules,
            "present": bool(phase5_modules),
            "runs": phase5_runs,
            "passed": bool(phase5_modules) and bool(phase5_runs) and all(
                run["verdict"]["acceptable"] for run in phase5_runs  # type: ignore[index]
            ),
        },
        "aggregate_acceptance": {"accepted": accepted, "reasons": reasons},
    }


EVIDENCE_MARKER_NAME = "run_incomplete"


def write_json_atomic(path: Path, payload: object) -> None:
    """Write JSON via a temporary file and an atomic rename, so readers never see a partial file."""
    temporary = path.with_name(path.name + ".tmp")
    temporary.write_text(json.dumps(payload, indent=2, sort_keys=True), encoding="utf-8")
    os.replace(temporary, path)


def evidence_bundle_is_complete(evidence_dir: Path) -> bool:
    """A bundle is trustworthy only if no run left it half-written.

    Streams are written as each entrypoint finishes, but ``report.json`` is written once at the
    end. Without a marker, an interrupted run leaves one run's raw bytes sitting next to an
    earlier run's report, and the hashes recorded in that report no longer describe the files on
    disk. The marker makes that state explicit instead of silent.
    """
    return (evidence_dir / "report.json").is_file() and not (evidence_dir / EVIDENCE_MARKER_NAME).exists()


EVIDENCE_STREAM_SUFFIXES = (".stdout.bin", ".stderr.bin")
EVIDENCE_DRIVER_SUFFIX = ".driver.json"


def clear_stale_evidence(evidence_dir: Path) -> List[str]:
    """Remove this gate's own artifacts from earlier runs before writing new ones.

    Stream names are fixed per entrypoint, so a rerun overwrites them. A driver result is not: it
    is named after the Phase 5 module that produced it, so a module that later disappears — a
    reverted probe, a renamed test — leaves its driver JSON sitting in the bundle. The directory
    then describes two different runs at once, and an artifact from a module that no longer exists
    reads as evidence for a run the report says nothing about. Observed for real: a throwaway
    probe's driver JSON survived in the canonical bundle after the probe was deleted.

    Only this gate's own filename patterns are removed, so an unrelated file in a user-supplied
    ``--evidence-dir`` is left alone.
    """
    removed: List[str] = []
    if not evidence_dir.is_dir():
        return removed
    for path in sorted(evidence_dir.iterdir()):
        if not path.is_file():
            continue
        if path.name.endswith(EVIDENCE_STREAM_SUFFIXES) or path.name.endswith(EVIDENCE_DRIVER_SUFFIX):
            path.unlink()
            removed.append(path.name)
    return removed


def refuse(evidence_dir: Path, reasons: Sequence[str]) -> int:
    """Emit a fail-closed refusal, overwriting ``report.json`` so no stale verdict survives.

    Every refusal path must leave the evidence directory holding *this* run's rejection. A
    refusal that exited nonzero while a previous run's ``accepted: true`` report stayed on disk
    would let anything reading the artifact — a reviewer, or later automation — see an
    acceptance that this run explicitly declined to make.
    """
    report = {
        "schema": "phase5_verification_report/v1",
        "generated_at_utc": datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "aggregate_acceptance": {"accepted": False, "reasons": list(reasons)},
    }
    try:
        evidence_dir.mkdir(parents=True, exist_ok=True)
        write_json_atomic(evidence_dir / "report.json", report)
        # A refusal produces no streams of its own, so the bundle is not left half-written.
        (evidence_dir / EVIDENCE_MARKER_NAME).unlink(missing_ok=True)
    except OSError as error:  # pragma: no cover - unwritable evidence dir
        print(f"warning: could not write refusal report: {error}", file=sys.stderr)
    print(json.dumps(report, indent=2, sort_keys=True))
    return 1


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = parse_args(argv)
    evidence_dir = Path(args.evidence_dir).resolve()

    if PHASE5_VERIFY_ENV_MARKER in os.environ:
        # Presence, not truthiness: an empty-valued marker still means an ancestor is running.
        return refuse(
            evidence_dir,
            [
                "reentrant_invocation_refused: this gate is already running as an ancestor of "
                "this process, so the nested invocation is refused rather than recursing"
            ],
        )

    evidence_dir.mkdir(parents=True, exist_ok=True)
    # Clear before the marker is written, so the bundle that this run leaves behind contains this
    # run's artifacts only. A refusal below still writes its own report over the top.
    stale_removed = clear_stale_evidence(evidence_dir)

    entrypoints = build_entrypoints()

    sitl_violations = assert_no_sitl_entrypoints(entrypoints)
    if sitl_violations:
        return refuse(evidence_dir, sitl_violations)

    fingerprint = compute_waiver_fingerprint()
    # Mark the bundle in-progress before any stream is written. If this process dies partway
    # through, the marker survives and says so; the streams on disk are then known not to match
    # whatever report.json happens to be lying around from an earlier run.
    (evidence_dir / EVIDENCE_MARKER_NAME).write_text(
        f"run started {datetime.datetime.now(datetime.timezone.utc).strftime('%Y-%m-%dT%H:%M:%SZ')}\n",
        encoding="utf-8",
    )
    report = build_report(
        entrypoints=entrypoints,
        environment=build_environment(args.ros_pythonpath),
        evidence_dir=evidence_dir,
        timeout=args.timeout,
        fingerprint=fingerprint,
        fingerprint_ok=fingerprint_matches(fingerprint),
        now_utc=datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
    )
    report["evidence_bundle"] = {
        "directory": str(evidence_dir),
        "complete": True,
        "note": "complete only while run_incomplete is absent; see evidence_bundle_is_complete",
        # The bundle's full contents, so a reviewer can see that nothing from an earlier run is
        # still in the directory rather than having to diff it against their expectations.
        "stale_files_removed": stale_removed,
        "files": [],
    }
    # Written once with the run's verdict before the marker goes, so a crash here still leaves a
    # report and an in-progress marker rather than nothing. The listing is then filled in from the
    # bundle's *final* state: taking it before the marker is unlinked would report `run_incomplete`
    # as a bundle file while the same report claims `complete: true`.
    write_json_atomic(evidence_dir / "report.json", report)
    (evidence_dir / EVIDENCE_MARKER_NAME).unlink(missing_ok=True)
    report["evidence_bundle"]["files"] = sorted(  # type: ignore[index]
        path.name for path in evidence_dir.iterdir() if path.is_file()
    )
    write_json_atomic(evidence_dir / "report.json", report)
    print(json.dumps(report, indent=2, sort_keys=True))
    return 0 if report["aggregate_acceptance"]["accepted"] else 1  # type: ignore[index]


if __name__ == "__main__":  # pragma: no cover
    sys.exit(main())

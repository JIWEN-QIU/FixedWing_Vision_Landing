#!/usr/bin/env python3
"""Verify the restored fourth-pair forward.patch without trusting the transform that produced it.

This is the re-runnable form of the verification, installed beside the pair it verifies. Run it from
anywhere:

    python3 verify_recovery.py            # writes verify_recovery.log next to this script

Four independent checks, in increasing strength:

  A. identity       the installed forward.patch hashes to the sha256 recorded in three separate
                    places before the loss (the pre-fix regeneration log, the directory README, and
                    the reviewer's finding) and is the recorded length with the recorded hunk count.
  B. re-encoding    the installed reverse.patch is re-encoded into a forward half by mirror_patch.py,
                    in a scratch directory, and required to be byte-identical to the installed
                    forward.patch. This checks the two halves still pair under the generator's own
                    law; it does not by itself prove the content correct.
  C. re-derivation  27 of the 28 rows are rebuilt from scratch with the real `diff` binary against the
                    real baselines (the 18-file snapshot, live tree) and compared to the installed
                    file row by row. Only the consumer-boundary driver row is expected to differ,
                    because that live file changed after the fourth pair was cut; that row is checked
                    separately against the surviving reverse half, which holds its 12:18 content.
  D. round trip     the installed forward is applied as a real patch to a staged pre-image tree and
                    the surviving reverse is applied back, proving the two halves still pair
                    functionally and not merely byte-wise.

Checks A and C are independent of the transform: C never asks how the file was made, only whether the
real diff, against the real baselines, still reproduces it. `diff` is invoked exactly as
step12/regenerate_patches.sh invokes it, labels included.
"""

import hashlib
import os
import re
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
FOURTH = os.path.dirname(HERE)                                        # .../20261009_pre_guard_preimage_fix
STEP12 = os.path.dirname(os.path.dirname(FOURTH))                     # .../step12
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(STEP12)))      # repo root
BASE = f"{ROOT}/outputs/phase5_g005_implementation/baseline"

RECORDED_SHA = "f5e09e0318f91a24af3904f9823acbacc1f6912167ce3bf8ddfbb5642fb660c7"
RECORDED_BYTES = 829108
RECORDED_HUNKS = 56
RECORDED_REVERSE_SHA = "fe0edc25"

# The row whose live file was edited after the fourth pair was cut (509 -> 616 lines). Its forward
# block cannot be re-derived from the current tree and is verified against the surviving reverse.
CHANGED_AFTER_CUT = "PX4-Autopilot/test/phase5_g005_consumer_boundary_driver.cpp"

FILES = [
    "PX4-Autopilot/msg/LandingGearWheel.msg",
    "PX4-Autopilot/msg/Phase5RolloutStatus.msg",
    "PX4-Autopilot/src/modules/fw_att_control/CMakeLists.txt",
    "PX4-Autopilot/src/modules/fw_att_control/FixedwingAttitudeControl.cpp",
    "PX4-Autopilot/src/modules/fw_att_control/FixedwingAttitudeControl.hpp",
    "PX4-Autopilot/src/modules/fw_att_control/fw_wheel_controller.h",
    "PX4-Autopilot/src/modules/fw_att_control/Phase5G005LifecycleTest.cpp",
    "PX4-Autopilot/src/modules/fw_mode_manager/FixedWingModeManager.cpp",
    "PX4-Autopilot/src/modules/fw_mode_manager/FixedWingModeManager.hpp",
    "PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/Phase5Rollout.cpp",
    "PX4-Autopilot/src/modules/fw_mode_manager/runway_takeoff/Phase5Rollout.h",
    "PX4-Autopilot/test/phase5_g005_consumer_boundary_driver.cpp",
    "PX4-Autopilot/test/phase5_g005_phase3_legacy_status_probe.cpp",
    "PX4-Autopilot/test/phase5_g005_production_driver.cpp",
    "PX4-Autopilot/test/phase5_g005_production_test.py",
    "PX4-Autopilot/test/phase5_landing_full_chain_test.py",
    "PX4-Autopilot/test/phase5_navigator_landing_binding_harness.cpp",
    "PX4-Autopilot/test/phase5_navigator_landing_binding_test.py",
    "PX4-Autopilot/test/phase5_phase3_differential_harness.cpp",
    "PX4-Autopilot/test/phase5_phase3_differential_test.py",
    "PX4-Autopilot/test/phase5_phase3_wheel_differential_harness.cpp",
    "PX4-Autopilot/test/phase5_reserved_vision_harness.cpp",
    "PX4-Autopilot/test/phase5_reserved_vision_production_test.py",
    "PX4-Autopilot/test/phase5_consumer_rebuild_proof_harness.cpp",
    "PX4-Autopilot/test/phase5_consumer_rebuild_proof_test.py",
    "PX4-Autopilot/test/phase5_registry_harness.cpp",
    "PX4-Autopilot/test/phase5_session_record_snapshot_test.py",
    "ros_ws/src/phase5_landing_heading/tests/test_phase5_quality_edge_transport_matrix.py",
]

HUNK = re.compile(r"^@@ -(\d+)(?:,(\d+))? \+(\d+)(?:,(\d+))? @@.*$")


def sh(argv, **kw):
    return subprocess.run(argv, capture_output=True, text=True, **kw)


def split_blocks(text):
    """Split a concatenated patch into {rel: block}. Boundaries are found by hunk counts, the same
    rule the transform uses, so a body line that begins with '---' cannot be mistaken for a header."""
    lines = text.splitlines(keepends=True)
    blocks, i, n = {}, 0, len(lines)
    while i < n:
        assert lines[i].startswith("--- "), f"line {i + 1}: {lines[i][:70]!r}"
        val = lines[i + 1][4:].strip()          # `+++ a/REL` or `+++ b/REL`
        rel = val[2:] if val[:2] in ("a/", "b/") else val
        start, i = i, i + 2
        while i < n and lines[i].startswith("@@"):
            m = HUNK.match(lines[i].rstrip("\n"))
            oc = 1 if m.group(2) is None else int(m.group(2))
            nc = 1 if m.group(4) is None else int(m.group(4))
            i += 1
            minus = plus = ctx = 0
            while i < n and ((minus + ctx) < oc or (plus + ctx) < nc):
                b = lines[i]
                if b.startswith("-"):
                    minus += 1
                elif b.startswith("+"):
                    plus += 1
                elif b.startswith("\\"):
                    pass
                else:
                    ctx += 1
                i += 1
        blocks[rel] = "".join(lines[start:i])
    return blocks


def main():
    log = []
    ok = True

    def say(s):
        print(s)
        log.append(s)

    say(f"recovery dir {HERE}")
    say(f"pair dir     {FOURTH}")
    say(f"repo root    {ROOT}")
    say("")

    fwd_path = f"{FOURTH}/forward.patch"
    rev_path = f"{FOURTH}/reverse.patch"
    if not os.path.isfile(fwd_path):
        say(f"MISSING: {fwd_path} -- the restoration is not present, nothing to verify")
        open(f"{HERE}/verify_recovery.log", "w").write("\n".join(log) + "\n")
        return 1

    tmp = tempfile.mkdtemp(prefix="g005_rec_verify.")
    try:
        # ---- A. identity ---------------------------------------------------------------------
        mirrored = open(fwd_path, "rb").read()
        raw = open(rev_path, "rb").read()
        hunks = sum(1 for l in mirrored.splitlines() if l.startswith(b"@@"))
        say("A. identity of the installed forward.patch")
        say(f"   bytes    {len(mirrored)}   recorded {RECORDED_BYTES}   "
            f"{'MATCH' if len(mirrored) == RECORDED_BYTES else 'MISMATCH'}")
        say(f"   hunks    {hunks}   recorded {RECORDED_HUNKS}   "
            f"{'MATCH' if hunks == RECORDED_HUNKS else 'MISMATCH'}")
        got = hashlib.sha256(mirrored).hexdigest()
        say(f"   sha256   {got}")
        say(f"   recorded {RECORDED_SHA}")
        say(f"   -> {'MATCH' if got == RECORDED_SHA else 'MISMATCH'}")
        ok &= got == RECORDED_SHA and len(mirrored) == RECORDED_BYTES and hunks == RECORDED_HUNKS
        rev_sha = hashlib.sha256(raw).hexdigest()
        say(f"   reverse half sha256 {rev_sha} (recorded {RECORDED_REVERSE_SHA}...)")

        # ---- B. re-encoding ------------------------------------------------------------------
        say("")
        say("B. re-encoding the surviving reverse half back into a forward half")
        candidate = f"{tmp}/mirrored_forward.patch"
        r = sh([sys.executable, f"{HERE}/mirror_patch.py", rev_path, candidate])
        say(f"   mirror_patch.py exit {r.returncode}: {r.stdout.strip()}{r.stderr.strip()}")
        ok &= r.returncode == 0
        if r.returncode == 0:
            same = open(candidate, "rb").read() == mirrored
            say(f"   re-encoded half byte-identical to the installed forward.patch: {same}")
            ok &= same

        # ---- C. re-derivation ----------------------------------------------------------------
        say("")
        say("C. re-derivation of each row with the real diff against the real baselines")
        rec = split_blocks(mirrored.decode())
        rev = split_blocks(raw.decode())
        tmpsnap = tempfile.mkdtemp(prefix="rederive.", dir=tmp)
        same = diff_rows = 0
        for rel in FILES:
            pre = f"{BASE}/{rel}"
            if not os.path.isfile(pre):
                pre = "/dev/null"
            got_block = sh(["diff", "-u", "--label", f"a/{rel}", "--label", f"b/{rel}",
                            pre, f"{ROOT}/{rel}"]).stdout
            if got_block == rec[rel]:
                same += 1
            else:
                diff_rows += 1
                say(f"   DIFFERS  {rel}")
                if rel != CHANGED_AFTER_CUT:
                    ok = False
                    say("      ^ unexpected: this row is not the one known to have changed after the cut")
            if rel == CHANGED_AFTER_CUT:
                plus_lines = [l for l in rec[rel].splitlines()
                              if l.startswith("+") and not l.startswith("+++")]
                minus_lines = [l for l in rev[rel].splitlines()
                               if l.startswith("-") and not l.startswith("---")]
                flipped = ["+" + l[1:] for l in minus_lines]
                agree = flipped == plus_lines
                say(f"      recovered +{len(plus_lines)} lines, surviving reverse -{len(minus_lines)} "
                    f"lines, flip agrees: {agree} (fourth-pair log records +509 -0 for this row)")
                ok &= agree and len(plus_lines) == 509
        say(f"   rows re-derived identical: {same}/28; rows differing: {diff_rows} (expected 1: the driver)")
        ok &= same == 27 and diff_rows == 1

        # ---- D. round trip -------------------------------------------------------------------
        say("")
        say("D. the installed forward applied as a real patch, then the surviving reverse")
        tree = os.path.join(tmpsnap, "tree")
        for rel in FILES:
            os.makedirs(os.path.dirname(f"{tree}/{rel}"), exist_ok=True)
            pre = f"{BASE}/{rel}"
            if os.path.isfile(pre):
                shutil.copy2(pre, f"{tree}/{rel}")
            else:
                open(f"{tree}/{rel}", "w").close()
        r1 = sh(["patch", "-p1", "-s", "--no-backup-if-mismatch", "-d", tree],
                stdin=open(fwd_path))
        say(f"   forward apply: exit {r1.returncode} {r1.stdout.strip()}{r1.stderr.strip()}")
        ok &= r1.returncode == 0
        to_live = 0
        for rel in FILES:
            if open(f"{tree}/{rel}", "rb").read() == open(f"{ROOT}/{rel}", "rb").read():
                to_live += 1
        say(f"   after forward: {to_live}/28 rows equal the live tree (27 expected; the driver changed)")
        ok &= to_live == 27
        r2 = sh(["patch", "-p1", "-s", "--no-backup-if-mismatch", "-d", tree],
                stdin=open(rev_path))
        say(f"   reverse apply: exit {r2.returncode} {r2.stdout.strip()}{r2.stderr.strip()}")
        ok &= r2.returncode == 0
        restored = 0
        for rel in FILES:
            pre = f"{BASE}/{rel}"
            want = open(pre, "rb").read() if os.path.isfile(pre) else b""
            if open(f"{tree}/{rel}", "rb").read() == want:
                restored += 1
        say(f"   after reverse: {restored}/28 rows restored to their pre-image "
            f"(snapshot, or empty for a creation)")
        ok &= restored == 28
    finally:
        shutil.rmtree(tmp, ignore_errors=True)

    say("")
    say(f"VERDICT: {'PASS' if ok else 'FAIL'}")
    open(f"{HERE}/verify_recovery.log", "w").write("\n".join(log) + "\n")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())

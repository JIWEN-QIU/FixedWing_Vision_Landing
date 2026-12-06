#!/usr/bin/env python3
"""Build and run the Phase 5 production differential driver against two trees, and record it.

This is the invocation the plan's step asks for, kept as a file rather than a shell history so the
commands it ran and the exit codes it saw travel with the logs it wrote. It does four things:

  * stages the pre-change tree with the *existing* stager, `stage_pre_change_tree`, so the second
    build reads the copy preserved at step 1 and not a second copy made here;
  * compiles and runs `phase5_g005_production_driver.cpp` twice -- once against the working tree,
    once against the staged pre-change tree -- through the *same* builder function, so no two runs
    can differ in their build recipe;
  * writes each run's stdout, each compile log, and every subprocess invocation (real cwd, exact
    argv, real exit code) under this directory;
  * compares the two runs' outputs and says what differed, without paraphrasing either.

Nothing here edits a production file, and nothing here is imported by a test module.
"""

import difflib
import json
import sys
import tempfile
import time
from pathlib import Path

REPO = Path("/home/raychill/FixedWing_Vision_Landing")
PX4 = REPO / "PX4-Autopilot"
TEST = PX4 / "test"
OUT = REPO / "outputs" / "phase5_g005_construction"
DRIVER = TEST / "phase5_g005_production_driver.cpp"

BUILD_TIMEOUT_SECONDS = 2400

sys.path.insert(0, str(TEST))
import phase5_navigator_landing_binding_test as binding          # noqa: E402
import phase5_phase3_differential_test as differential           # noqa: E402


def _install_recorder():
    """Record every subprocess this process launches, with its real cwd, argv and exit code."""
    records = []
    real_run = binding.subprocess.run

    def logged_run(args, **kwargs):
        started = time.time()
        result = real_run(args, **kwargs)
        records.append({
            "cwd": kwargs.get("cwd"),
            "argv": [str(a) for a in args],
            "exit_code": result.returncode,
            "timeout_seconds": kwargs.get("timeout"),
            "wall_seconds": round(time.time() - started, 3),
        })
        return result

    binding.subprocess.run = logged_run
    return records


def _write(path, text):
    Path(path).write_text(text, encoding="utf-8")
    print("wrote %s (%d bytes)" % (path, len(text)))


def _run(tag, records, driver_source, source_overrides):
    print("\n=== %s: building and running the driver" % tag)
    result = binding.build_and_run_harness(
        timeout_seconds=BUILD_TIMEOUT_SECONDS,
        driver_source=driver_source,
        source_overrides=source_overrides,
    )
    stdout = result.stdout.decode("utf-8", "replace")
    _write(OUT / ("production_driver_%s.log" % tag), stdout)
    _write(OUT / ("production_driver_%s_build.log" % tag), result.compile_log)
    return {"tag": tag, "stdout": stdout, "exit_code": result.returncode,
            "compile_log": result.compile_log, "topic_count": result.topic_count}


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    records = _install_recorder()

    if not DRIVER.is_file():
        raise SystemExit("the driver is missing: %s" % DRIVER)

    with tempfile.TemporaryDirectory(prefix="phase5_g005_driver_stage_") as staging:
        overrides, digests = differential.stage_pre_change_tree(Path(staging))

        current = _run("current", records, DRIVER, None)
        prechange = _run("prechange", records, DRIVER, overrides)

    # The staged tree's own identity, recorded next to the run it produced: a pre-change build whose
    # staged files were not the preserved copies is not a pre-change build.
    _write(OUT / "production_driver_staged_tree.json", json.dumps(digests, indent=2, sort_keys=True))

    _write(OUT / "production_driver_commands.json", json.dumps(records, indent=2))

    lines = ["cwd_px4=%s" % PX4, "driver_source=%s" % DRIVER, ""]
    for record in records:
        lines.append("cwd=%s" % record["cwd"])
        lines.append("argv=%s" % " ".join(record["argv"]))
        lines.append("exit_code=%s" % record["exit_code"])
        lines.append("wall_seconds=%s" % record["wall_seconds"])
        lines.append("")
    lines.append("current_exit_code=%s" % current["exit_code"])
    lines.append("prechange_exit_code=%s" % prechange["exit_code"])
    _write(OUT / "production_driver_record.txt", "\n".join(lines) + "\n")

    diff = list(difflib.unified_diff(
        current["stdout"].splitlines(keepends=True),
        prechange["stdout"].splitlines(keepends=True),
        fromfile="current", tofile="prechange",
    ))
    _write(OUT / "production_driver_diff.txt",
           "".join(diff) if diff else "the two runs produced identical stdout\n")

    print("\ncurrent exit=%s, prechange exit=%s" % (current["exit_code"], prechange["exit_code"]))
    print("stdout lines: current=%d prechange=%d, diff lines=%d"
          % (len(current["stdout"].splitlines()), len(prechange["stdout"].splitlines()), len(diff)))
    print("SUMMARY current:")
    for line in current["stdout"].splitlines():
        if line.startswith("ENTRY") or line.startswith("SUMMARY"):
            print("  " + line)
    print("SUMMARY prechange:")
    for line in prechange["stdout"].splitlines():
        if line.startswith("ENTRY") or line.startswith("SUMMARY"):
            print("  " + line)

    return 0


if __name__ == "__main__":
    sys.exit(main())

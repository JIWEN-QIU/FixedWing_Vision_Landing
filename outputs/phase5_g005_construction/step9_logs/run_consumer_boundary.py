#!/usr/bin/env python3
"""Step 9: build and run the consumer-boundary driver against the working tree only.

Uses the *existing* builder (`phase5_navigator_landing_binding_test.build_and_run_harness`) and no
`source_overrides`, because the driver reads consumer members the pre-change tree does not have and
is therefore a working-tree-only instrument. Every subprocess invocation (real cwd, exact argv, real
exit code) is recorded next to the logs it produced.

The driver is `PX4-Autopilot/test/phase5_g005_consumer_boundary_driver.cpp`, a test-only addition;
its sha256 is printed and recorded so the tape can be tied to the exact file that produced it.
"""

import hashlib
import json
import sys
import time
from pathlib import Path

REPO = Path("/home/raychill/FixedWing_Vision_Landing")
PX4 = REPO / "PX4-Autopilot"
TEST = PX4 / "test"
OUT = REPO / "outputs" / "phase5_g005_construction" / "step9_logs"

DRIVER = TEST / "phase5_g005_consumer_boundary_driver.cpp"
BUILD_TIMEOUT_SECONDS = 2400

sys.path.insert(0, str(TEST))
import phase5_navigator_landing_binding_test as binding  # noqa: E402


def _install_recorder():
    records = []
    real_run = binding.subprocess.run

    def logged_run(args, **kwargs):
        started = time.time()
        result = real_run(args, **kwargs)
        records.append({
            "cwd": str(kwargs.get("cwd")),
            "argv": [str(a) for a in args],
            "exit_code": result.returncode,
            "timeout_seconds": kwargs.get("timeout"),
            "wall_seconds": round(time.time() - started, 3),
        })
        return result

    binding.subprocess.run = logged_run
    return records


def main():
    records = _install_recorder()
    sha = hashlib.sha256(DRIVER.read_bytes()).hexdigest()
    print("driver=%s\nsha256=%s" % (DRIVER, sha))

    result = binding.build_and_run_harness(
        timeout_seconds=BUILD_TIMEOUT_SECONDS,
        driver_source=DRIVER,
        source_overrides=None,
    )

    stdout = result.stdout.decode("utf-8", "replace") if result.stdout else ""
    stderr = result.stderr.decode("utf-8", "replace") if result.stderr else ""
    compile_log = result.compile_log if isinstance(result.compile_log, str) else "\n".join(result.compile_log or [])
    (OUT / "consumer_boundary_run.log").write_text(stdout, encoding="utf-8")
    (OUT / "consumer_boundary_build.log").write_text(compile_log, encoding="utf-8")
    (OUT / "consumer_boundary_stderr.txt").write_text(stderr, encoding="utf-8")
    (OUT / "consumer_boundary_commands.json").write_text(
        json.dumps({"driver": str(DRIVER), "driver_sha256": sha,
                    "exit_code": result.returncode, "topic_count": result.topic_count,
                    "subprocesses": records}, indent=2) + "\n", encoding="utf-8")
    print("exit_code=%d topics=%d log=%s" % (result.returncode, result.topic_count,
                                             OUT / "consumer_boundary_run.log"))
    return 0 if result.returncode == 0 else 1


if __name__ == "__main__":
    sys.exit(main())

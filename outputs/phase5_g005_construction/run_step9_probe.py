#!/usr/bin/env python3
"""Step 9, second half: does the wheel-block difference alter any Phase 3 execution path?

Builds and runs, against both the working tree and the staged pre-change tree, using the *existing*
builder (`phase5_navigator_landing_binding_test.build_and_run_harness`) and the *existing* stager
(`phase5_phase3_differential_test.stage_pre_change_tree`):

  * `phase5_g005_production_driver.cpp` -- re-run, to reproduce the reported differential and to show
    that the Phase-3-shaped manager battery and the wheel cycles that carry no arbitration are
    byte-identical while only the two arbitration-bound wheel cycles differ;
  * `phase5_g005_phase3_legacy_status_probe.cpp` -- the test-only probe added by step 9, which drives
    a real `FRAME_PURPOSE_LEGACY`/token-0 `phase5_rollout_status` through the real wheel block and
    shows the added arm is not taken, plus positive controls that show the same probe would have
    detected the arm had it been taken.

Every subprocess invocation (real cwd, exact argv, real exit code) is recorded next to the logs it
produced. Nothing here edits a production file and nothing here is imported by a test module.
"""

import difflib
import hashlib
import json
import sys
import tempfile
import time
from pathlib import Path

REPO = Path("/home/raychill/FixedWing_Vision_Landing")
PX4 = REPO / "PX4-Autopilot"
TEST = PX4 / "test"
OUT = REPO / "outputs" / "phase5_g005_construction" / "step9_logs"

PROD_DRIVER = TEST / "phase5_g005_production_driver.cpp"
PROBE_DRIVER = TEST / "phase5_g005_phase3_legacy_status_probe.cpp"

BUILD_TIMEOUT_SECONDS = 2400

sys.path.insert(0, str(TEST))
import phase5_navigator_landing_binding_test as binding          # noqa: E402
import phase5_phase3_differential_test as differential           # noqa: E402


def _sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def _install_recorder():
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


def _run(tag, driver_source, source_overrides):
    print("\n=== %s: building and running %s" % (tag, Path(driver_source).name))
    result = binding.build_and_run_harness(
        timeout_seconds=BUILD_TIMEOUT_SECONDS,
        driver_source=driver_source,
        source_overrides=source_overrides,
    )
    stdout = result.stdout.decode("utf-8", "replace")
    _write(OUT / ("%s.log" % tag), stdout)
    _write(OUT / ("%s_build.log" % tag), result.compile_log)
    return {"tag": tag, "stdout": stdout, "exit_code": result.returncode,
            "compile_log": result.compile_log, "topic_count": result.topic_count}


def _write_diff(name, a_text, b_text, fromfile, tofile):
    diff = list(difflib.unified_diff(a_text.splitlines(keepends=True),
                                     b_text.splitlines(keepends=True),
                                     fromfile=fromfile, tofile=tofile))
    _write(OUT / name, "".join(diff) if diff else "the two runs produced identical stdout\n")
    return diff


# -------------------------------------------------------------------------------------------------
# the probe's own reading
# -------------------------------------------------------------------------------------------------

def _parse_probe(text):
    """Every cycle the probe printed, as {section: {index: {'line': str, values: {...}}}}."""
    cycles = {}
    print_cycles = {}

    for line in text.splitlines():
        parts = line.split()

        if parts and parts[0] == "CYCLE" and len(parts) >= 3:
            section, index = parts[1], int(parts[2])
            print_cycles.setdefault(section, {})[index] = line
            cycles.setdefault(section, {}).setdefault(index, {})

        elif parts and parts[0] == "VALUE" and len(parts) == 5:
            section, index, name, bits = parts[1], int(parts[2]), parts[3], parts[4]
            cycles.setdefault(section, {}).setdefault(index, {})[name] = bits

    return print_cycles, cycles


def _arm_taken(values):
    """The arm is observable as: the setpoint stopped being the frame heading it was handed.

    Comparing against the *frame heading* rather than against the vehicle yaw is deliberate. The arm
    writes `euler_angles.psi()`, which is the vehicle yaw recovered through a quaternion, so on some
    yaws it differs from the yaw that was published by one ULP (cycle 17 below does); a discrimination
    written as `setpoint == yaw` would mislabel that cycle as "arm not taken". The frame heading is
    copied verbatim into the setpoint on the two original arms, and the battery is built so that it
    never equals the vehicle yaw, so `setpoint != heading` is exact on every cycle that has a finite
    heading and is the arm's own signature.

    `None` where the cycle cannot discriminate: a non-finite heading is decided by the chain's other
    arms, not this one.
    """
    heading, setpoint = values.get("frame_heading_rad"), values.get("setpoint")

    if heading is None or setpoint is None:
        return None

    if heading == "7fc00000":        # NaN heading: the chain's other arms decide, not this one
        return None

    return setpoint != heading


def _section_report(print_cycles, cycles, section):
    rows = []

    for index in sorted(cycles.get(section, {})):
        values = cycles[section][index]
        rows.append({
            "index": index,
            "cycle_line": print_cycles.get(section, {}).get(index, ""),
            "yaw": values.get("yaw_rad"),
            "heading": values.get("frame_heading_rad"),
            "setpoint": values.get("setpoint"),
            "arm_taken": _arm_taken(values),
            "values": values,
        })

    return rows


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    records = _install_recorder()

    for path in (PROD_DRIVER, PROBE_DRIVER):
        if not path.is_file():
            raise SystemExit("the driver is missing: %s" % path)

    summary = {
        "probe_source_sha256": _sha256(PROBE_DRIVER),
        "production_driver_source_sha256": _sha256(PROD_DRIVER),
        "reference_artifacts_left_untouched": [
            "outputs/phase5_g005_construction/production_driver_current.log",
            "outputs/phase5_g005_construction/production_driver_prechange.log",
            "outputs/phase5_g005_construction/production_driver_diff.txt",
        ],
    }

    # `--reanalyse` reads the four logs already on disk and rewrites the reading without rebuilding.
    # It exists because the arm discriminator below was corrected after the first pass, and a second
    # full four-build run would change nothing but the reading; the rebuild would also make the
    # evidence harder to audit, not easier.
    reanalyse = "--reanalyse" in sys.argv
    summary["reanalyse"] = reanalyse

    if reanalyse:
        first_pass = json.loads((OUT / "step9_summary.json").read_text(encoding="utf-8"))
        summary["staged_tree_digests"] = first_pass.get("staged_tree_digests")
        summary["first_pass_summary"] = first_pass
        exits = {
            "step9_prod_current": first_pass["production_driver"]["current_exit_code"],
            "step9_prod_prechange": first_pass["production_driver"]["prechange_exit_code"],
            "step9_probe_current": first_pass["probe"]["current_exit_code"],
            "step9_probe_prechange": first_pass["probe"]["prechange_exit_code"],
        }

        def _read(tag):
            return {"tag": tag, "stdout": (OUT / ("%s.log" % tag)).read_text(encoding="utf-8"),
                    "exit_code": exits[tag]}

        prod_current = _read("step9_prod_current")
        prod_prechange = _read("step9_prod_prechange")
        probe_current = _read("step9_probe_current")
        probe_prechange = _read("step9_probe_prechange")

    else:
        with tempfile.TemporaryDirectory(prefix="phase5_g005_step9_stage_") as staging:
            overrides, digests = differential.stage_pre_change_tree(Path(staging))
            summary["staged_tree_digests"] = digests

            prod_current = _run("step9_prod_current", PROD_DRIVER, None)
            prod_prechange = _run("step9_prod_prechange", PROD_DRIVER, overrides)

            probe_current = _run("step9_probe_current", PROBE_DRIVER, None)
            probe_prechange = _run("step9_probe_prechange", PROBE_DRIVER, overrides)

    # --- the production driver, re-run -----------------------------------------------------------
    prod_diff = _write_diff("step9_prod_diff.txt", prod_current["stdout"], prod_prechange["stdout"],
                            "current", "prechange")
    prod_changed = [line for line in prod_diff if line[:1] in "+-" and line[:3] not in ("+++", "---")]

    prod_current_p3 = [line for line in prod_current["stdout"].splitlines()
                       if line.startswith(("SECTION manager mgr_p5r_off", "CYCLE mgr_p5r_off",
                                           "OBS mgr_p5r_off", "VALUE mgr_p5r_off",
                                           "RWY mgr_p5r_off", "EVENTS mgr_p5r_off"))]
    prod_prechange_p3 = [line for line in prod_prechange["stdout"].splitlines()
                         if line.startswith(("SECTION manager mgr_p5r_off", "CYCLE mgr_p5r_off",
                                             "OBS mgr_p5r_off", "VALUE mgr_p5r_off",
                                             "RWY mgr_p5r_off", "EVENTS mgr_p5r_off"))]

    prod_wheel_lines = {}
    for line in prod_current["stdout"].splitlines():
        if line.startswith(("WCYCLE wheel", "VALUE wheel", "REPORT wheel")):
            parts = line.split()
            key = (parts[0], parts[2])      # (WCYCLE|VALUE|REPORT, cycle index) or (name, index)
            prod_wheel_lines.setdefault(key, []).append(line)

    prod_prechange_wheel_lines = {}
    for line in prod_prechange["stdout"].splitlines():
        if line.startswith(("WCYCLE wheel", "VALUE wheel", "REPORT wheel")):
            parts = line.split()
            key = (parts[0], parts[2])
            prod_prechange_wheel_lines.setdefault(key, []).append(line)

    summary["production_driver"] = {
        "current_exit_code": prod_current["exit_code"],
        "prechange_exit_code": prod_prechange["exit_code"],
        "current_stdout_lines": len(prod_current["stdout"].splitlines()),
        "prechange_stdout_lines": len(prod_prechange["stdout"].splitlines()),
        "diff_line_count": len(prod_diff),
        "changed_lines": [line.rstrip("\n") for line in prod_changed],
        "phase3_shaped_manager_battery_lines": len(prod_current_p3),
        "phase3_shaped_manager_battery_identical": prod_current_p3 == prod_prechange_p3,
        "wheel_cycles_with_identical_traces": sorted(
            cycle for cycle in prod_wheel_lines
            if prod_wheel_lines[cycle] == prod_prechange_wheel_lines.get(cycle)),
        "wheel_cycles_with_differing_traces": sorted(
            cycle for cycle in prod_wheel_lines
            if prod_wheel_lines[cycle] != prod_prechange_wheel_lines.get(cycle)),
    }

    # --- the probe -------------------------------------------------------------------------------
    probe_diff = _write_diff("step9_probe_diff.txt", probe_current["stdout"],
                             probe_prechange["stdout"], "current", "prechange")
    probe_changed = [line for line in probe_diff if line[:1] in "+-" and line[:3] not in ("+++", "---")]

    current_prints, current_cycles = _parse_probe(probe_current["stdout"])
    _pre_prints, pre_cycles = _parse_probe(probe_prechange["stdout"])

    sections = {}

    for section in ("p3", "p5ctl", "stale"):
        cur_rows = _section_report(current_prints, current_cycles, section)
        pre_rows = _section_report(_pre_prints, pre_cycles, section)
        sections[section] = {
            "current": cur_rows,
            "prechange_arm_taken": [row["arm_taken"] for row in pre_rows],
            "identical_across_trees": cur_rows == pre_rows,
        }

    summary["probe"] = {
        "current_exit_code": probe_current["exit_code"],
        "prechange_exit_code": probe_prechange["exit_code"],
        "current_stdout_lines": len(probe_current["stdout"].splitlines()),
        "prechange_stdout_lines": len(probe_prechange["stdout"].splitlines()),
        "diff_line_count": len(probe_diff),
        "changed_lines": [line.rstrip("\n") for line in probe_changed],
        "sections": sections,
    }

    _write(OUT / "step9_summary.json", json.dumps(summary, indent=2, sort_keys=True))
    _write(OUT / "step9_commands.json", json.dumps(records, indent=2))

    lines = ["cwd_px4=%s" % PX4,
             "probe_source=%s" % PROBE_DRIVER,
             "probe_source_sha256=%s" % summary["probe_source_sha256"],
             "production_driver_source=%s" % PROD_DRIVER,
             "production_driver_source_sha256=%s" % summary["production_driver_source_sha256"],
             ""]
    for record in records:
        lines.append("cwd=%s" % record["cwd"])
        lines.append("argv=%s" % " ".join(record["argv"]))
        lines.append("exit_code=%s" % record["exit_code"])
        lines.append("wall_seconds=%s" % record["wall_seconds"])
        lines.append("")
    _write(OUT / "step9_commands.txt", "\n".join(lines) + "\n")

    # --- a human-readable reading ------------------------------------------------------------------
    print("\n=== production driver re-run")
    print("  current exit=%s prechange exit=%s, diff lines=%d"
          % (prod_current["exit_code"], prod_prechange["exit_code"], len(prod_diff)))
    print("  Phase-3-shaped manager battery (%d lines) identical: %s"
          % (len(prod_current_p3), prod_current_p3 == prod_prechange_p3))
    print("  wheel cycles identical: %s"
          % summary["production_driver"]["wheel_cycles_with_identical_traces"])
    print("  wheel cycles differing: %s"
          % summary["production_driver"]["wheel_cycles_with_differing_traces"])

    print("\n=== probe")
    print("  current exit=%s prechange exit=%s, diff lines=%d"
          % (probe_current["exit_code"], probe_prechange["exit_code"], len(probe_diff)))
    for section, body in sections.items():
        print("  section %-6s identical_across_trees=%s" % (section, body["identical_across_trees"]))
        for row in body["current"]:
            print("    %-6s %2d yaw=%s heading=%s setpoint=%s arm_taken=%s"
                  % (section, row["index"], row["yaw"], row["heading"], row["setpoint"],
                     row["arm_taken"]))

    return 0


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
"""Opt-in Phase5 startup using PX4's documented PATH rc.mavlink hook.

No simulator is run by --check or --dump-hook. Configuration is operator
declared, never derived from camera appearance or invented runway dimensions.
"""
import argparse
import json
import math
import os
from pathlib import Path
import shlex
import sys
import tempfile

REQUIRED = {
    "P5G_RWY_LAT": (-900000000, 900000000, True),
    "P5G_RWY_LON": (-1800000000, 1800000000, True),
    "P5G_RWY_HDG": (0, 360, False),
    "P5G_RWY_LEN": (0, 10000, False),
    "P5G_RWY_WID": (0, 1000, False),
    "P5G_RWY_LMAR": (0, 1000, False),
    "P5G_RWY_LOMAR": (0, 10000, False),
    "P5G_RWY_ROLL": (0, 10000, False),
    "P5G_CLR_ELEV": (-500, 9000, False),
    "P5G_CLR_ZONE": (0, 10000, False),
    "P5G_CLR_REQ": (0, 1000, False),
    "P5G_LIM_SEP": (0, 100, False),
    "P5G_LIM_APPR": (0, 100000, False),
    "P5G_ABRT_WDOG": (0, 60, False),
}
STREAMS = ("PHASE5_LANDING_STATUS", "PHASE5_OPERATOR_GEOMETRY",
           "PHASE5_OPERATOR_ROLLOUT", "PHASE5_OPERATOR_DISARM", "PHASE5_OPERATOR_ORIGIN")

def reject_duplicates(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError("duplicate config key: " + key)
        result[key] = value
    return result

def load_config(path):
    with open(path, encoding="utf-8") as handle:
        cfg = json.load(handle, object_pairs_hook=reject_duplicates)
    if not isinstance(cfg, dict) or set(cfg) != {"parameters", "abort_watchdog_evidence"}:
        raise ValueError("config requires only parameters and abort_watchdog_evidence")
    params = cfg["parameters"]
    if not isinstance(params, dict) or set(params) != set(REQUIRED):
        raise ValueError("parameters must contain every declared Phase5 parameter exactly once")
    for name, (low, high, integral) in REQUIRED.items():
        value = params[name]
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError(name + " must be finite numeric data")
        if not low <= value <= high or (integral and not isinstance(value, int)):
            raise ValueError(name + " is outside its declared parameter range/type")
    for name in ("P5G_RWY_LEN", "P5G_RWY_WID", "P5G_RWY_ROLL", "P5G_LIM_APPR", "P5G_ABRT_WDOG"):
        if params[name] <= 0:
            raise ValueError(name + " must be positive; unresolved defaults cannot launch Phase5")
    if 2 * params["P5G_RWY_LMAR"] >= params["P5G_RWY_WID"]:
        raise ValueError("lateral margins leave no usable runway")
    if 2 * params["P5G_RWY_LOMAR"] + params["P5G_RWY_ROLL"] >= params["P5G_RWY_LEN"]:
        raise ValueError("runway cannot contain the declared margins and rollout")
    evidence = cfg["abort_watchdog_evidence"]
    if not isinstance(evidence, str) or not evidence.strip():
        raise ValueError("measured abort watchdog evidence path is required")
    evidence_path = Path(evidence)
    if not evidence_path.is_absolute():
        evidence_path = Path(path).resolve().parent / evidence_path
    if not evidence_path.is_file() or evidence_path.stat().st_size == 0:
        raise ValueError("abort watchdog evidence must resolve to a nonempty file")
    return params

def render_hook(params):
    lines = ['#!/bin/sh',
             'phase5_startup_fail() { param set P5G_EN 0; param set P5R_EN 0; exit 1; }', '. "${R}etc/init.d-posix/px4-rc.mavlink" || exit 1',
             'param select "${PHASE5_PARAMETER_FILE:?}" || exit 1',
             'param select-backup "${PHASE5_PARAMETER_BACKUP:?}" || exit 1',
             'param set P5G_EN 0 || exit 1', 'param set P5R_EN 0 || exit 1']
    for name in REQUIRED:
        lines.append('param set %s %s || exit 1' % (name, params[name]))
    for name in ("P5G_RWY_DECL", "P5G_CLR_DECL", "P5G_LIM_DECL"):
        lines.append('param set %s 1 || exit 1' % name)
    lines.append('mavlink start -x -u 14581 -r 4000000 -f -m onboard -o 14541 || exit 1')
    for stream in STREAMS:
        rate = 5 if stream == 'PHASE5_OPERATOR_ORIGIN' else 20
        lines.append('mavlink stream -r %s -s %s -u 14581 || exit 1' % (rate, stream))
    lines += ['param set P5G_EN 1 || exit 1', 'param set P5R_EN 1 || exit 1', '']
    return '\n'.join(line.replace(' || exit 1', ' || phase5_startup_fail') for line in lines)

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', required=True)
    parser.add_argument('--check', action='store_true')
    parser.add_argument('--dump-hook', action='store_true')
    parser.add_argument('--gui', choices=('true', 'false'), default='true')
    parser.add_argument('--spawn-x', default='0.0')
    parser.add_argument('--spawn-y', default='1.0')
    parser.add_argument('--spawn-z', default='0.2')
    parser.add_argument('--spawn-yaw-rad', default='-0.35')
    argv = []
    for arg in sys.argv[1:]:
        if ':=' in arg:
            continue
        argv.extend(shlex.split(arg) if arg.startswith('--') and ' ' in arg else [arg])
    args = parser.parse_args(argv)
    try:
        params = load_config(args.config)
    except (ValueError, OSError) as error:
        parser.error(str(error))
    root = Path(__file__).resolve().parents[4]
    launcher = root / 'ros_ws/src/bringup/scripts/start_phase3_ground_alignment_sitl.sh'
    launch_args = ['--gui', args.gui, '--spawn-x', args.spawn_x, '--spawn-y', args.spawn_y,
                   '--spawn-z', args.spawn_z, '--spawn-yaw-rad', args.spawn_yaw_rad]
    if args.dump_hook:
        print(render_hook(params), end='')
        return
    if args.check:
        import subprocess
        subprocess.run([str(launcher), '--check'] + launch_args, check=True)
        print('Phase5 config validated; no simulator or ROS process started')
        return
    # Private directory persists for the lifetime of exec; do not clean shared
    # rootfs, user parameters or existing process state. No frozen init file edits.
    hook_dir = tempfile.mkdtemp(prefix='phase5-sitl-hook-')
    hook = Path(hook_dir) / 'px4-rc.mavlink'
    hook.write_text(render_hook(params), encoding='utf-8')
    hook.chmod(0o700)
    os.environ['PHASE5_PARAMETER_FILE'] = str(Path(hook_dir) / 'parameters.bson')
    os.environ['PHASE5_PARAMETER_BACKUP'] = str(Path(hook_dir) / 'parameters_backup.bson')
    os.environ['PATH'] = hook_dir + os.pathsep + os.environ['PATH']
    os.execv(str(launcher), [str(launcher)] + launch_args)

if __name__ == '__main__':
    main()

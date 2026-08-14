#!/usr/bin/env python3
"""Start bounded, read-only Gazebo evidence recorders for a manual Phase 3 run.

This is intentionally a sidecar for ``phase3_ground_alignment_sitl.launch``.
It never publishes ROS messages, creates MAVLink transports, changes Gazebo
state, or starts PX4.  Its only children are the existing passive recorders:
ROS model/link state, Gazebo contacts, Gazebo applied-actuator trace, and link
wrenches.  A missing Gazebo topic is preserved as that recorder's exit status;
the sidecar does not alter the SDF to make a topic appear.
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import signal
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path
from time import monotonic, sleep, time_ns


_CONTACT_COLLISIONS = (
    "phase3_steerable_plane::base_link::base_link_collision",
    "phase3_steerable_plane::rotor_puller::rotor_puller_collision",
    "phase3_steerable_plane::front_wheel_link::front_wheel_collision",
    "phase3_steerable_plane::left_rear_wheel_link::left_rear_wheel_collision",
    "phase3_steerable_plane::right_rear_wheel_link::right_rear_wheel_collision",
    "grass_field_with_runway::ground_link::grass_ground_collision",
)
_WRENCH_LINKS = "rotor_puller,elevator,front_steer_link,front_wheel_link,left_rear_wheel_link,right_rear_wheel_link"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, required=True)
    parser.add_argument("--duration-seconds", type=float, default=150.0)
    parser.add_argument("--gz", type=Path, default=Path("/usr/bin/gz"))
    args, _unknown_ros_args = parser.parse_known_args()
    if args.duration_seconds <= 0.0:
        parser.error("--duration-seconds must be positive")
    if not args.gz.is_absolute() or not args.gz.is_file() or not os.access(args.gz, os.X_OK):
        parser.error("--gz must be an executable absolute path")
    return args


def _repository_root() -> Path:
    return Path(__file__).resolve().parents[4]


def _command(script: Path, *args: str) -> tuple[str, ...]:
    return (sys.executable, str(script), *args)


def _terminate(process: subprocess.Popen[bytes]) -> None:
    if process.poll() is not None:
        return
    try:
        os.killpg(process.pid, signal.SIGINT)
        process.wait(timeout=3.0)
        return
    except (ProcessLookupError, subprocess.TimeoutExpired):
        pass
    try:
        os.killpg(process.pid, signal.SIGTERM)
        process.wait(timeout=2.0)
    except (ProcessLookupError, subprocess.TimeoutExpired):
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass


def _archive_postphysics_trace(output_dir: Path, started_wall_ns: int) -> dict[str, object]:
    """Copy only this run's in-Gazebo post-physics trace into its evidence set."""
    candidates = [
        path for path in Path("/tmp").glob("phase4_execution_trace_*.jsonl")
        if path.is_file() and path.stat().st_mtime_ns >= started_wall_ns
    ]
    if not candidates:
        return {"status": "not_found"}
    source = max(candidates, key=lambda path: path.stat().st_mtime_ns)
    destination = output_dir / "gazebo_postphysics_trace.jsonl"
    shutil.copy2(source, destination)
    return {
        "status": "copied",
        "source": str(source),
        "artifact": destination.name,
        "bytes": destination.stat().st_size,
    }


def main() -> int:
    args = parse_args()
    started_wall_ns = time_ns()
    run_id = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ") + f"-pid{os.getpid()}"
    output_dir = args.output_root.expanduser() / run_id
    output_dir.mkdir(mode=0o700, parents=True, exist_ok=False)
    scripts = _repository_root() / "scripts"
    duration = str(args.duration_seconds)
    common = ("--run-id", run_id, "--gz", str(args.gz), "--max-wall-seconds", duration)

    commands = {
        "ros_state": _command(
            scripts / "native_sdf_recovery_ros_recorder.py",
            "--run-id", run_id, "--model", "phase3_steerable_plane",
            "--output", str(output_dir / "gazebo_trace.jsonl"),
            "--max-wall-seconds", duration, "--max-records", "9000",
            "--sample-period-seconds", "0.02",
        ),
        "contacts": _command(
            scripts / "native_sdf_recovery_gazebo_contacts.py", *common,
            "--output", str(output_dir / "gazebo_contacts.jsonl"),
            "--raw-output", str(output_dir / "gazebo_contacts_raw.jsonl"),
            *(value for name in _CONTACT_COLLISIONS for value in ("--collision-name", name)),
            # The manual fixture spends roughly 50 sim seconds on the runway
            # before lift-off.  Preserve the high-rate ground-roll contacts as
            # well as the post-liftoff fault window.
            "--max-records", "400000", "--max-bytes", str(128 * 1024 * 1024),
            "--max-raw-records", "200000", "--max-raw-bytes", str(512 * 1024 * 1024),
        ),
        "applied": _command(
            scripts / "native_sdf_recovery_gazebo_applied.py", *common,
            "--output", str(output_dir / "gazebo_applied.jsonl"),
            "--raw-output", str(output_dir / "gazebo_applied_raw.jsonl"),
            # Eight actuator channels are emitted throughout the ground roll;
            # 40k raw frames ended before the first takeoff sample.
            "--max-records", "200000", "--max-bytes", str(64 * 1024 * 1024),
            "--max-raw-records", "200000", "--max-raw-bytes", str(128 * 1024 * 1024),
            "--expected-channels", "2,3,4,5,6,7,8,9",
        ),
        "wrench": _command(
            scripts / "native_sdf_recovery_gazebo_wrench.py", *common,
            "--output", str(output_dir / "gazebo_wrench.jsonl"),
            "--raw-output", str(output_dir / "gazebo_wrench_raw.jsonl"),
            "--max-records", "40000", "--max-bytes", str(16 * 1024 * 1024),
            "--max-raw-records", "40000", "--max-raw-bytes", str(24 * 1024 * 1024),
            "--link-names", _WRENCH_LINKS,
        ),
    }
    manifest_path = output_dir / "capture_manifest.json"
    manifest = {
        "schema_version": 1,
        "read_only": True,
        "run_id": run_id,
        "duration_seconds": args.duration_seconds,
        "gz": str(args.gz),
        "commands": {name: list(command) for name, command in commands.items()},
        "note": "A nonzero recorder exit code requires inspecting its JSONL capture_failure marker or stderr log; this sidecar never changes the SDF.",
    }
    manifest_path.write_text(json.dumps(manifest, indent=2, sort_keys=True) + "\n", encoding="utf-8")

    processes: dict[str, subprocess.Popen[bytes]] = {}
    logs = []
    try:
        for name, command in commands.items():
            log = (output_dir / f"{name}.stderr.log").open("xb")
            logs.append(log)
            processes[name] = subprocess.Popen(command, stdout=subprocess.DEVNULL, stderr=log, start_new_session=True)
        deadline = monotonic() + args.duration_seconds
        while monotonic() < deadline:
            sleep(0.1)
    finally:
        for process in processes.values():
            _terminate(process)
        for log in logs:
            log.close()
        manifest["postphysics_trace"] = _archive_postphysics_trace(output_dir, started_wall_ns)
        manifest["exit_codes"] = {name: process.poll() for name, process in processes.items()}
        manifest["artifacts"] = sorted(path.name for path in output_dir.iterdir())
        manifest_path.write_text(json.dumps(manifest, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

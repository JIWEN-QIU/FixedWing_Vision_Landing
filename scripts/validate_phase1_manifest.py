#!/usr/bin/env python3
from __future__ import annotations

import argparse
import hashlib
from pathlib import Path
import subprocess
import sys
from typing import Any
import xml.etree.ElementTree as ET

import yaml

REQUIRED_TOP_LEVEL = [
    "phase",
    "px4_submodule",
    "migrated_source_files",
    "simulation_assets",
    "controller_parameters",
    "vision_parameters",
    "adapter_parameters",
    "topic_contract",
    "rosbag_topics",
    "initial_pose",
    "launch_entrypoints",
]

EXPECTED_INITIAL_POSE = {
    "model_name": "plane",
    "reference_frame": "world",
    "position": {"x": 0.0, "y": 1.0, "z": 0.2},
    "orientation": {"x": 0.0, "y": 0.0, "z": -0.382683, "w": 0.923880},
    "twist": {
        "linear": {"x": 0.0, "y": 0.0, "z": 0.0},
        "angular": {"x": 0.0, "y": 0.0, "z": 0.0},
    },
}

REQUIRED_TOPICS = [
    "/runway_vision/interface_valid",
    "/runway_vision/heading_error_deg",
    "/runway_vision/lateral_error_runway_half_width",
    "/runway_clean_controller/steer_cmd",
    "/runway_clean_controller/heading_term",
    "/runway_clean_controller/lateral_term",
    "/runway_clean_controller/boundary_guard_active",
    "/runway_clean_controller/boundary_risk_metric",
    "/runway_clean_controller/boundary_term_raw",
    "/runway_clean_controller/heading_boost_factor",
    "/runway_clean_controller/cmd_raw",
    "/runway_clean_controller/cmd_clamped",
    "/runway_clean_controller/cmd_filtered",
    "/runway_clean_controller/phase",
    "/runway_clean_controller/failsafe_reason",
    "/runway_ground_motion_assist/active",
    "/runway_ground_motion_assist/steer_used",
    "/runway_ground_motion_assist/yaw_rate_cmd_deg_s",
    "/runway_ground_motion_assist/speed_cmd_mps",
    "/gazebo/model_states",
    "/mavros/state",
]

REQUIRED_ADAPTER_PARAMS = {
    "speed_override_mps": 0.5,
    "acquire_speed_override_mps": 0.1,
    "acquire_yaw_rate_scale": 2.5,
    "parallel_hold_speed_override_mps": 0.2,
    "parallel_hold_speed_duration_sec": 5.0,
}

PARAMETER_LAUNCHES = {
    "controller_parameters": "ros_ws/src/fixedwing_visual_guidance/launch/takeoff_heading_baseline.launch",
    "vision_parameters": "ros_ws/src/runway_vision/launch/vision.launch",
    "adapter_parameters": "ros_ws/src/fixedwing_sim/launch/gazebo_adapter.launch",
}


def run(cmd: list[str], cwd: Path) -> str:
    return subprocess.check_output(cmd, cwd=str(cwd), text=True).strip()


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def fail(message: str) -> None:
    raise SystemExit(f"phase1 manifest validation failed: {message}")


def nearly_equal(actual: Any, expected: float, key: str, tol: float = 1e-6) -> None:
    try:
        value = float(actual)
    except (TypeError, ValueError):
        fail(f"{key} is not numeric: {actual!r}")
    if abs(value - expected) > tol:
        fail(f"{key}={value!r}, expected {expected!r}")


def parse_launch_value(value: str) -> Any:
    normalized = value.strip()
    if normalized == "true":
        return True
    if normalized == "false":
        return False
    try:
        return float(normalized)
    except ValueError:
        return normalized


def launch_parameters(project_root: Path, relative_path: str) -> dict[str, Any]:
    root = ET.parse(project_root / relative_path).getroot()
    args = {arg.attrib["name"]: arg.attrib.get("default", "") for arg in root.findall("arg")}
    parameters: dict[str, Any] = {}
    for param in root.findall(".//param"):
        value = param.attrib["value"]
        for name, default in args.items():
            value = value.replace(f"{chr(36)}(arg {name})", default)
        value = value.replace(f"{chr(36)}(find runway_vision)", "ros_ws/src/runway_vision")
        parameters[param.attrib["name"]] = parse_launch_value(value)
    return parameters


def validate_launch_parameters(project_root: Path, data: dict[str, Any]) -> None:
    for section, relative_path in PARAMETER_LAUNCHES.items():
        recorded = data.get(section)
        if not isinstance(recorded, dict):
            fail(f"{section} is not a mapping")
        actual = launch_parameters(project_root, relative_path)
        missing = sorted(set(actual) - set(recorded))
        extra = sorted(set(recorded) - set(actual))
        if missing or extra:
            fail(f"{section} parameter keys differ from {relative_path}: missing={missing}, extra={extra}")
        for name, expected in actual.items():
            if recorded[name] != expected:
                fail(f"{section}.{name}={recorded[name]!r}, launch value is {expected!r}")


def validate_pose(data: dict[str, Any]) -> None:
    pose = data.get("initial_pose") or {}
    for key in ("model_name", "reference_frame"):
        if pose.get(key) != EXPECTED_INITIAL_POSE[key]:
            fail(f"initial_pose.{key}={pose.get(key)!r}, expected {EXPECTED_INITIAL_POSE[key]!r}")
    for group in ("position", "orientation"):
        for axis, expected in EXPECTED_INITIAL_POSE[group].items():
            nearly_equal((pose.get(group) or {}).get(axis), expected, f"initial_pose.{group}.{axis}")
    for group in ("linear", "angular"):
        for axis, expected in EXPECTED_INITIAL_POSE["twist"][group].items():
            nearly_equal(((pose.get("twist") or {}).get(group) or {}).get(axis), expected, f"initial_pose.twist.{group}.{axis}")


def validate_checksums(project_root: Path, entries: list[dict[str, Any]], label: str) -> None:
    if not entries:
        fail(f"{label} is empty")
    for entry in entries:
        rel = entry.get("path")
        expected = entry.get("sha256")
        if not rel or not expected:
            fail(f"{label} entry missing path or sha256: {entry!r}")
        path = project_root / rel
        if not path.is_file():
            fail(f"{rel} does not exist")
        actual = sha256(path)
        if actual != expected:
            fail(f"{rel} sha256={actual}, expected {expected}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Validate Phase 1 baseline manifest.")
    parser.add_argument("--manifest", required=True)
    parser.add_argument("--expected-px4-remote", required=True)
    parser.add_argument("--expected-px4-sha", required=True)
    args = parser.parse_args()

    manifest_path = Path(args.manifest).resolve()
    project_root = manifest_path.parents[1]
    with manifest_path.open("r", encoding="utf-8") as handle:
        data = yaml.safe_load(handle)
    if not isinstance(data, dict):
        fail("manifest root is not a mapping")

    for key in REQUIRED_TOP_LEVEL:
        if key not in data:
            fail(f"missing top-level key {key}")

    px4 = data["px4_submodule"]
    if px4.get("remote") != args.expected_px4_remote:
        fail(f"manifest PX4 remote {px4.get('remote')!r} != {args.expected_px4_remote!r}")
    if px4.get("commit") != args.expected_px4_sha:
        fail(f"manifest PX4 commit {px4.get('commit')!r} != {args.expected_px4_sha!r}")

    px4_dir = project_root / "PX4-Autopilot"
    if not px4_dir.is_dir():
        fail("PX4-Autopilot submodule directory is missing")
    live_remote = run(["git", "-C", str(px4_dir), "remote", "get-url", "origin"], project_root)
    live_head = run(["git", "-C", str(px4_dir), "rev-parse", "HEAD"], project_root)
    if live_remote != args.expected_px4_remote:
        fail(f"live PX4 remote {live_remote!r} != {args.expected_px4_remote!r}")
    if live_head != args.expected_px4_sha:
        fail(f"live PX4 HEAD {live_head!r} != {args.expected_px4_sha!r}")
    try:
        gitlink = run(["git", "ls-tree", "HEAD", "PX4-Autopilot"], project_root).split()[2]
    except Exception as exc:
        fail(f"could not read parent gitlink from HEAD: {exc}")
    if gitlink != args.expected_px4_sha:
        fail(f"parent gitlink {gitlink!r} != {args.expected_px4_sha!r}")

    recursive_status = run(["git", "-C", str(px4_dir), "submodule", "status", "--recursive"], project_root)
    recorded_status = str(px4.get("recursive_submodule_status", "")).strip()
    if recorded_status != "initialized-clean" and recursive_status != recorded_status:
        fail("manifest recursive_submodule_status differs from live git output")
    bad = [line for line in recursive_status.splitlines() if line[:1] in ("+", "-", "U")]
    if bad:
        fail("PX4 recursive submodules contain uninitialized, divergent, or conflicted entries")

    validate_checksums(project_root, data.get("migrated_source_files"), "migrated_source_files")
    validate_checksums(project_root, data.get("simulation_assets"), "simulation_assets")
    validate_checksums(project_root, data.get("vision_model_assets"), "vision_model_assets")

    if data.get("selected_plane_sdf", {}).get("source_sha256") != "17b08941a2d479f1ccd47e6d08fe354a754e9fc331e5dc4dbd8302dd7eb87dc6":
        fail("selected_plane_sdf does not lock the required Tools/.../models/plane/plane.sdf SHA")
    if data.get("selected_plane_sdf", {}).get("rejected_runway_gazebo_assets_sha256") == data.get("selected_plane_sdf", {}).get("source_sha256"):
        fail("selected and rejected plane SDF checksums unexpectedly match")

    validate_launch_parameters(project_root, data)
    for key, expected in REQUIRED_ADAPTER_PARAMS.items():
        nearly_equal(data.get("adapter_parameters", {}).get(key), expected, f"adapter_parameters.{key}")
    validate_pose(data)

    topics = data.get("topic_contract") or []
    topic_names = {entry.get("name") if isinstance(entry, dict) else entry for entry in topics}
    for topic in REQUIRED_TOPICS:
        if topic not in topic_names:
            fail(f"topic_contract missing {topic}")
    rosbag_topics = set(data.get("rosbag_topics") or [])
    for topic in REQUIRED_TOPICS:
        if topic not in rosbag_topics:
            fail(f"rosbag_topics missing {topic}")

    launch = data.get("launch_entrypoints") or {}
    for key in ("terminal1", "terminal2"):
        rel = launch.get(key, {}).get("path")
        if not rel or not (project_root / rel).exists():
            fail(f"launch_entrypoints.{key}.path missing or nonexistent")
    print("phase1 manifest validation passed")


if __name__ == "__main__":
    main()

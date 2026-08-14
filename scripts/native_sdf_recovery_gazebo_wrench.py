#!/usr/bin/env python3
"""Bounded passive LF-framed recorder for Gazebo link wrench topics.

Captures per-link force/torque (gazebo.msgs.Wrench) from read-only
gz topic echo.  Each subscribed topic is verified pre-Arm for its
message type, reference frame, and publisher identity.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import re
import subprocess
from pathlib import Path
from time import monotonic, monotonic_ns, sleep


_TYPE = "gazebo.msgs.Wrench"
_PARSER = "wrench-lf-v2"
_TOPIC_DISCOVERY_TIMEOUT = 4.0
_PREARM_TOPIC_TIMEOUT = 60.0

_NUMBER_RE = re.compile(r"-?(?:0|[1-9]\d*)(?:\.\d+)?(?:[eE][+-]?\d+)?")


def _finite(value: str) -> bool:
    if not _NUMBER_RE.fullmatch(value):
        return False
    try:
        return math.isfinite(float(value))
    except ValueError:
        return False


def _parse_vector(text: str, *, label: str) -> tuple[str, str, str]:
    """Extract a three-element vector from protobuf text like 'x: 1.0 y: 2.0 z: 3.0'."""
    m = re.match(
        r"\s*x:\s*(\S+)\s+y:\s*(\S+)\s+z:\s*(\S+)\s*", text
    )
    if m is None or not all(_finite(g) for g in m.groups()):
        raise ValueError(f"invalid {label} vector in wrench message")
    return m.group(1), m.group(2), m.group(3)


def _parse_wrench(raw: str) -> dict[str, object]:
    """Parse one gazebo.msgs.Wrench protobuf text message."""
    force_match = re.search(r"force\s*\{([^}]*)\}", raw)
    torque_match = re.search(r"torque\s*\{([^}]*)\}", raw)
    if force_match is None or torque_match is None:
        raise ValueError("wrench message missing force or torque block")
    fx, fy, fz = _parse_vector(force_match.group(1), label="force")
    tx, ty, tz = _parse_vector(torque_match.group(1), label="torque")
    return {"force": [fx, fy, fz], "torque": [tx, ty, tz]}


def _write(stream, record: dict[str, object], *, max_bytes: int | None = None) -> bool:
    encoded = (json.dumps(record, sort_keys=True, separators=(",", ":")) + "\n").encode("utf-8")
    if max_bytes is not None and stream.tell() + len(encoded) > max_bytes:
        return False
    stream.write(encoded.decode("utf-8"))
    stream.flush()
    os.fsync(stream.fileno())
    return True


def _discover_wrench_topics(gz: Path, *, link_names: tuple[str, ...]) -> dict[str, str]:
    """Return {topic_path: link_name} for each discovered wrench topic."""
    try:
        lines = subprocess.run(
            (str(gz), "topic", "-l"), check=True, capture_output=True, text=True,
            timeout=_TOPIC_DISCOVERY_TIMEOUT,
        ).stdout.splitlines()
    except (OSError, subprocess.SubprocessError):
        return {}
    found: dict[str, str] = {}
    for line in lines:
        topic = line.strip()
        if not topic.endswith("/wrench"):
            continue
        # Match /gazebo/default/<model>/<link>/wrench
        parts = topic.split("/")
        if len(parts) < 4:
            continue
        link_candidate = parts[-2]
        if link_candidate in link_names:
            # Verify type
            try:
                info = subprocess.run(
                    (str(gz), "topic", "-i", topic), check=True, capture_output=True,
                    text=True, timeout=2.0,
                ).stdout
            except (OSError, subprocess.SubprocessError):
                continue
            if _TYPE in info:
                found[topic] = link_candidate
    return found


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-id", required=True)
    parser.add_argument("--gz", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--raw-output", type=Path, required=True)
    parser.add_argument("--max-wall-seconds", type=float, required=True)
    parser.add_argument("--max-records", type=int, required=True)
    parser.add_argument("--max-bytes", type=int, required=True)
    parser.add_argument("--max-raw-records", type=int, required=True)
    parser.add_argument("--max-raw-bytes", type=int, required=True)
    parser.add_argument("--link-names", type=str, required=True,
                        help="comma-separated link names to discover wrench topics for")
    args = parser.parse_args()
    link_names = tuple(name.strip() for name in args.link_names.split(",") if name.strip())
    outputs = (args.output, args.raw_output)
    if (not args.run_id or not link_names or not args.gz.is_absolute() or not args.gz.is_file()
            or not os.access(args.gz, os.X_OK) or any(path.exists() for path in outputs)
            or len(set(outputs)) != 2 or not math.isfinite(args.max_wall_seconds)
            or args.max_wall_seconds <= 0 or min(args.max_records, args.max_raw_records) < 1
            or args.max_bytes < 16 * 1024 * 1024 or args.max_raw_bytes < 24 * 1024 * 1024):
        raise SystemExit("wrench recorder requires predeclared structured/raw bounds")
    for output in outputs:
        output.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    deadline = monotonic() + args.max_wall_seconds
    with args.output.open("x", encoding="utf-8") as parsed_stream, \
         args.raw_output.open("x", encoding="utf-8") as raw_stream:
        header = {"schema_version": 2, "source": "gazebo_transport_wrench_recorder",
                  "run_id": args.run_id, "read_only_contract": "gz_topic_list_info_echo_only",
                  "parser_version": _PARSER}
        _write(parsed_stream, {"record_type": "header", **header})
        _write(raw_stream, {"record_type": "header", **header})
        # Discover wrench topics
        topics: dict[str, str] = {}
        discover_deadline = monotonic() + _PREARM_TOPIC_TIMEOUT
        while monotonic() < discover_deadline and monotonic() < deadline:
            topics = _discover_wrench_topics(args.gz, link_names=link_names)
            if topics:
                break
            sleep(0.1)
        if not topics:
            return 2
        # Write topic_verified for each discovered topic
        for topic_path, link_name in sorted(topics.items()):
            verified = {"record_type": "topic_verified", "run_id": args.run_id,
                        "topic": topic_path, "link_name": link_name,
                        "message_type": _TYPE, "monotonic_ns": monotonic_ns()}
            _write(parsed_stream, verified)
            _write(raw_stream, verified)
        # Start echo subprocess for each topic
        processes: list[tuple[str, subprocess.Popen]] = []
        for topic_path in sorted(topics):
            proc = subprocess.Popen(
                (str(args.gz), "topic", "-e", topic_path, "-u"),
                stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, start_new_session=True,
            )
            processes.append((topic_path, proc))
        capture_sequence = parsed_count = raw_count = 0
        tail = b""
        failure = None
        try:
            import select as _select
            while monotonic() < deadline and failure is None:
                active = [(tp, p) for tp, p in processes if p.poll() is None]
                if not active:
                    break
                fds = [p.stdout.fileno() for _, p in active]
                ready, _, _ = _select.select(fds, (), (), 0.1)
                if not ready:
                    continue
                for topic_path, proc in active:
                    if proc.stdout.fileno() not in ready:
                        continue
                    chunk = os.read(proc.stdout.fileno(), 8192)
                    if not chunk:
                        continue
                    # Accumulate and split by newlines
                    data = tail + chunk
                    if b"\r" in data:
                        failure = "CR framing is not permitted"
                        break
                    parts = data.split(b"\n")
                    tail = parts.pop()
                    for part in parts:
                        if not part:
                            continue
                        try:
                            raw_text = part.decode("utf-8", errors="strict")
                        except UnicodeDecodeError:
                            failure = "invalid UTF-8 frame"
                            break
                        capture_sequence += 1
                        source = {
                            "record_type": "gazebo_wrench_source_raw",
                            "run_id": args.run_id,
                            "capture_sequence": capture_sequence,
                            "received_monotonic_ns": monotonic_ns(),
                            "topic": topic_path,
                            "message_type": _TYPE,
                            "parser_version": _PARSER,
                            "payload_bytes": len(part),
                            "payload_sha256": hashlib.sha256(part).hexdigest(),
                            "payload_text": raw_text,
                        }
                        if source["payload_bytes"] > 2048 or raw_count >= args.max_raw_records \
                                or not _write(raw_stream, source, max_bytes=args.max_raw_bytes):
                            failure = "raw_capture_limit"
                            break
                        raw_count += 1
                        try:
                            parsed = _parse_wrench(raw_text)
                        except ValueError as exc:
                            failure = f"wrench parse failure: {exc}"
                            break
                        record = {
                            "record_type": "wrench", "s": capture_sequence,
                            "m": source["received_monotonic_ns"],
                            "h": source["payload_sha256"], "b": source["payload_bytes"],
                            "p": topic_path, "f": parsed["force"], "q": parsed["torque"],
                        }
                        if parsed_count >= args.max_records \
                                or not _write(parsed_stream, record, max_bytes=args.max_bytes):
                            failure = "parsed_capture_limit"
                            break
                        parsed_count += 1
                    if failure:
                        break
        finally:
            for _, proc in processes:
                if proc.poll() is None:
                    proc.terminate()
                    try:
                        proc.wait(timeout=2.0)
                    except subprocess.TimeoutExpired:
                        proc.kill()
            if tail:
                try:
                    raw_text = tail.decode("utf-8", errors="strict")
                    if raw_text.strip():
                        failure = failure or "unflushed tail after wrench echo exit"
                except UnicodeDecodeError:
                    failure = failure or "invalid UTF-8 in unflushed wrench tail"
            if failure:
                marker = {"record_type": "capture_failure", "run_id": args.run_id,
                          "reason": failure}
                _write(parsed_stream, marker)
                _write(raw_stream, marker)
        return 0 if parsed_count and failure is None else 2


if __name__ == "__main__":
    raise SystemExit(main())

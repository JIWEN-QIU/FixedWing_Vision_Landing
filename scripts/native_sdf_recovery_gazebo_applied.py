#!/usr/bin/env python3
"""Bounded passive LF-framed recorder for existing Gazebo applied-actuator traces."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import re
import select
import subprocess
from pathlib import Path
from time import monotonic, monotonic_ns, sleep


_TOPIC_SUFFIX = "/phase4/applied_sequence"
_TYPE = "gazebo.msgs.GzString"
_PARSER = "applied-lf-v2"
_DATA = re.compile(r'^data:\s*"((?:\\.|[^"\\])*)"\s*$')
_RECEIVE_MARKER = re.compile(r"^seq=[1-9][0-9]* hrt_us=[0-9]+$")
_FIELD = re.compile(r"(?:^|\s)(seq|hrt_us|sim_time_usec|channel|type|action|target|current|error|applied)=([^\s]+)")
_NUMBER = re.compile(r"-?(?:0|[1-9]\d*)(?:\.\d+)?(?:[eE][+-]?\d+)?")
_FLUSH_INTERVAL_SECONDS = 0.05
_FSYNC_INTERVAL_SECONDS = 0.5


class CaptureError(ValueError): pass


class _JsonlWriter:
    """Bounded append writer with periodic durability and a final forced sync."""

    def __init__(self, stream, *, clock=monotonic) -> None:
        self.stream = stream
        self.clock = clock
        now = clock()
        self.next_flush = now + _FLUSH_INTERVAL_SECONDS
        self.next_fsync = now + _FSYNC_INTERVAL_SECONDS

    def write(self, record: dict[str, object], *, max_bytes: int | None = None) -> bool:
        encoded = (json.dumps(record, sort_keys=True, separators=(",", ":")) + "\n").encode("utf-8")
        if max_bytes is not None and self.stream.tell() + len(encoded) > max_bytes:
            return False
        self.stream.write(encoded.decode("utf-8"))
        self._sync_due()
        return True

    def _sync_due(self) -> None:
        now = self.clock()
        if now >= self.next_flush:
            self.stream.flush()
            self.next_flush = now + _FLUSH_INTERVAL_SECONDS
        if now >= self.next_fsync:
            self.stream.flush()
            os.fsync(self.stream.fileno())
            self.next_fsync = now + _FSYNC_INTERVAL_SECONDS

    def finalize(self) -> None:
        self.stream.flush()
        os.fsync(self.stream.fileno())


def _encoded_size(record: dict[str, object]) -> int:
    return len((json.dumps(record, sort_keys=True, separators=(",", ":")) + "\n").encode("utf-8"))


def _topic(gz: Path) -> str | None:
    try: lines = subprocess.run((str(gz), "topic", "-l"), check=True, capture_output=True, text=True, timeout=2.0).stdout.splitlines()
    except (OSError, subprocess.SubprocessError): return None
    candidates = tuple(line.strip() for line in lines if line.strip().endswith(_TOPIC_SUFFIX))
    return candidates[0] if len(candidates) == 1 else None


def _type_is_gzstring(gz: Path, topic: str) -> bool:
    try: info = subprocess.run((str(gz), "topic", "-i", topic), check=True, capture_output=True, text=True, timeout=2.0).stdout
    except (OSError, subprocess.SubprocessError): return False
    return _TYPE in info


def _value(text: str, *, unavailable: bool = False) -> str | None:
    if unavailable and text == "nan": return None
    if not _NUMBER.fullmatch(text) or not math.isfinite(float(text)): raise CaptureError("non-finite or malformed actuator value")
    return text


def _parse_data(escaped_data: str) -> dict[str, object]:
    try: data = json.loads('"' + escaped_data + '"')
    except json.JSONDecodeError as exc: raise CaptureError("invalid GzString data escaping") from exc
    tokens = _FIELD.findall(data)
    fields = dict(tokens)
    required = ("seq", "hrt_us", "sim_time_usec", "channel", "type", "action", "target", "current", "error", "applied")
    if len(tokens) != len(fields) or any(key not in fields for key in required): raise CaptureError("missing or duplicate actuator field")
    if any(match.group(0).strip() != f"{key}={value}" for match, (key, value) in zip(_FIELD.finditer(data), tokens)): raise CaptureError("ambiguous actuator field")
    try: integers = {key: int(fields[key]) for key in ("seq", "hrt_us", "sim_time_usec", "channel")}
    except ValueError as exc: raise CaptureError("nonintegral actuator identity") from exc
    if min(integers.values()) < 0: raise CaptureError("negative actuator identity")
    current, error = _value(fields["current"], unavailable=True), _value(fields["error"], unavailable=True)
    return {**integers, "type": fields["type"], "action": fields["action"], "target": _value(fields["target"]),
            "current": current, "error": error, "applied": _value(fields["applied"]), "data": data}


def _is_receive_marker(raw: str) -> bool:
    """Return whether an exact GazeboMavlinkInterface receive marker was seen.

    The plugin publishes this short provenance marker before its per-channel
    application records on the same read-only topic.  It has no applied joint
    state, so it remains raw-only rather than being a malformed actuator frame.
    """
    match = _DATA.fullmatch(raw)
    if match is None:
        return False
    try:
        data = json.loads('"' + match.group(1) + '"')
    except json.JSONDecodeError:
        return False
    return isinstance(data, str) and _RECEIVE_MARKER.fullmatch(data) is not None


def _tail_is_failure(tail: bytes, *, intentionally_stopped: bool) -> bool:
    """A partial callback is only corrupt when the echo exited on its own."""
    return bool(tail) and not intentionally_stopped


def _source_record(run_id: str, capture_sequence: int, topic: str, raw: str) -> dict[str, object]:
    encoded = raw.encode("utf-8")
    return {"record_type": "gazebo_applied_source_raw", "run_id": run_id, "capture_sequence": capture_sequence,
            "received_monotonic_ns": monotonic_ns(), "topic": topic, "message_type": _TYPE, "parser_version": _PARSER,
            "payload_bytes": len(encoded), "payload_sha256": hashlib.sha256(encoded).hexdigest(), "payload_text": raw}


def _record(run_id: str, sequence: int, topic: str, raw: str,
            source: dict[str, object] | None = None) -> dict[str, object] | None:
    """Parse one complete source GzString callback, preserving its exact raw reference."""
    match = _DATA.fullmatch(raw)
    if match is None: return None
    try: parsed = _parse_data(match.group(1))
    except CaptureError: return None
    source = source or _source_record(run_id, sequence, topic, raw)
    record = {"record_type": "applied", "s": sequence, "m": source["received_monotonic_ns"],
              "t": int(parsed["sim_time_usec"]) * 1_000, "h": source["payload_sha256"], "b": source["payload_bytes"],
              "q": parsed["seq"], "u": parsed["hrt_us"], "c": parsed["channel"], "y": parsed["type"],
              "a": parsed["action"], "x": parsed["target"], "i": parsed["current"], "e": parsed["error"], "p": parsed["applied"]}
    if _encoded_size(record) > 512: raise CaptureError("applied record exceeds format bound")
    return record


def _compact(record: dict[str, object]) -> dict[str, object]: return dict(record)


def _frames(buffer: bytes, chunk: bytes, *, eof: bool = False) -> tuple[list[str], bytes]:
    data = buffer + chunk
    if b"\r" in data: raise CaptureError("CR framing is not permitted")
    parts = data.split(b"\n"); tail = parts.pop()
    if eof and tail: raise CaptureError("unterminated EOF tail")
    try:
        if any(not part for part in parts): raise CaptureError("empty LF frame")
        return [part.decode("utf-8", errors="strict") for part in parts], tail
    except UnicodeDecodeError as exc: raise CaptureError("invalid UTF-8 frame") from exc


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-id", required=True); parser.add_argument("--gz", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True); parser.add_argument("--raw-output", type=Path, required=True)
    parser.add_argument("--max-wall-seconds", type=float, required=True); parser.add_argument("--max-records", type=int, required=True)
    parser.add_argument("--max-bytes", type=int, required=True); parser.add_argument("--max-raw-records", type=int, required=True)
    parser.add_argument("--max-raw-bytes", type=int, required=True); parser.add_argument("--expected-channels", type=str, required=True)
    args = parser.parse_args(); outputs = (args.output, args.raw_output)
    try: expected_channels = {int(c.strip()) for c in args.expected_channels.split(",") if c.strip()}
    except ValueError: raise SystemExit("--expected-channels must be a comma-separated integer list")
    if (not args.run_id or len(expected_channels) < 2 or not args.gz.is_absolute() or not args.gz.is_file() or not os.access(args.gz, os.X_OK) or any(path.exists() for path in outputs) or len(set(outputs)) != 2 or not math.isfinite(args.max_wall_seconds) or args.max_wall_seconds <= 0 or min(args.max_records, args.max_raw_records) < 1 or args.max_bytes < 24 * 1024 * 1024 or args.max_raw_bytes < 40 * 1024 * 1024):
        raise SystemExit("applied recorder requires the predeclared multi-channel structured/raw bounds")
    for output in outputs: output.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    deadline = monotonic() + args.max_wall_seconds
    with args.output.open("x", encoding="utf-8") as parsed_stream, args.raw_output.open("x", encoding="utf-8") as raw_stream:
        parsed_writer = _JsonlWriter(parsed_stream)
        raw_writer = _JsonlWriter(raw_stream)
        header = {"schema_version": 2, "source": "gazebo_transport_applied_recorder", "run_id": args.run_id, "read_only_contract": "gz_topic_list_info_echo_only", "parser_version": _PARSER}
        parsed_writer.write({"record_type": "header", **header}); raw_writer.write({"record_type": "header", **header})
        topic = None
        while monotonic() < deadline and topic is None:
            candidate = _topic(args.gz); topic = candidate if candidate is not None and _type_is_gzstring(args.gz, candidate) else None
            if topic is None: sleep(0.1)
        if topic is None: return 2
        verified = {"record_type": "topic_verified", "run_id": args.run_id, "topic": topic, "message_type": _TYPE, "monotonic_ns": monotonic_ns()}
        parsed_writer.write(verified); raw_writer.write(verified)
        process = subprocess.Popen((str(args.gz), "topic", "-e", topic, "-u"), stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, start_new_session=True)
        capture_sequence = parsed_count = raw_count = 0; tail = b""; failure = None; last_sim_ns = None
        try:
            while monotonic() < deadline and process.poll() is None and failure is None:
                ready, _, _ = select.select((process.stdout,), (), (), 0.1)
                if not ready: continue
                chunk = os.read(process.stdout.fileno(), 16_384)
                if not chunk: break
                frames, tail = _frames(tail, chunk)
                for raw in frames:
                    capture_sequence += 1; source = _source_record(args.run_id, capture_sequence, topic, raw)
                    if source["payload_bytes"] > 1_024 or raw_count >= args.max_raw_records or not raw_writer.write(source, max_bytes=args.max_raw_bytes): failure = "raw_capture_limit"; break
                    raw_count += 1
                    record = _record(args.run_id, capture_sequence, topic, raw, source)
                    if record is None:
                        if _is_receive_marker(raw):
                            continue
                        failure = "malformed_applied_frame"; break
                    sim_ns = int(record["t"])
                    reordered = last_sim_ns is not None and sim_ns < last_sim_ns
                    last_sim_ns = sim_ns if last_sim_ns is None else max(last_sim_ns, sim_ns)
                    # Record every channel whose identity matches the predeclared set.
                    if record["c"] not in expected_channels:
                        continue
                    valid_type = record["y"] in ("position_kinematic", "position", "velocity")
                    valid_action = record["a"] in ("SetPosition", "SetForce")
                    if not valid_type or not valid_action: failure = "applied_identity_drift"; break
                    record["r"] = reordered
                    if parsed_count >= args.max_records or not parsed_writer.write(record, max_bytes=args.max_bytes): failure = "parsed_capture_limit"; break
                    parsed_count += 1
        except CaptureError as exc: failure = str(exc)
        finally:
            intentionally_stopped = process.poll() is None
            if _tail_is_failure(tail, intentionally_stopped=intentionally_stopped):
                try: _frames(tail, b"", eof=True)
                except CaptureError as exc: failure = failure or str(exc)
            if failure:
                marker = {"record_type": "capture_failure", "run_id": args.run_id, "reason": failure}; parsed_writer.write(marker); raw_writer.write(marker)
            parsed_writer.finalize()
            raw_writer.finalize()
            if process.poll() is None:
                process.terminate()
                try: process.wait(timeout=2.0)
                except subprocess.TimeoutExpired: process.kill()
        return 0 if parsed_count and failure is None else 2


if __name__ == "__main__": raise SystemExit(main())

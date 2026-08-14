#!/usr/bin/env python3
"""Bounded read-only recorder for LF-framed Gazebo Classic Contacts callbacks.

The only subprocess operations are ``gz topic -l``, ``-i``, and ``-e``.  A
complete callback is persisted before it is parsed; malformed framing or a
parser failure is a capture failure, never a best-effort contact sample.
"""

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


_CONTACT_SUFFIX = "/physics/contacts"
_TYPE = "gazebo.msgs.Contacts"
_PARSER = "contacts-lf-v2"
_INTEGER = re.compile(r"-?\d+")
_NUMBER = re.compile(r"-?(?:0|[1-9]\d*)(?:\.\d+)?(?:[eE][+-]?\d+)?")


class CaptureError(ValueError):
    """A source frame cannot be represented by the evidence contract."""


def _write(stream, record: dict[str, object], *, max_bytes: int | None = None) -> bool:
    encoded = (json.dumps(record, sort_keys=True, separators=(",", ":")) + "\n").encode("utf-8")
    if max_bytes is not None and stream.tell() + len(encoded) > max_bytes:
        return False
    stream.write(encoded.decode("utf-8"))
    stream.flush()
    os.fsync(stream.fileno())
    return True


def _encoded_size(record: dict[str, object]) -> int:
    return len((json.dumps(record, sort_keys=True, separators=(",", ":")) + "\n").encode("utf-8"))


def _topic(gz: Path) -> str | None:
    try:
        listed = subprocess.run((str(gz), "topic", "-l"), check=True, capture_output=True, text=True, timeout=2.0).stdout.splitlines()
    except (OSError, subprocess.SubprocessError):
        return None
    candidates = tuple(line.strip() for line in listed if line.strip().endswith(_CONTACT_SUFFIX))
    return candidates[0] if len(candidates) == 1 else None


def _type_is_contacts(gz: Path, topic: str) -> bool:
    try:
        info = subprocess.run((str(gz), "topic", "-i", topic), check=True, capture_output=True, text=True, timeout=2.0).stdout
    except (OSError, subprocess.SubprocessError):
        return False
    return _TYPE in info


def _blocks(text: str, name: str, *, depth: int | None = None) -> list[str]:
    """Return balanced ``name { ... }`` payloads, optionally at one depth."""
    masked = list(text)
    quoted = escaped = False
    for index, character in enumerate(text):
        if quoted:
            masked[index] = " "
            if escaped:
                escaped = False
            elif character == "\\":
                escaped = True
            elif character == '"':
                quoted = False
        elif character == '"':
            masked[index] = " "
            quoted = True
    if quoted:
        raise CaptureError("unterminated quoted string")
    syntax = "".join(masked)
    result: list[str] = []
    current_depth = index = 0
    while index < len(syntax):
        character = syntax[index]
        if character == "{":
            current_depth += 1; index += 1; continue
        if character == "}":
            current_depth -= 1
            if current_depth < 0: raise CaptureError("unbalanced braces")
            index += 1; continue
        match = re.match(r"[A-Za-z_][A-Za-z0-9_]*\s*\{", syntax[index:])
        if match is None:
            index += 1; continue
        token_name = match.group(0).split("{", 1)[0].strip()
        open_index = index + match.group(0).rfind("{")
        nesting, cursor = 1, open_index + 1
        while cursor < len(syntax) and nesting:
            nesting += (syntax[cursor] == "{") - (syntax[cursor] == "}")
            cursor += 1
        if nesting: raise CaptureError("unbalanced braces")
        if token_name == name and (depth is None or current_depth == depth):
            result.append(text[open_index + 1:cursor - 1])
        # Do not skip nested blocks: callers can request them by name.
        index += 1
    if current_depth != 0: raise CaptureError("unbalanced braces")
    return result


def _quoted(block: str, field: str) -> str:
    matches = re.findall(rf'\b{re.escape(field)}\s*:\s*"((?:\\.|[^"\\])*)"', block)
    if len(matches) != 1:
        raise CaptureError(f"expected exactly one {field}")
    try:
        return json.loads('"' + matches[0] + '"')
    except json.JSONDecodeError as exc:
        raise CaptureError("invalid quoted string") from exc


def _direct_quoted(block: str, field: str) -> str:
    """Read one quoted field at this protobuf block's direct depth only."""
    masked = list(block)
    depth = 0
    quoted = escaped = False
    for index, character in enumerate(block):
        if quoted:
            if depth:
                masked[index] = " "
            if escaped:
                escaped = False
            elif character == "\\":
                escaped = True
            elif character == '"':
                quoted = False
            continue
        if character == '"':
            if depth:
                masked[index] = " "
            quoted = True
        elif character == "{":
            masked[index] = " "
            depth += 1
        elif character == "}":
            masked[index] = " "
            depth -= 1
            if depth < 0:
                raise CaptureError("unbalanced braces")
        elif depth:
            masked[index] = " "
    if quoted or depth:
        raise CaptureError("unbalanced protobuf block")
    return _quoted("".join(masked), field)


def _finite(block: str, field: str) -> str:
    matches = re.findall(rf"\b{re.escape(field)}\s*:\s*({_NUMBER.pattern})\b", block)
    if len(matches) != 1:
        raise CaptureError(f"expected exactly one finite {field}")
    if not math.isfinite(float(matches[0])):
        raise CaptureError("non-finite numeric field")
    return matches[0]


def _vector(block: str, name: str) -> tuple[str, str, str]:
    values = _blocks(block, name)
    if len(values) != 1:
        raise CaptureError(f"expected exactly one {name}")
    return tuple(_finite(values[0], axis) for axis in ("x", "y", "z"))  # type: ignore[return-value]


def _outer_time(raw: str) -> int:
    times = _blocks(raw, "time", depth=0)
    if len(times) != 1:
        raise CaptureError("expected exactly one outer time")
    sec_text = _finite(times[0], "sec")
    nsec_text = _finite(times[0], "nsec")
    if not _INTEGER.fullmatch(sec_text) or not _INTEGER.fullmatch(nsec_text):
        raise CaptureError("outer clock is not integral")
    sec, nsec = int(sec_text), int(nsec_text)
    if sec < 0 or nsec < 0 or nsec >= 1_000_000_000:
        raise CaptureError("invalid outer clock")
    return sec * 1_000_000_000 + nsec


def _tail_is_failure(tail: bytes, *, intentionally_stopped: bool) -> bool:
    """A partial callback is only corrupt when the echo exited on its own."""
    return bool(tail) and not intentionally_stopped


def _parse_contacts(raw: str, sim_ns: int) -> list[dict[str, object]]:
    parsed: list[dict[str, object]] = []
    for ordinal, contact in enumerate(_blocks(raw, "contact", depth=0), start=1):
        collision1, collision2 = _quoted(contact, "collision1"), _quoted(contact, "collision2")
        depth = _finite(contact, "depth")
        if float(depth) < 0:
            raise CaptureError("negative depth")
        wrenches = _blocks(contact, "wrench", depth=0)
        if len(wrenches) != 1:
            raise CaptureError("expected exactly one wrench")
        if _direct_quoted(wrenches[0], "body_1_name") != collision1:
            raise CaptureError("body_1_name does not match collision1")
        body1 = _blocks(wrenches[0], "body_1_wrench")
        if len(body1) != 1:
            raise CaptureError("expected exactly one body_1_wrench")
        parsed.append({"o": ordinal, "t": sim_ns, "c1": collision1, "c2": collision2,
                       "d": depth, "f": _vector(body1[0], "force"), "q": _vector(body1[0], "torque")})
    return parsed


def _source_record(run_id: str, capture_sequence: int, topic: str, raw: str) -> dict[str, object]:
    encoded = raw.encode("utf-8")
    return {"record_type": "gazebo_contact_source_raw", "run_id": run_id, "capture_sequence": capture_sequence,
            "received_monotonic_ns": monotonic_ns(), "topic": topic, "message_type": _TYPE,
            "parser_version": _PARSER, "payload_bytes": len(encoded), "payload_sha256": hashlib.sha256(encoded).hexdigest(),
            "payload_text": raw}


def _contact_records(run_id: str, capture_sequence: int, topic: str, raw: str,
                     collision_ids: dict[str, int] | None = None,
                     received_monotonic_ns: int | None = None) -> list[dict[str, object]]:
    """Parse one complete LF callback into independently replayable contacts."""
    if not raw:
        raise CaptureError("empty callback")
    raw.encode("utf-8", errors="strict")
    sim_ns = _outer_time(raw)
    source = _source_record(run_id, capture_sequence, topic, raw)
    if received_monotonic_ns is not None:
        source["received_monotonic_ns"] = received_monotonic_ns
    contacts = _parse_contacts(raw, sim_ns)
    digest, size = source["payload_sha256"], source["payload_bytes"]
    names = sorted({str(contact[key]) for contact in contacts for key in ("c1", "c2")})
    ids = collision_ids if collision_ids is not None else {name: index for index, name in enumerate(names)}
    if any(str(contact[key]) not in ids for contact in contacts for key in ("c1", "c2")):
        raise CaptureError("collision name missing from predeclared dictionary")
    records = [{"record_type": "contact", "s": capture_sequence, "o": contact["o"],
                "m": source["received_monotonic_ns"], "t": sim_ns, "h": digest, "b": size,
                "a": ids[str(contact["c1"])], "z": ids[str(contact["c2"])], "d": contact["d"],
                "f": contact["f"], "q": contact["q"]} for contact in contacts]
    if any(_encoded_size(record) > 512 for record in records):
        raise CaptureError("contact record exceeds format bound")
    return records


def _contact_record(run_id: str, sequence: int, topic: str, raw: str) -> dict[str, object] | None:
    """Compatibility helper for old offline tests; new callers use structured records."""
    try:
        records = _contact_records(run_id, sequence, topic, raw)
    except CaptureError:
        return None
    return records[0] if records else None


def _compact(record: dict[str, object]) -> dict[str, object]:
    """Compatibility no-op: structured records already carry raw provenance."""
    return dict(record)


def _frames(buffer: bytes, chunk: bytes, *, eof: bool = False) -> tuple[list[str], bytes]:
    """Decode exactly one UTF-8 LF-delimited ShortDebugString per callback."""
    data = buffer + chunk
    if b"\r" in data:
        raise CaptureError("CR framing is not permitted")
    parts = data.split(b"\n")
    tail = parts.pop()
    if eof and tail:
        raise CaptureError("unterminated EOF tail")
    try:
        if any(not part for part in parts):
            raise CaptureError("empty LF frame")
        return [part.decode("utf-8", errors="strict") for part in parts], tail
    except UnicodeDecodeError as exc:
        raise CaptureError("invalid UTF-8 frame") from exc


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-id", required=True)
    parser.add_argument("--gz", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True, help="structured contact records")
    parser.add_argument("--raw-output", type=Path, required=True, help="one complete source callback per record")
    parser.add_argument("--collision-name", action="append", default=[],
                        help="predeclared collision dictionary entries; repeat once per name")
    parser.add_argument("--max-wall-seconds", type=float, required=True)
    parser.add_argument("--max-records", type=int, required=True)
    parser.add_argument("--max-bytes", type=int, required=True)
    parser.add_argument("--max-raw-records", type=int, required=True)
    parser.add_argument("--max-raw-bytes", type=int, required=True)
    args = parser.parse_args()
    outputs = (args.output, args.raw_output)
    if (not args.run_id or not args.gz.is_absolute() or not args.gz.is_file() or not os.access(args.gz, os.X_OK)
            or any(path.exists() for path in outputs) or len(set(outputs)) != 2 or not math.isfinite(args.max_wall_seconds)
            or args.max_wall_seconds <= 0 or min(args.max_records, args.max_raw_records) < 1 or not args.collision_name
            or len(set(args.collision_name)) != len(args.collision_name)
            or args.max_bytes < 64 * 1024 * 1024 or args.max_raw_bytes < 128 * 1024 * 1024):
        raise SystemExit("contact recorder requires absent independently bounded structured/raw outputs")
    args.output.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    args.raw_output.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    deadline = monotonic() + args.max_wall_seconds
    with args.output.open("x", encoding="utf-8") as parsed_stream, args.raw_output.open("x", encoding="utf-8") as raw_stream:
        collision_ids = {name: index for index, name in enumerate(args.collision_name)}
        header = {"schema_version": 2, "source": "gazebo_transport_contacts_recorder", "run_id": args.run_id,
                  "read_only_contract": "gz_topic_list_info_echo_only", "parser_version": _PARSER,
                  "dictionary": {"collisions": args.collision_name}}
        _write(parsed_stream, {"record_type": "header", **header})
        _write(raw_stream, {"record_type": "header", **header})
        topic = None
        while monotonic() < deadline and topic is None:
            candidate = _topic(args.gz)
            topic = candidate if candidate is not None and _type_is_contacts(args.gz, candidate) else None
            if topic is None:
                sleep(0.1)
        if topic is None:
            return 2
        verified = {"record_type": "topic_verified", "run_id": args.run_id, "topic": topic, "message_type": _TYPE, "monotonic_ns": monotonic_ns()}
        _write(parsed_stream, verified); _write(raw_stream, verified)
        process = subprocess.Popen((str(args.gz), "topic", "-e", topic, "-u"), stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, start_new_session=True)
        capture_sequence = parsed_count = raw_count = 0
        tail, failure = b"", None
        try:
            while monotonic() < deadline and process.poll() is None and failure is None:
                readable, _, _ = select.select((process.stdout,), (), (), 0.1)
                if not readable:
                    continue
                chunk = os.read(process.stdout.fileno(), 16_384)
                if not chunk:
                    break
                frames, tail = _frames(tail, chunk)
                for raw in frames:
                    capture_sequence += 1
                    source = _source_record(args.run_id, capture_sequence, topic, raw)
                    if source["payload_bytes"] > 3_072 or raw_count >= args.max_raw_records or not _write(raw_stream, source, max_bytes=args.max_raw_bytes):
                        failure = "raw_capture_limit"; break
                    raw_count += 1
                    sim_ns = _outer_time(raw)
                    records = _contact_records(
                        args.run_id, capture_sequence, topic, raw, collision_ids,
                        received_monotonic_ns=source["received_monotonic_ns"],
                    )
                    if parsed_count + len(records) > args.max_records or any(not _write(parsed_stream, record, max_bytes=args.max_bytes) for record in records):
                        failure = "parsed_capture_limit"; break
                    parsed_count += len(records)
        except CaptureError as exc:
            failure = str(exc)
        finally:
            intentionally_stopped = process.poll() is None
            if _tail_is_failure(tail, intentionally_stopped=intentionally_stopped):
                try:
                    _frames(tail, b"", eof=True)
                except CaptureError as exc:
                    failure = failure or str(exc)
            if failure:
                marker = {"record_type": "capture_failure", "run_id": args.run_id, "reason": failure}
                _write(parsed_stream, marker); _write(raw_stream, marker)
            if process.poll() is None:
                process.terminate()
                try: process.wait(timeout=2.0)
                except subprocess.TimeoutExpired: process.kill()
        return 0 if raw_count and failure is None else 2


if __name__ == "__main__":
    raise SystemExit(main())

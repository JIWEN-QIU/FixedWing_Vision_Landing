#!/usr/bin/env python3
"""Re-encode a patch emitted by step12/regenerate_patches.sh into its opposite direction.

Why this is a re-encoding and not a guess
-----------------------------------------
regenerate_patches.sh emits the two halves from the SAME per-file diff with the two --label
arguments exchanged:

    forward:  diff -u --label "a/$rel" --label "b/$rel" "$pre"  "$live"   >> $FWD
    reverse:  diff -u --label "b/$rel" --label "a/$rel" "$live" "$pre"    >> $REV

Exchanging the labels and the file operands leaves the diffed *content* untouched, so the two byte
streams differ in exactly three mechanical ways:

  1. the two header lines carry the same labels, swapped:
         `--- b/X`,`+++ a/X`   ->   `--- a/X`,`+++ b/X`
  2. each hunk header has its two ranges exchanged:
         `@@ -OLD +NEW @@`     ->   `@@ -NEW +OLD @@`
  3. within each change region of a hunk, the two groups trade places AND flip sign.
     A unified diff prints a change region as every `-` line first, then every `+` line. Reversing
     the diff makes the old side's lines the `+` group, so the region must be re-emitted as
     (old `+` group -> `-`) followed by (old `-` group -> `+`). Flipping the signs in place instead
     would leave `+` before `-`, which is not the form diff emits. Context lines and `\\ No newline`
     markers keep their positions; a marker moves with the line it annotates.

Every body byte of the input is carried to the output verbatim -- no line is synthesised and none is
dropped -- so the two files are equal in length. That length invariant is asserted, as is the
"all `-` before all `+`" shape of every change region (which is what makes rule 3 well defined).

The transformation is proven exact before use, by applying it to the current pair -- whose halves
both exist on disk -- and requiring byte equality over the whole 804954-byte stream.

Usage: mirror_patch.py <in.patch> <out.patch>
"""

import re
import sys

HUNK = re.compile(r"^@@ -(\d+)(?:,(\d+))? \+(\d+)(?:,(\d+))? @@(.*)$")
NO_NEWLINE = "\\ No newline at end of file"


class Item:
    __slots__ = ("sign", "text", "markers")

    def __init__(self, sign, text):
        self.sign = sign      # '-', '+' or ' ' (context)
        self.text = text      # the line without its sign, newline included
        self.markers = []     # any following "\ No newline..." lines


def fmt_range(lineno, count):
    """GNU diff omits `,N` when N is 1 (e.g. `-1` for a one-line side) but keeps `,0`."""
    return f"{lineno}" if count == 1 else f"{lineno},{count}"


def reverse_region(items):
    """One change region: re-emit as (old `+` group -> `-`) then (old `-` group -> `+`)."""
    signs = [it.sign for it in items]
    last_minus = max((k for k, s in enumerate(signs) if s == "-"), default=-1)
    first_plus = min((k for k, s in enumerate(signs) if s == "+"), default=len(signs))
    if last_minus > first_plus:
        raise SystemExit(
            "change region is not 'all - then all +'; rule 3 is not well defined for it -- refusing"
        )
    out = []
    for it in items:
        if it.sign == "+":
            out.append("-" + it.text)
            out.extend(it.markers)
    for it in items:
        if it.sign == "-":
            out.append("+" + it.text)
            out.extend(it.markers)
    return out


def mirror(lines):
    out = []
    i, n = 0, len(lines)
    while i < n:
        if not lines[i].startswith("--- "):
            raise SystemExit(f"line {i + 1}: expected a '--- ' file header, got {lines[i][:80]!r}")
        if i + 1 >= n or not lines[i + 1].startswith("+++ "):
            raise SystemExit(f"line {i + 2}: expected a '+++ ' file header after {lines[i][:80]!r}")
        out.append("--- " + lines[i + 1][4:])   # forward's `--- a/X` is reverse's `+++ a/X`
        out.append("+++ " + lines[i][4:])
        i += 2
        while i < n and lines[i].startswith("@@"):
            m = HUNK.match(lines[i].rstrip("\n"))
            if not m:
                raise SystemExit(f"line {i + 1}: unparsable hunk header {lines[i][:80]!r}")
            old_l, old_c = int(m.group(1)), 1 if m.group(2) is None else int(m.group(2))
            new_l, new_c = int(m.group(3)), 1 if m.group(4) is None else int(m.group(4))
            tail = m.group(5)
            out.append(f"@@ -{fmt_range(new_l, new_c)} +{fmt_range(old_l, old_c)} @@{tail}\n")
            i += 1
            # Hunk counts are per SIDE, so each one counts the context lines as well as its own sign:
            # old_count = '-' lines + context, new_count = '+' lines + context. Counting signs alone
            # under-reads every hunk that has context, letting the loop run past its hunk and eat the
            # next file's `--- ` header as a '-' line.
            items, minus, plus, ctx = [], 0, 0, 0
            while (minus + ctx) < old_c or (plus + ctx) < new_c:
                if i >= n:
                    raise SystemExit(
                        f"line {i + 1}: patch truncated inside a hunk (wanted side lines "
                        f"-{old_c} +{new_c}, saw -{minus} +{plus} ctx {ctx})"
                    )
                raw = lines[i]
                if raw.startswith("\\"):
                    if not items:
                        raise SystemExit(f"line {i + 1}: no-newline marker before any body line")
                    items[-1].markers.append(raw)   # counts on neither side
                    i += 1
                    continue
                sign = raw[0] if raw else " "
                items.append(Item(sign, raw[1:]))
                if sign == "-":
                    minus += 1
                elif sign == "+":
                    plus += 1
                else:
                    ctx += 1
                i += 1
            while i < n and lines[i].startswith("\\"):   # a marker closing the hunk
                items[-1].markers.append(lines[i])
                i += 1
            if (minus + ctx) != old_c or (plus + ctx) != new_c:
                raise SystemExit(
                    f"line {i}: hunk ended off-count (side lines -{minus + ctx}/{old_c} "
                    f"+{plus + ctx}/{new_c}) -- refusing to emit a mis-aligned stream"
                )
            region = []
            for it in items:
                if it.sign == " ":
                    out.extend(reverse_region(region) if region else [])
                    region = []
                    out.append(it.sign + it.text)
                    out.extend(it.markers)
                else:
                    region.append(it)
            if region:
                out.extend(reverse_region(region))
        if i < n and not lines[i].startswith("--- "):
            raise SystemExit(
                f"line {i + 1}: expected the next '--- ' file header, got {lines[i][:80]!r} "
                "-- hunk boundaries are mis-aligned, refusing to emit"
            )
    return out


def main():
    if len(sys.argv) != 3:
        raise SystemExit("usage: mirror_patch.py <in.patch> <out.patch>")
    src, dst = sys.argv[1], sys.argv[2]
    with open(src, "r", encoding="utf-8", newline="") as fh:
        lines = fh.readlines()
    mirrored = mirror(lines)
    with open(dst, "w", encoding="utf-8", newline="") as fh:
        fh.writelines(mirrored)
    if len("".join(mirrored)) != len("".join(lines)):
        raise SystemExit("refusing: output is not the same length as the input")
    print(f"{len(lines)} lines in, {len(mirrored)} lines out, byte length preserved")


if __name__ == "__main__":
    main()

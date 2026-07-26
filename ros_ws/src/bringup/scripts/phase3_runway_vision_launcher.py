#!/usr/bin/env python3
"""Phase 3-only CPU policy wrapper for the preserved runway vision node."""

from __future__ import annotations

import os
from pathlib import Path
import runpy
import sys

import roslib.packages
import torch


def required_positive_integer(name: str) -> int:
    value = os.environ.get(name, "")
    if not value.isdecimal() or int(value) < 1:
        raise RuntimeError(f"{name} must be a positive integer")
    return int(value)


def main() -> None:
    # These calls occur before the preserved node imports its inference module.
    # A failed policy setup aborts this Phase 3-only process instead of silently
    # changing its scheduling contract.
    torch.set_num_threads(required_positive_integer("PHASE3_TORCH_NUM_THREADS"))
    torch.set_num_interop_threads(required_positive_integer("PHASE3_TORCH_INTEROP_THREADS"))

    candidates = [Path(path).resolve() for path in roslib.packages.find_node(
        "runway_vision", "runway_vision_node.py"
    )]
    # A devel overlay exposes both the source script and its catkin executable
    # wrapper.  Execute only the latter, which is also the sole candidate in a
    # pure install space.
    executable_candidates = [path for path in candidates if path.parent.name == "runway_vision"]
    if len(executable_candidates) != 1:
        raise RuntimeError(
            "expected one installed runway_vision_node.py, got: "
            f"{[str(path) for path in candidates]}"
        )
    # A devel relay points back into source, but it does not put the sibling
    # inference modules on sys.path. Prefer that source candidate when it is
    # present; a pure install has no such candidate and uses its installed
    # executable directly.
    source_candidates = [path for path in candidates if path.parent.name == "scripts"]
    if len(source_candidates) > 1:
        raise RuntimeError(f"ambiguous runway_vision source candidates: {source_candidates}")
    node_script = source_candidates[0] if source_candidates else executable_candidates[0]
    sys.path.insert(0, str(node_script.parent))
    runpy.run_path(str(node_script), run_name="__main__")


if __name__ == "__main__":
    main()

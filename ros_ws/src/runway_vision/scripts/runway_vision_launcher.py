#!/usr/bin/env python3
"""Launch runway vision from its source, devel, or installed catkin location."""

from pathlib import Path
import runpy
import sys


SCRIPT_DIR = Path(__file__).resolve().parent
NODE_SCRIPT = SCRIPT_DIR / "runway_vision_node.py"

if not NODE_SCRIPT.is_file():
    raise RuntimeError(f"runway_vision_node.py is missing next to launcher: {SCRIPT_DIR}")

sys.path.insert(0, str(SCRIPT_DIR))
runpy.run_path(str(NODE_SCRIPT), run_name="__main__")

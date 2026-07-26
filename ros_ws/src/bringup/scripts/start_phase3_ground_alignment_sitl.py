#!/usr/bin/env python3
"""Catkin executable relay for the Phase 3 shell launcher."""

from pathlib import Path
import os
import shlex
import sys


def main() -> None:
    launcher = Path(__file__).with_suffix(".sh")
    # roslaunch preserves a node's ``args`` attribute as one argv element.
    # Split that element before handing it to the shell launcher, otherwise
    # ``args=\"--gui false\"`` arrives as one invalid option.
    launcher_args = [
        item
        for argument in sys.argv[1:]
        for item in shlex.split(argument)
        # roslaunch appends internal remappings such as __name:=... and
        # __log:=.... They belong to ROS, not to the shell launcher's CLI.
        if ":=" not in item
    ]
    os.execv(str(launcher), [str(launcher), *launcher_args])


if __name__ == "__main__":
    main()

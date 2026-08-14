"""Generate the narrow, auditable native-launch PATH overlay for G3 observers.

This module never starts a process.  It only validates the exact direct PX4
launch identity and writes a run-owned directory containing two executable
shims.  ``gzserver`` receives the ROS API *system* plugin as its sole injected
argument; ``pkill`` records its intercepted arguments and exits without
signalling anything.
"""

from __future__ import annotations

import os
import shlex
from dataclasses import dataclass
from pathlib import Path
from typing import Mapping

from .contracts import ContractViolation


_MODEL_TARGETS = {
    "plane": "gazebo-classic_plane",
    "phase3_steerable_plane": "gazebo-classic_phase3_steerable_plane",
}
_ROS_API_PLUGIN = "libgazebo_ros_api_plugin.so"


def _absolute_file(path: Path, *, label: str, executable: bool = False) -> Path:
    if not path.is_absolute():
        raise ContractViolation(f"{label} must be an absolute path")
    if not path.is_file():
        raise ContractViolation(f"{label} is missing or not a regular file")
    if executable and not os.access(path, os.X_OK):
        raise ContractViolation(f"{label} is not executable")
    return path.resolve(strict=True)


@dataclass(frozen=True)
class NativeLaunchSpec:
    """Exact PX4 identity plus the two host paths needed for the PATH overlay."""

    command: tuple[str, ...]
    environment: Mapping[str, str]
    model: str
    cwd: Path
    gzserver: Path
    ros_api_plugin: Path
    shim_directory: Path

    @property
    def target(self) -> str:
        try:
            return _MODEL_TARGETS[self.model]
        except KeyError as error:
            raise ContractViolation("model must be stock plane or phase3_steerable_plane") from error

    def validate(self) -> None:
        """Fail before any filesystem mutation for an ambiguous launch request."""
        if not self.cwd.is_absolute() or not self.cwd.is_dir():
            raise ContractViolation("PX4 working directory must be an absolute directory")
        if not self.shim_directory.is_absolute():
            raise ContractViolation("run-owned shim directory must be an absolute path")
        if self.shim_directory.exists():
            raise ContractViolation("run-owned shim directory already exists")
        if any("22000" in token for token in self.command):
            raise ContractViolation("airframe 22000 is forbidden")
        if any(token == "roslaunch" for token in self.command):
            raise ContractViolation("roslaunch indirection is forbidden")
        expected = ("make", "px4_sitl", self.target)
        if self.command != expected:
            raise ContractViolation("launch must be the exact direct PX4 make command")
        if self.environment.get("PX4_SYS_AUTOSTART") != "1030":
            raise ContractViolation("direct native launch requires PX4_SYS_AUTOSTART=1030")
        if self.environment.get("PX4_SIM_MODEL") != self.target:
            raise ContractViolation("PX4_SIM_MODEL does not match the selected model")
        gzserver = _absolute_file(self.gzserver, label="gzserver", executable=True)
        plugin = _absolute_file(self.ros_api_plugin, label="ROS API plugin")
        if plugin.name != _ROS_API_PLUGIN:
            raise ContractViolation("only libgazebo_ros_api_plugin.so may be injected")
        if gzserver == plugin:
            raise ContractViolation("gzserver and ROS API plugin must be distinct files")


@dataclass(frozen=True)
class NativeLaunchShims:
    """Absolute paths to the generated overlay and its append-only audit file."""

    directory: Path
    gzserver: Path
    pkill: Path
    pkill_audit: Path

    def path_environment(self, inherited_path: str) -> str:
        """Return the only PATH composition permitted for this run-owned overlay."""
        return f"{self.directory}{os.pathsep}{inherited_path}" if inherited_path else str(self.directory)


def _write_new(path: Path, contents: str, mode: int) -> None:
    flags = os.O_WRONLY | os.O_CREAT | os.O_EXCL
    descriptor = os.open(path, flags, mode)
    try:
        encoded = contents.encode("utf-8")
        os.write(descriptor, encoded)
        os.fsync(descriptor)
    finally:
        os.close(descriptor)
    os.chmod(path, mode)


def create_native_launch_shims(spec: NativeLaunchSpec) -> NativeLaunchShims:
    """Create the immutable run-owned PATH overlay after fully validating ``spec``.

    The caller is responsible for later adding this directory to a child
    process environment.  This function has no subprocess, signal, or network
    operation and never mutates PX4, Gazebo, ROS, or an SDF artifact.
    """
    spec.validate()
    directory = spec.shim_directory.resolve(strict=False)
    directory.mkdir(mode=0o700, parents=True)
    os.chmod(directory, 0o700)
    gzserver = directory / "gzserver"
    pkill = directory / "pkill"
    audit = directory / "pkill-audit.log"
    quoted_gzserver = shlex.quote(str(spec.gzserver.resolve(strict=True)))
    quoted_plugin = shlex.quote(str(spec.ros_api_plugin.resolve(strict=True)))
    quoted_audit = shlex.quote(str(audit))
    _write_new(
        gzserver,
        "#!/bin/sh\n"
        "# Generated read-only observer shim.  Do not add further plugins.\n"
        f"exec {quoted_gzserver} -s {quoted_plugin} \"$@\"\n",
        0o700,
    )
    _write_new(
        pkill,
        "#!/bin/sh\n"
        "# Generated safety shim: audit the request and signal no process.\n"
        f"printf 'pkill\\t%s\\n' \"$*\" >> {quoted_audit}\n"
        "exit 0\n",
        0o700,
    )
    _write_new(audit, "", 0o600)
    # Directory entry durability matters because a stale/partial overlay must
    # never be mistaken for a valid run-owned one after a crash.
    directory_fd = os.open(directory, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(directory_fd)
    finally:
        os.close(directory_fd)
    return NativeLaunchShims(directory=directory, gzserver=gzserver, pkill=pkill, pkill_audit=audit)

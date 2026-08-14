"""Host-scoped exclusivity, direct-native process ownership, and rootfs isolation."""

from __future__ import annotations

import fcntl
import hashlib
import json
import os
import signal
import subprocess
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Mapping, TextIO

from .contracts import ContractViolation


def canonical_endpoint_key(endpoints: tuple[str, ...], target_system: int, target_component: int, gazebo_endpoint: str, simulator_ports: tuple[int, ...]) -> str:
    payload = json.dumps([sorted(endpoints), target_system, target_component, gazebo_endpoint, sorted(simulator_ports)], separators=(",", ":"), ensure_ascii=True)
    return hashlib.sha256(payload.encode("ascii")).hexdigest()


def safe_runtime_dir() -> Path:
    candidate, uid = os.environ.get("XDG_RUNTIME_DIR"), os.getuid()
    if candidate:
        path = Path(candidate)
        try:
            stat = path.stat()
            if stat.st_uid == uid and stat.st_mode & 0o077 == 0:
                return path / "fixedwing-native-sdf-recovery" / "locks"
        except OSError:
            pass
    return Path("/tmp") / f"fixedwing-native-sdf-recovery-{uid}" / "locks"


@dataclass
class ControlLease:
    key: str
    directory: Path | None = None
    _fd: int | None = None

    def acquire(self) -> None:
        directory = self.directory or safe_runtime_dir()
        try:
            directory.mkdir(mode=0o700, parents=True, exist_ok=True)
            os.chmod(directory, 0o700)
        except OSError:
            # A valid-looking XDG runtime parent can still be mounted read-only
            # in a test or sandbox.  Preserve host-scoped exclusion via the
            # independently private /tmp fallback rather than disabling it.
            if self.directory is not None:
                raise
            directory = Path("/tmp") / f"fixedwing-native-sdf-recovery-{os.getuid()}" / "locks"
            directory.mkdir(mode=0o700, parents=True, exist_ok=True)
            os.chmod(directory, 0o700)
        fd = os.open(directory / f"{self.key}.lock", os.O_CREAT | os.O_RDWR, 0o600)
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            os.close(fd)
            raise ContractViolation("control lease is already held") from error
        self._fd = fd

    def release(self) -> None:
        if self._fd is not None:
            fcntl.flock(self._fd, fcntl.LOCK_UN)
            os.close(self._fd)
            self._fd = None

    def __enter__(self) -> "ControlLease":
        self.acquire()
        return self

    def __exit__(self, *_: object) -> None:
        self.release()


@dataclass(frozen=True)
class LaunchRequest:
    command: tuple[str, ...]
    cwd: Path | None = None
    environment: Mapping[str, str] = field(default_factory=dict)

    def validate(self) -> None:
        joined = " ".join(self.command)
        if any(token == "roslaunch" for token in self.command):
            raise ContractViolation("roslaunch indirection is forbidden")
        if "22000" in joined:
            raise ContractViolation("airframe 22000 is forbidden")
        if "px4_sitl" not in joined or "gazebo-classic_" not in joined:
            raise ContractViolation("launch is not an exact direct native PX4 target")
        if self.environment.get("PX4_SYS_AUTOSTART") not in (None, "1030"):
            raise ContractViolation("direct native launch must use PX4_SYS_AUTOSTART=1030")


@dataclass(frozen=True)
class OwnedProcess:
    pid: int
    start_ticks: str
    command: tuple[str, ...]

    @staticmethod
    def _ticks(pid: int) -> str:
        try:
            return Path(f"/proc/{pid}/stat").read_text(encoding="ascii").split()[21]
        except (OSError, IndexError):
            raise ContractViolation("cannot establish owned process identity")

    @classmethod
    def capture(cls, pid: int, command: tuple[str, ...]) -> "OwnedProcess":
        return cls(pid, cls._ticks(pid), command)

    def still_matches(self) -> bool:
        try:
            return self._ticks(self.pid) == self.start_ticks
        except ContractViolation:
            return False


@dataclass
class RootfsJournal:
    """Quarantines exactly one pre-existing rootfs and restores it on cleanup."""
    rootfs: Path
    journal: Path
    run_rootfs: Path
    active: bool = False

    def prepare(self) -> None:
        if self.journal.exists():
            raise ContractViolation("pre-existing rootfs recovery journal requires operator resolution")
        if not self.rootfs.exists() or not self.rootfs.is_dir():
            raise ContractViolation("PX4 rootfs is missing or not a directory")
        self.journal.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        self.run_rootfs.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        if self.run_rootfs.exists():
            raise ContractViolation("run rootfs archive target already exists")
        self.rootfs.rename(self.journal)
        try:
            # PX4's direct launcher still expects this exact rootfs path.
            self.rootfs.mkdir(mode=0o700)
        except Exception:
            self.journal.rename(self.rootfs)
            raise
        self.active = True

    def restore(self) -> None:
        if not self.active:
            return
        if self.rootfs.exists():
            self.rootfs.rename(self.run_rootfs)
        self.journal.rename(self.rootfs)
        self.active = False


class ProcessManager:
    """Starts only an explicit run-owned session and signals only its verified PGID."""

    def __init__(self, *, enabled: bool = False) -> None:
        self.enabled = enabled
        self.request: LaunchRequest | None = None
        self.owned: OwnedProcess | None = None
        self._process: subprocess.Popen[bytes] | None = None
        self._capture_streams: tuple[TextIO, TextIO] | None = None
        self.last_launch_sample: dict[str, object] | None = None

    def start(self, request: LaunchRequest, *, stdout_path: Path | None = None, stderr_path: Path | None = None) -> OwnedProcess:
        request.validate()
        self.request = request
        if not self.enabled:
            raise ContractViolation("native SITL execution is disabled until G3 authorization")
        if stdout_path is None or stderr_path is None:
            raise ContractViolation("enabled native launch requires exclusive stdout and stderr bundle paths")
        environment = dict(os.environ)
        environment.update(request.environment)
        if stdout_path.parent != stderr_path.parent or stdout_path == stderr_path:
            raise ContractViolation("native process capture paths must be distinct bundle siblings")
        try:
            stdout = stdout_path.open("xb")
            try:
                stderr = stderr_path.open("xb")
            except Exception:
                stdout.close()
                raise
        except FileExistsError as error:
            raise ContractViolation("native process capture path already exists") from error
        try:
            self._process = subprocess.Popen(
                request.command, cwd=request.cwd, env=environment, start_new_session=True,
                stdout=stdout, stderr=stderr,
            )
        except Exception:
            stdout.close()
            stderr.close()
            raise
        self._capture_streams = (stdout, stderr)
        self.owned = OwnedProcess.capture(self._process.pid, request.command)
        return self.owned

    def finalize_capture(self) -> None:
        if self._capture_streams is None:
            return
        streams, self._capture_streams = self._capture_streams, None
        for stream in streams:
            stream.flush()
            os.fsync(stream.fileno())
            stream.close()

    @staticmethod
    def _process_record(pid: int, *, exit_code: int | None = None) -> dict[str, object] | None:
        try:
            stat = Path(f"/proc/{pid}/stat").read_text(encoding="ascii").split()
            command = tuple(part for part in Path(f"/proc/{pid}/cmdline").read_bytes().decode("utf-8", "surrogateescape").split("\0") if part)
            return {"pid": pid, "ppid": int(stat[3]), "pgid": os.getpgid(pid), "sid": os.getsid(pid),
                    "start_ticks": stat[21], "command": list(command), "exit": exit_code}
        except (OSError, IndexError, ValueError):
            return None

    def snapshot(self) -> dict[str, object]:
        if self.owned is None:
            raise ContractViolation("cannot snapshot an unowned process")
        exit_code = self._process.poll() if self._process is not None else None
        root = self._process_record(self.owned.pid, exit_code=exit_code)
        if root is None:
            root = {"pid": self.owned.pid, "ppid": None, "pgid": self.owned.pid, "sid": self.owned.pid,
                    "start_ticks": self.owned.start_ticks, "command": list(self.owned.command), "exit": exit_code}
        session = int(root["sid"])
        records = [root]
        for entry in Path("/proc").iterdir():
            if not entry.name.isdecimal() or int(entry.name) == self.owned.pid:
                continue
            record = self._process_record(int(entry.name))
            if record is None or record["sid"] != session:
                continue
            if any(name in " ".join(record["command"]) for name in ("make", "px4", "gzserver")):
                records.append(record)
        records.sort(key=lambda item: int(item["pid"]))
        return {"root_pid": self.owned.pid, "session_id": session, "processes": records}

    @staticmethod
    def _udp_listener_pids(port: int) -> frozenset[int]:
        needle, inodes = f":{port:04X}", set()
        for table in ("/proc/net/udp", "/proc/net/udp6"):
            try:
                lines = Path(table).read_text(encoding="ascii").splitlines()[1:]
            except OSError:
                continue
            for line in lines:
                fields = line.split()
                if len(fields) > 9 and fields[1].upper().endswith(needle):
                    inodes.add(fields[9])
        pids: set[int] = set()
        for entry in Path("/proc").iterdir():
            if not entry.name.isdecimal():
                continue
            try:
                if any((target := os.readlink(fd)).startswith("socket:[") and target[8:-1] in inodes for fd in (entry / "fd").iterdir()):
                    pids.add(int(entry.name))
            except OSError:
                continue
        return frozenset(pids)

    def wait_launch_ready(self, *, listener_port: int = 18570, max_seconds: float = 60.0, poll_seconds: float = 0.2) -> dict[str, object]:
        if max_seconds <= 0 or poll_seconds <= 0 or max_seconds > 60.0:
            raise ValueError("launch readiness must be bounded by 60 seconds")
        deadline, previous = time.monotonic() + max_seconds, None
        while time.monotonic() <= deadline:
            snapshot = self.snapshot()
            session = int(snapshot["session_id"])
            px4 = [record for record in snapshot["processes"] if record["pid"] != self.owned.pid and "px4" in " ".join(record["command"])]
            listener_pids = self._udp_listener_pids(listener_port)
            px4_pids = {int(record["pid"]) for record in px4}
            owned_listener = tuple(sorted(listener_pids & px4_pids))
            unsafe_peer = bool(listener_pids - set(owned_listener))
            self.last_launch_sample = {**snapshot, "listener_port": listener_port, "listener_pids": sorted(listener_pids),
                                       "owned_px4_listener_pids": list(owned_listener), "unsafe_peer": unsafe_peer}
            signature = (tuple((int(record["pid"]), str(record["start_ticks"])) for record in px4), owned_listener)
            if px4 and owned_listener and not unsafe_peer and signature == previous:
                return {**snapshot, "listener_port": listener_port, "listener_pids": list(owned_listener), "samples_required": 2,
                        "poll_seconds": poll_seconds, "max_seconds": max_seconds}
            previous = signature if px4 and owned_listener and not unsafe_peer else None
            time.sleep(poll_seconds)
        raise ContractViolation("launch-ready timed out before an owned PX4 and local GCS listener became stable")

    def terminate_owned(self, *, timeout_s: float = 5.0) -> None:
        owned = self.owned
        if owned is None:
            raise ContractViolation("process termination is disabled: no G1-owned process exists")
        if not owned.still_matches():
            raise ContractViolation("refusing to signal reused or unverified process identity")
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
            if not owned.still_matches():
                return
            os.killpg(owned.pid, sig)
            if self._process is not None and self._process.poll() is not None:
                self.finalize_capture()
                return
            deadline = time.monotonic() + timeout_s
            while time.monotonic() < deadline:
                if self._process is not None and self._process.poll() is not None:
                    self.finalize_capture()
                    return
                time.sleep(0.02)
        if self._process is None or self._process.poll() is None:
            raise ContractViolation("owned process group did not terminate within bounded escalation")
        self.finalize_capture()

    def verify_effective_environment(self) -> bool:
        """Read the verified launcher environment before any MAVLink control.

        This is not a parameter protocol and performs no PX4 write.  It proves
        that the owned direct-native launcher actually inherited the frozen
        airframe/model selection rather than relying on the caller's intent.
        """
        if self.owned is None or self.request is None or not self.owned.still_matches():
            raise ContractViolation("cannot verify environment of an unowned or reused launcher")
        required = {"PX4_SYS_AUTOSTART": "1030", "PX4_SIM_MODEL": None}
        expected_model = self.request.environment.get("PX4_SIM_MODEL")
        if not expected_model:
            raise ContractViolation("direct native launch has no expected PX4_SIM_MODEL")
        required["PX4_SIM_MODEL"] = expected_model
        try:
            raw = Path(f"/proc/{self.owned.pid}/environ").read_bytes()
        except OSError as error:
            raise ContractViolation("cannot read verified launcher environment") from error
        observed = {}
        for item in raw.split(b"\0"):
            if b"=" in item:
                key, value = item.split(b"=", 1)
                observed[key.decode("ascii", "ignore")] = value.decode("utf-8", "surrogateescape")
        return all(observed.get(key) == value for key, value in required.items())

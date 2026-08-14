from __future__ import annotations

import os
import tempfile
import unittest
from pathlib import Path

from scripts.native_sdf_recovery.contracts import ContractViolation
from scripts.native_sdf_recovery.native_launch import NativeLaunchSpec, create_native_launch_shims


class NativeLaunchShimContractTest(unittest.TestCase):
    def _tools(self, root: Path) -> tuple[Path, Path]:
        gzserver = root / "bin" / "gzserver"
        plugin = root / "lib" / "libgazebo_ros_api_plugin.so"
        gzserver.parent.mkdir(exist_ok=True)
        plugin.parent.mkdir(exist_ok=True)
        gzserver.write_text("#!/bin/sh\n", encoding="utf-8")
        plugin.write_bytes(b"plugin")
        gzserver.chmod(0o700)
        return gzserver, plugin

    def _spec(self, root: Path, *, model: str = "plane", **changes: object) -> NativeLaunchSpec:
        gzserver, plugin = self._tools(root)
        target = f"gazebo-classic_{model}"
        values: dict[str, object] = {
            "command": ("make", "px4_sitl", target),
            "environment": {"PX4_SYS_AUTOSTART": "1030", "PX4_SIM_MODEL": target},
            "model": model,
            "cwd": root,
            "gzserver": gzserver,
            "ros_api_plugin": plugin,
            "shim_directory": root / "run-owned-path",
        }
        values.update(changes)
        return NativeLaunchSpec(**values)

    def test_generates_absolute_executable_shims_with_the_single_ros_api_plugin(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            shims = create_native_launch_shims(self._spec(root))

            self.assertTrue(shims.directory.is_absolute())
            self.assertTrue(os.access(shims.gzserver, os.X_OK))
            self.assertTrue(os.access(shims.pkill, os.X_OK))
            gzserver_text = shims.gzserver.read_text(encoding="utf-8")
            self.assertIn("libgazebo_ros_api_plugin.so", gzserver_text)
            self.assertIn(" -s ", gzserver_text)
            self.assertNotIn("phase3_execution_trace", gzserver_text)
            self.assertEqual(gzserver_text.count("libgazebo_ros_api_plugin.so"), 1)
            self.assertIn("exit 0", shims.pkill.read_text(encoding="utf-8"))
            self.assertIn("pkill-audit.log", shims.pkill.read_text(encoding="utf-8"))
            self.assertEqual(shims.path_environment("/usr/bin"), f"{shims.directory}:/usr/bin")

    def test_accepts_only_the_two_authorized_models_and_exact_direct_target(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            self._spec(root, model="phase3_steerable_plane").validate()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            with self.assertRaisesRegex(ContractViolation, "model must"):
                self._spec(root, model="other").validate()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            with self.assertRaisesRegex(ContractViolation, "exact direct"):
                self._spec(root, command=("make", "px4_sitl", "gazebo-classic_plane", "EXTRA=1")).validate()

    def test_rejects_non_1030_mismatch_22000_and_roslaunch_before_overlay_creation(self):
        cases = (
            {"environment": {"PX4_SYS_AUTOSTART": "22000", "PX4_SIM_MODEL": "gazebo-classic_plane"}},
            {"environment": {"PX4_SYS_AUTOSTART": "1030", "PX4_SIM_MODEL": "gazebo-classic_other"}},
            {"command": ("make", "px4_sitl", "gazebo-classic_plane", "22000")},
            {"command": ("roslaunch", "px4_sitl", "gazebo-classic_plane")},
        )
        for changes in cases:
            with self.subTest(changes=changes), tempfile.TemporaryDirectory() as directory:
                root = Path(directory)
                spec = self._spec(root, **changes)
                with self.assertRaises(ContractViolation):
                    create_native_launch_shims(spec)
                self.assertFalse(spec.shim_directory.exists())

    def test_rejects_relative_tool_paths_and_the_wrong_plugin(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            with self.assertRaisesRegex(ContractViolation, "gzserver must be an absolute"):
                self._spec(root, gzserver=Path("gzserver")).validate()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            wrong_plugin = root / "lib" / "libgazebo_other_plugin.so"
            wrong_plugin.parent.mkdir()
            wrong_plugin.write_bytes(b"wrong")
            with self.assertRaisesRegex(ContractViolation, "only libgazebo_ros_api_plugin"):
                self._spec(root, ros_api_plugin=wrong_plugin).validate()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            with self.assertRaisesRegex(ContractViolation, "shim directory must be an absolute"):
                self._spec(root, shim_directory=Path("relative-shims")).validate()

    def test_existing_shim_directory_is_never_reused_or_overwritten(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            spec = self._spec(root)
            spec.shim_directory.mkdir()
            (spec.shim_directory / "foreign").write_text("preserve", encoding="utf-8")
            with self.assertRaisesRegex(ContractViolation, "already exists"):
                create_native_launch_shims(spec)
            self.assertEqual((spec.shim_directory / "foreign").read_text(encoding="utf-8"), "preserve")


if __name__ == "__main__":
    unittest.main()

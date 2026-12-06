#!/usr/bin/env python3
"""Isolated startup checks: never launch PX4, ROS or Gazebo."""
import copy
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[4]
SCRIPT = ROOT / 'ros_ws/src/bringup/scripts/start_phase5_full_sitl.py'
spec = importlib.util.spec_from_file_location('phase5_startup', SCRIPT)
startup = importlib.util.module_from_spec(spec)
spec.loader.exec_module(startup)

class StartupTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.directory = Path(self.tmp.name)
        (self.directory / 'measurement.json').write_text('{"fixture":true}')
        self.cfg = {'parameters': {name: 1 for name in startup.REQUIRED},
                    'abort_watchdog_evidence': 'measurement.json'}
        self.cfg['parameters'].update(P5G_RWY_LEN=1000, P5G_RWY_WID=10, P5G_RWY_ROLL=100)
        self.path = self.directory / 'config.json'

    def load(self, cfg=None):
        self.path.write_text(json.dumps(self.cfg if cfg is None else cfg))
        return startup.load_config(self.path)

    def test_declared_config_and_hook(self):
        params = self.load()
        hook = startup.render_hook(params)
        self.assertIn('. "${R}etc/init.d-posix/px4-rc.mavlink"', hook)
        self.assertIn('-u 14581', hook)
        self.assertIn('-o 14541', hook)
        for stream in startup.STREAMS:
            self.assertIn('-s ' + stream, hook)
        self.assertLess(hook.index('param set P5G_EN 0'), hook.index('param set P5G_EN 1'))
        self.assertLess(hook.index('PHASE5_OPERATOR_DISARM'), hook.index('param set P5R_EN 1'))
        subprocess.run(['sh', '-n'], input=hook, text=True, check=True)

    def test_normal_simulation_tightens_only_native_landing_tracking(self):
        params = self.load()
        hook = startup.render_hook(params, normal_simulation=True)
        self.assertIn('param set FW_LND_THRTC_SC 0.3 || phase5_startup_fail', hook)
        self.assertIn('param compare FW_T_THR_LOW_HGT -1 || phase5_startup_fail', hook)
        self.assertIn('param compare FW_T_ALT_TC 5 || phase5_startup_fail', hook)
        self.assertNotIn('param set FW_T_ALT_TC ', hook)
        self.assertNotIn('param set FW_T_HRATE_FF ', hook)
        self.assertNotIn('param set FW_T_THR_LOW_HGT ', hook)
        self.assertNotIn('param set FW_LND_THRTC_SC ', startup.render_hook(params))
        self.assertLess(hook.index('param select '), hook.index('param set FW_LND_THRTC_SC'))
        subprocess.run(['sh', '-n'], input=hook, text=True, check=True)

    def test_invalid_input_matrix(self):
        for key, value in [('P5G_ABRT_WDOG', 0), ('P5G_RWY_LEN', -1),
                           ('P5G_RWY_WID', 1), ('P5G_RWY_LAT', 1.5),
                           ('P5G_RWY_LAT', True), ('P5G_LIM_APPR', float('nan'))]:
            with self.subTest(key=key, value=value):
                cfg = copy.deepcopy(self.cfg)
                cfg['parameters'][key] = value
                with self.assertRaises(ValueError):
                    self.load(cfg)
        cfg = copy.deepcopy(self.cfg)
        del cfg['parameters']['P5G_RWY_LAT']
        with self.assertRaises(ValueError): self.load(cfg)
        cfg = copy.deepcopy(self.cfg)
        cfg['parameters']['P5G_EN'] = 1
        with self.assertRaises(ValueError): self.load(cfg)

    def test_missing_evidence_and_duplicates(self):
        cfg = copy.deepcopy(self.cfg)
        cfg['abort_watchdog_evidence'] = 'missing.json'
        with self.assertRaises(ValueError): self.load(cfg)
        self.path.write_text('{"parameters":{},"parameters":{}}')
        with self.assertRaises(ValueError): startup.load_config(self.path)

    def test_full_wrapper_does_not_edit_phase3(self):
        launch = ET.parse(ROOT / 'ros_ws/src/bringup/launch/phase5_full_sitl.launch').getroot()
        includes = launch.findall('include')
        self.assertEqual(len(includes), 2)
        self.assertEqual(includes[0].find("arg[@name='start_px4']").get('value'), 'false')
        self.assertEqual(includes[1].find("arg[@name='phase5_image_topic']").get('value'), '/front_camera/image_raw')
        node = launch.find('node')
        self.assertEqual(node.get('required'), 'true')
        self.assertIn('--config', node.get('args'))
        original = ET.parse(ROOT / 'ros_ws/src/bringup/launch/phase3_ground_alignment_sitl.launch').getroot()
        self.assertFalse(any('phase5' in item.get('file', '') for item in original.findall('include')))

    def test_default_run_refuses_failed_geometry_before_ros(self):
        fake_python = self.directory / 'python3'
        fake_python.write_text('#!/bin/sh\nprintf "%s\\n" "$@" > "' + str(self.directory / 'argv') + '"\nexit 77\n')
        fake_python.chmod(0o755)
        environment = dict(os.environ, PATH=str(self.directory) + ':' + os.environ['PATH'])
        environment.pop('PHASE5_SITL_CONFIG', None)
        result = subprocess.run(['bash', str(ROOT / 'run.sh')], env=environment,
                                capture_output=True, text=True)
        self.assertEqual(result.returncode, 77)
        self.assertIn('generate_phase5_sitl_geometry.py', (self.directory / 'argv').read_text())
        self.assertIn('normal-simulation', (self.directory / 'argv').read_text())

    def test_third_argument_is_passed_to_preflight(self):
        fake_python = self.directory / 'python3'
        fake_python.write_text('#!/bin/sh\nprintf "%s\\n" "$@" > "' + str(self.directory / 'argv') + '"\nexit 77\n')
        fake_python.chmod(0o755)
        environment = dict(os.environ, PATH=str(self.directory) + ':' + os.environ['PATH'])
        result = subprocess.run(['bash', str(ROOT / 'run.sh'), '/tmp/run-evidence', '300',
                                 '/tmp/operator-config.json'], env=environment, capture_output=True)
        self.assertEqual(result.returncode, 77)
        self.assertEqual((self.directory / 'argv').read_text().splitlines(),
                         ['ros_ws/src/bringup/scripts/start_phase5_full_sitl.py', '--config',
                          '/tmp/operator-config.json', '--check'])

    def test_real_prerequisite_check_never_starts_simulator(self):
        self.load()
        result = subprocess.run(['python3', str(SCRIPT), '--config', str(self.path), '--check'],
                                capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn('no simulator or ROS process started', result.stdout)

    def test_explicit_phase3_only_retains_original_launch(self):
        text = (ROOT / 'run.sh').read_text()
        # Execute an isolated copy with startup tools replaced by markers;
        # original /opt ROS and project devel setup files are never executed.
        sandbox = text.replace('cd "$PROJECT_ROOT"', 'cd "' + str(ROOT) + '"')
        sandbox = sandbox.replace('source /opt/ros/noetic/setup.bash', ':')
        sandbox = sandbox.replace('source ros_ws/devel/setup.bash', ':')
        for tool in ('roscore', 'rosrun', 'sleep', 'roslaunch'):
            executable = self.directory / tool
            executable.write_text('#!/bin/sh\nprintf "%s %s\\n" "' + tool + '" "$*" >> "' + str(self.directory / 'calls') + '"\n')
            executable.chmod(0o755)
        environment = dict(os.environ, PATH=str(self.directory) + ':' + os.environ['PATH'])
        result = subprocess.run(['bash', '-c', sandbox, 'isolated-run', '--phase3-only',
                                 str(self.directory / 'run'), '300'], env=environment,
                                capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)
        calls = (self.directory / 'calls').read_text()
        self.assertIn('phase3_ground_alignment_sitl.launch', calls)
        self.assertNotIn('phase5_full_sitl.launch', calls)

if __name__ == '__main__':
    unittest.main()

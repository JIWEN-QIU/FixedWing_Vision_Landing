#!/usr/bin/env python3
"""Normal simulation exceptions are bounded; strict/hardware inputs unchanged."""
import copy
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest import mock

ROOT = Path(__file__).resolve().parents[4]
def module(name):
    path = ROOT / ('ros_ws/src/bringup/scripts/' + name + '.py')
    spec = importlib.util.spec_from_file_location(name, path)
    result = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(result)
    return result
geometry = module('generate_phase5_sitl_geometry')
startup = module('start_phase5_full_sitl')

class NormalTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.directory = Path(self.tmp.name)
        self.cfg, self.evidence = geometry.normal_profile(ROOT)
        self.path = self.directory / 'config.json'

    def load(self, cfg=None):
        self.path.write_text(json.dumps(self.cfg if cfg is None else cfg))
        return startup.load_config(self.path)

    def test_normal_geometry_optional_protection_omissions_accepted(self):
        params = self.load()
        self.assertEqual(params['P5G_RWY_LEN'], 150)
        self.assertEqual(params['P5G_RWY_WID'], 2.8)
        self.assertEqual(params['P5G_CLR_ELEV'], self.evidence['origin']['PX4_HOME_ALT'])
        for name in ('P5G_RWY_LMAR', 'P5G_RWY_LOMAR', 'P5G_RWY_ROLL', 'P5G_CLR_REQ',
                     'P5G_CLR_ZONE', 'P5G_LIM_SEP', 'P5G_ABRT_WDOG'):
            self.assertEqual(params[name], 0)
        self.assertEqual(params['P5G_LIM_APPR'], 100000)
        self.assertIsNone(self.cfg['abort_watchdog_evidence'])
        self.assertEqual(len(self.evidence['protection_omissions']), 5)

    def test_positive_watchdog_requires_actual_evidence(self):
        cfg = copy.deepcopy(self.cfg)
        cfg['parameters']['P5G_ABRT_WDOG'] = 2
        for evidence in (None, 'does-not-exist.json'):
            cfg['abort_watchdog_evidence'] = evidence
            with self.assertRaises(ValueError): self.load(cfg)
        (self.directory / 'measured.json').write_text('{"fixture_measurement":true}')
        cfg['abort_watchdog_evidence'] = 'measured.json'
        self.assertEqual(self.load(cfg)['P5G_ABRT_WDOG'], 2)
        cfg['parameters']['P5G_ABRT_WDOG'] = 0
        with self.assertRaises(ValueError): self.load(cfg)

    def test_strict_still_requires_measured_bounds(self):
        cfg = {key: self.cfg[key] for key in ('parameters', 'abort_watchdog_evidence')}
        with self.assertRaises(ValueError): self.load(cfg)
        cfg = copy.deepcopy(cfg)
        cfg['parameters']['P5G_RWY_ROLL'] = 10
        cfg['parameters']['P5G_ABRT_WDOG'] = 2
        with self.assertRaises(ValueError): self.load(cfg)

    def test_malformed_parameters_source_drift_and_origin_drift(self):
        for malformed in (None, [], 'parameters'):
            cfg = copy.deepcopy(self.cfg)
            cfg['parameters'] = malformed
            with self.assertRaises(ValueError): self.load(cfg)
        cfg = copy.deepcopy(self.cfg)
        cfg['source_sha256']['world']['sha256'] = '0' * 64
        with self.assertRaises(ValueError): self.load(cfg)
        self.path.write_text(json.dumps(self.cfg))
        with mock.patch.dict(os.environ, {'PX4_HOME_LAT': '48.1'}):
            with self.assertRaises(ValueError): startup.load_config(self.path)

    def test_changed_world_refused(self):
        actual = geometry.digest
        with mock.patch.object(geometry, 'digest', side_effect=lambda path:
                               '0' * 64 if str(path).endswith('.world') else actual(path)):
            with self.assertRaises(ValueError): geometry.normal_profile(ROOT)

    def test_default_run_preflights_before_any_actual_runtime(self):
        run = (ROOT / 'run.sh').read_text()
        sandbox = run.replace('cd "$PROJECT_ROOT"', 'cd "' + str(ROOT) + '"')
        sandbox = sandbox.replace('source /opt/ros/noetic/setup.bash', ':')
        sandbox = sandbox.replace('source ros_ws/devel/setup.bash', ':')
        for tool in ('roscore', 'rosrun', 'sleep', 'roslaunch'):
            executable = self.directory / tool
            executable.write_text('#!/bin/sh\nprintf "%s %s\\n" "' + tool + '" "$*" >> "' + str(self.directory / 'calls') + '"\n')
            executable.chmod(0o755)
        environment = dict(os.environ, PATH=str(self.directory) + ':' + os.environ['PATH'])
        environment.pop('PHASE5_SITL_CONFIG', None)
        result = subprocess.run(['bash', '-c', sandbox, 'isolated-run',
                                 str(self.directory / 'run'), '300'], env=environment,
                                capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn('abort watchdog unresolved', result.stderr)
        calls = (self.directory / 'calls').read_text()
        self.assertIn('phase5_full_sitl.launch', calls)
        self.assertIn('phase5_config:=/tmp/phase5-normal-sitl-', calls)

if __name__ == '__main__': unittest.main()

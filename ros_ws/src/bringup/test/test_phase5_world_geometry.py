#!/usr/bin/env python3
"""Static extraction and refusal checks; no simulator/tool processes."""
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[4]
def module(name):
    path = ROOT / ('ros_ws/src/bringup/scripts/' + name + '.py')
    spec = importlib.util.spec_from_file_location(name, path)
    result = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(result)
    return result
geometry = module('generate_phase5_sitl_geometry')
startup = module('start_phase5_full_sitl')

class GeometryTests(unittest.TestCase):
    def test_source_derived_values_and_incomplete_refusal(self):
        cfg, evidence = geometry.extract(ROOT, {})
        self.assertEqual(cfg['parameters']['P5G_RWY_LEN'], 300.0)
        self.assertEqual(cfg['parameters']['P5G_RWY_WID'], 2.8)
        self.assertEqual(cfg['parameters']['P5G_RWY_HDG'], 90.0)
        self.assertEqual(cfg['parameters']['P5G_RWY_LAT'], 473977420)
        self.assertEqual(cfg['parameters']['P5G_RWY_LON'], 85455940)
        self.assertIsNone(cfg['parameters']['P5G_ABRT_WDOG'])
        self.assertIsNone(cfg['parameters']['P5G_CLR_ELEV'])
        self.assertEqual(len(evidence['source_sha256']), 6)
        self.assertTrue(all(len(item['sha256']) == 64 for item in evidence['source_sha256'].values()))
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'config.json'
            path.write_text(json.dumps(cfg))
            with self.assertRaises(ValueError): startup.load_config(path)

    def test_environment_overrides_provenance_and_scaled_units(self):
        cfg, evidence = geometry.extract(ROOT, {'PX4_HOME_LAT': '48.1234567',
                                               'PX4_HOME_LON': '9.7654321', 'PX4_HOME_ALT': '510'})
        self.assertEqual(cfg['parameters']['P5G_RWY_LAT'], 481234567)
        self.assertEqual(cfg['parameters']['P5G_RWY_LON'], 97654321)
        self.assertEqual(evidence['origin']['PX4_HOME_ALT'], 510)
        self.assertEqual(evidence['origin_source']['PX4_HOME_LAT'], 'environment:PX4_HOME_LAT')

    def test_invalid_override_refused(self):
        for value in ('nan', 'inf', '91', 'bad'):
            with self.subTest(value=value):
                with self.assertRaises(ValueError): geometry.extract(ROOT, {'PX4_HOME_LAT': value})

if __name__ == '__main__': unittest.main()

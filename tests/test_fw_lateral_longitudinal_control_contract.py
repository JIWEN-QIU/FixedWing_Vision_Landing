#!/usr/bin/env python3
"""Regression guard for TECS altitude-reference resets in automatic flight."""

from pathlib import Path
import unittest


ROOT = Path(__file__).resolve().parents[1]
SOURCE = (
    ROOT
    / "PX4-Autopilot/src/modules/fw_lateral_longitudinal_control/FwLateralLongitudinalControl.cpp"
).read_text()


class FwLateralLongitudinalControlContractTest(unittest.TestCase):
    def test_altitude_reset_is_handled_in_auto_before_counter_is_consumed(self):
        state_update = SOURCE.index("update_control_state(now);")
        controller_gate = SOURCE.index("const bool should_run", state_update)
        reset_block = SOURCE[state_update:controller_gate]

        self.assertIn("flag_control_altitude_enabled", reset_block)
        self.assertNotIn("flag_control_manual_enabled", reset_block)
        self.assertEqual(reset_block.count("_local_pos.z_reset_counter != _z_reset_counter"), 1)
        self.assertEqual(reset_block.count("_tecs.handle_alt_step("), 1)
        self.assertIn("_long_control_state.altitude_msl", reset_block)
        self.assertIn("_long_control_state.height_rate", reset_block)

        handle_reset = SOURCE.index("_tecs.handle_alt_step(", state_update)
        consume_reset = SOURCE.index("_z_reset_counter = _local_pos.z_reset_counter;", handle_reset)
        self.assertLess(handle_reset, consume_reset)


if __name__ == "__main__":
    unittest.main()

import unittest
import tempfile
import json
from pathlib import Path

from scripts.native_sdf_recovery.clock_bridge import (
    HOST_RECEIVE_BRIDGE_CONTRACT,
    GazeboReceiveSample,
    GazeboPositionSample,
    Px4GroundtruthSample,
    Px4ReceiveSample,
    calibrate_groundtruth_position_bridge,
    calibrate_host_receive_bridge,
    write_clock_mapping,
)
from scripts.native_sdf_recovery.contracts import ContractViolation


def px4(index, boot_ms, host_ns):
    return Px4ReceiveSample(boot_ms, host_ns, index, "run-a")


def gazebo(index, sim_ns, host_ns):
    return GazeboReceiveSample(sim_ns, host_ns, index, "run-a")


def groundtruth(index, timestamp_us, east_m):
    return Px4GroundtruthSample(timestamp_us, 0.0, east_m, 0.0, (5.0, 0.0, 0.0), index, "run-a")


def gazebo_position(index, sim_ns, x_m):
    return GazeboPositionSample(sim_ns, (x_m, 0.0, 0.0), index, "run-a")


class HostReceiveClockBridgeContractTest(unittest.TestCase):
    def test_groundtruth_bridge_uses_explicit_enu_to_ned_motion_correlation(self):
        bridge = calibrate_groundtruth_position_bridge(
            (groundtruth(1, 100, 0.25), groundtruth(2, 200, 1.25), groundtruth(3, 300, 2.25)),
            (gazebo_position(1, 1_000_000, 0.0), gazebo_position(2, 2_000_000, 1.0), gazebo_position(3, 3_000_000, 2.0), gazebo_position(4, 4_000_000, 3.0)),
            max_residual_ns=1, association_window_ns=100, min_speed_m_s=5.0, max_position_residual_m=0.1,
        )

        self.assertEqual(bridge.paired_samples, 3)
        self.assertEqual(bridge.contract, "ulog_groundtruth_gazebo_position_ned_enu_v1")
        self.assertEqual(bridge.artifact()["anchor_contract"], "ulog_groundtruth_gazebo_position_ned_enu_v1")

    def test_groundtruth_bridge_rejects_stationary_ambiguous_samples(self):
        with self.assertRaisesRegex(ContractViolation, "motion-correlated"):
            calibrate_groundtruth_position_bridge(
                (groundtruth(1, 100, 0.0), groundtruth(2, 200, 0.0), groundtruth(3, 300, 0.0)),
                (gazebo_position(1, 1_000_000, 0.0), gazebo_position(2, 2_000_000, 0.0), gazebo_position(3, 3_000_000, 0.0)),
                max_residual_ns=1, association_window_ns=100, min_speed_m_s=5.0, max_position_residual_m=0.1,
            )

    def test_calibrates_only_explicit_two_stage_host_receive_provenance(self):
        bridge = calibrate_host_receive_bridge(
            (px4(1, 100, 1_000), px4(2, 200, 2_000), px4(3, 300, 3_000)),
            (gazebo(1, 1_000_000, 1_100), gazebo(2, 2_000_000, 2_100), gazebo(3, 3_000_000, 3_100)),
            max_host_receive_skew_ns=200,
            max_residual_ns=1,
            association_window_ns=100,
        )

        self.assertEqual(bridge.contract, HOST_RECEIVE_BRIDGE_CONTRACT)
        self.assertEqual(bridge.paired_samples, 3)
        self.assertEqual(bridge.max_host_receive_skew_ns, 100)
        self.assertEqual(bridge.calibration.run_id, "run-a")

    def test_rejects_missing_pairs_even_when_each_source_has_three_samples(self):
        with self.assertRaisesRegex(ContractViolation, "host-paired"):
            calibrate_host_receive_bridge(
                (px4(1, 100, 1_000), px4(2, 200, 2_000), px4(3, 300, 3_000)),
                (gazebo(1, 1_000_000, 10_000), gazebo(2, 2_000_000, 20_000), gazebo(3, 3_000_000, 30_000)),
                max_host_receive_skew_ns=100,
                max_residual_ns=1,
                association_window_ns=100,
            )

    def test_rejects_nonmonotonic_or_cross_run_source_timelines(self):
        with self.assertRaisesRegex(ContractViolation, "not strictly"):
            calibrate_host_receive_bridge(
                (px4(1, 100, 1_000), px4(2, 200, 1_000), px4(3, 300, 3_000)),
                (gazebo(1, 1_000_000, 1_000), gazebo(2, 2_000_000, 2_000), gazebo(3, 3_000_000, 3_000)),
                max_host_receive_skew_ns=100,
                max_residual_ns=1,
                association_window_ns=100,
            )
        with self.assertRaisesRegex(ContractViolation, "one nonempty run"):
            calibrate_host_receive_bridge(
                (px4(1, 100, 1_000), px4(2, 200, 2_000), px4(3, 300, 3_000)),
                (GazeboReceiveSample(1_000_000, 1_000, 1, "run-b"), gazebo(2, 2_000_000, 2_000), gazebo(3, 3_000_000, 3_000)),
                max_host_receive_skew_ns=100,
                max_residual_ns=1,
                association_window_ns=100,
            )

    def test_rejects_clock_fit_that_exceeds_explicit_uncertainty_budget(self):
        with self.assertRaisesRegex(ContractViolation, "residual"):
            calibrate_host_receive_bridge(
                (px4(1, 100, 1_000), px4(2, 200, 2_000), px4(3, 300, 3_000)),
                (gazebo(1, 1_000_000, 1_010), gazebo(2, 2_000_000, 2_010), gazebo(3, 8_000_000, 3_010)),
                max_host_receive_skew_ns=100,
                max_residual_ns=1,
                association_window_ns=100,
            )

    def test_mapping_artifact_is_exclusive_durable_and_preserves_non_same_message_contract(self):
        bridge = calibrate_host_receive_bridge(
            (px4(1, 100, 1_000), px4(2, 200, 2_000), px4(3, 300, 3_000)),
            (gazebo(1, 1_000_000, 1_100), gazebo(2, 2_000_000, 2_100), gazebo(3, 3_000_000, 3_100)),
            max_host_receive_skew_ns=200,
            max_residual_ns=1,
            association_window_ns=100,
        )
        with tempfile.TemporaryDirectory() as directory:
            destination = Path(directory) / "clock_mapping.json"
            write_clock_mapping(destination, bridge)
            artifact = json.loads(destination.read_text(encoding="utf-8"))
            self.assertEqual(artifact["anchor_contract"], HOST_RECEIVE_BRIDGE_CONTRACT)
            self.assertEqual(artifact["px4_timestamp_source"], "ATTITUDE.time_boot_ms")
            with self.assertRaisesRegex(ContractViolation, "already exists"):
                write_clock_mapping(destination, bridge)


if __name__ == "__main__":
    unittest.main()

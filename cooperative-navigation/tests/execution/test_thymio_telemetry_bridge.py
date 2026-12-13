"""V409.6 - Explicit telemetry boundary tests."""

import unittest
from unittest.mock import patch

from src.execution.thymio_telemetry_bridge import (
    TelemetryBridge,
)

from src.execution.thymio_telemetry import VARIABLES


class TelemetryBridgeTests(unittest.TestCase):

    def setUp(self):

        self.bridge = TelemetryBridge()
        self.bridge.bind_node(58360)

        self.offsets = {
            name: index
            for index, name in enumerate(VARIABLES)
        }

    def start(self):

        with patch(
            "src.execution.thymio_telemetry_bridge.time.monotonic_ns",
            return_value=1_000_000_000,
        ):

            self.bridge.begin_confirmation(
                after_ns=1_000_000_000
            )

    def feed(self, timestamp, values, node=58360):

        self.bridge.receive(
            node_id=node,
            offset=0,
            data=values,
            variable_offsets=self.offsets,
            received_ns=timestamp,
        )

    def test_01_explicit_boundary(self):

        self.start()

        self.assertEqual(
            self.bridge.monitor.after_ns,
            1_000_000_000,
        )

    def test_02_old_data_not_counted(self):

        self.start()

        self.feed(
            900_000_000,
            [0, 0, 0, 0],
        )

        self.assertEqual(
            self.bridge.monitor.messages,
            0,
        )

    def test_03_boundary_data_not_counted(self):

        self.start()

        self.feed(
            1_000_000_000,
            [0, 0, 0, 0],
        )

        self.assertEqual(
            self.bridge.monitor.messages,
            0,
        )

    def test_04_two_new_observations(self):

        self.start()

        self.feed(
            1_100_000_000,
            [0, 0, 0, 0],
        )

        self.feed(
            1_600_000_000,
            [0, 0, 0, 0],
        )

        self.assertTrue(
            self.bridge.monitor.result[0]
        )

    def test_05_wrong_node(self):

        self.start()

        self.feed(
            1_100_000_000,
            [0, 0, 0, 0],
            node=123,
        )

        self.assertEqual(
            self.bridge.monitor.messages,
            0,
        )

    def test_06_nonzero_speed_latched(self):

        self.start()

        self.feed(
            1_100_000_000,
            [0, 0, 65534, 0],
        )

        self.feed(
            1_600_000_000,
            [0, 0, 0, 0],
        )

        self.assertTrue(
            self.bridge.monitor.confirmation.fault_latched
        )

    def test_07_future_boundary(self):

        with patch(
            "src.execution.thymio_telemetry_bridge.time.monotonic_ns",
            return_value=1_000_000_000,
        ):

            with self.assertRaises(ValueError):

                self.bridge.begin_confirmation(
                    after_ns=2_000_000_000
                )

    def test_08_duplicate_confirmation(self):

        self.start()

        with self.assertRaises(RuntimeError):

            self.bridge.begin_confirmation()

    def test_09_default_boundary(self):

        with patch(
            "src.execution.thymio_telemetry_bridge.time.monotonic_ns",
            return_value=1_000_000_000,
        ):

            self.bridge.begin_confirmation()

        self.assertEqual(
            self.bridge.monitor.after_ns,
            1_000_000_000,
        )



    def start_delayed(self):

        with patch(
            "src.execution.thymio_telemetry_bridge.time.monotonic_ns",
            return_value=1_800_000_000,
        ):

            self.bridge.begin_confirmation(
                after_ns=1_000_000_000
            )

    def test_10_replay_two_observations(self):

        self.feed(
            1_100_000_000,
            [0, 0, 0, 0],
        )

        self.feed(
            1_600_000_000,
            [0, 0, 0, 0],
        )

        self.start_delayed()

        self.assertTrue(
            self.bridge.monitor.result[0]
        )

    def test_11_replay_transient_anomaly(self):

        self.feed(
            1_100_000_000,
            [0, 0, 65534, 0],
        )

        self.feed(
            1_600_000_000,
            [0, 0, 0, 0],
        )

        self.start_delayed()

        self.assertTrue(
            self.bridge.monitor.confirmation.fault_latched
        )

        self.assertFalse(
            self.bridge.monitor.result[0]
        )

    def test_12_ignore_pre_boundary_motion(self):

        self.feed(
            900_000_000,
            [100, 100, 100, 100],
        )

        self.feed(
            1_100_000_000,
            [0, 0, 0, 0],
        )

        self.feed(
            1_600_000_000,
            [0, 0, 0, 0],
        )

        self.start_delayed()

        self.assertTrue(
            self.bridge.monitor.result[0]
        )

    def test_13_replay_and_live_observations(self):

        self.feed(
            1_600_000_000,
            [0, 0, 0, 0],
        )

        self.start_delayed()

        self.assertFalse(
            self.bridge.monitor.result[0]
        )

        self.feed(
            2_100_000_000,
            [0, 0, 0, 0],
        )

        self.assertTrue(
            self.bridge.monitor.result[0]
        )

    def test_14_replayed_timestamp_regression(self):

        self.feed(
            1_600_000_000,
            [0, 0, 0, 0],
        )

        self.feed(
            1_100_000_000,
            [0, 0, 0, 0],
        )

        self.start_delayed()

        self.assertTrue(
            self.bridge.monitor.confirmation.fault_latched
        )


if __name__ == "__main__":
    unittest.main()

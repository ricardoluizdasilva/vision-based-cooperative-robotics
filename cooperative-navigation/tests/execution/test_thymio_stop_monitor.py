"""V409.4 - Persistent anomaly detection tests."""

import unittest

from src.execution.thymio_telemetry import (
    TARGETS,
    SPEEDS,
)

from src.execution.thymio_stop_monitor import StopMonitor


class StopMonitorTests(unittest.TestCase):

    def setUp(self):

        self.monitor = StopMonitor(
            after_ns=1_000_000_000
        )

    def feed_zero(self, timestamp):

        self.monitor.ingest(
            dict.fromkeys(TARGETS, 0),
            timestamp,
        )

        return self.monitor.ingest(
            dict.fromkeys(SPEEDS, 0),
            timestamp + 10_000_000,
        )

    def test_01_normal_confirmation(self):

        self.assertFalse(
            self.feed_zero(1_100_000_000)[0]
        )

        self.assertTrue(
            self.feed_zero(1_600_000_000)[0]
        )

    def test_02_transient_negative_speed(self):

        self.monitor.ingest(
            {SPEEDS[0]: 65535},
            1_100_000_000,
        )

        self.assertFalse(
            self.feed_zero(1_600_000_000)[0]
        )

        self.assertTrue(
            self.monitor.confirmation.fault_latched
        )

    def test_03_transient_negative_two(self):

        self.monitor.ingest(
            {SPEEDS[0]: 65534},
            1_100_000_000,
        )

        self.assertEqual(
            self.monitor.anomalies[0]["value"],
            -2,
        )

        self.assertFalse(
            self.feed_zero(1_600_000_000)[0]
        )

    def test_04_nonzero_target(self):

        self.assertFalse(
            self.monitor.ingest(
                {TARGETS[0]: 100},
                1_100_000_000,
            )[0]
        )

        self.assertTrue(
            self.monitor.confirmation.fault_latched
        )

    def test_05_no_recovery_after_fault(self):

        self.monitor.ingest(
            {SPEEDS[0]: 65535},
            1_100_000_000,
        )

        self.feed_zero(1_600_000_000)
        self.feed_zero(2_100_000_000)

        self.assertTrue(
            self.monitor.confirmation.fault_latched
        )

    def test_06_repeated_timestamp(self):

        self.monitor.ingest(
            dict.fromkeys(TARGETS, 0),
            1_100_000_000,
        )

        self.assertEqual(
            self.monitor.ingest(
                dict.fromkeys(SPEEDS, 0),
                1_100_000_000,
            ),
            (False, "INVALID_MESSAGE_TIMESTAMP"),
        )

    def test_07_timeout_without_data(self):

        self.assertEqual(
            self.monitor.status(3_000_000_000),
            (False, "STOP_CONFIRMATION_TIMEOUT"),
        )

    def test_08_anomaly_after_confirmation(self):

        self.feed_zero(1_100_000_000)

        self.assertTrue(
            self.feed_zero(1_600_000_000)[0]
        )

        self.monitor.ingest(
            {SPEEDS[0]: 65534},
            1_700_000_000,
        )

        self.assertFalse(
            self.monitor.status(1_710_000_000)[0]
        )

        self.assertTrue(
            self.monitor.confirmation.fault_latched
        )

    def test_09_invalid_variable(self):

        self.monitor.ingest(
            {SPEEDS[0]: True},
            1_100_000_000,
        )

        self.assertTrue(
            self.monitor.confirmation.fault_latched
        )

    def test_10_repeated_polling(self):

        self.feed_zero(1_100_000_000)

        for _ in range(10):

            self.assertFalse(
                self.monitor.status(
                    1_150_000_000
                )[0]
            )

        self.assertEqual(
            len(
                self.monitor.confirmation.accepted
            ),
            1,
        )


if __name__ == "__main__":
    unittest.main()

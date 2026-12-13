"""V409.3 - Consecutive stop confirmation tests."""

import unittest

from src.execution.thymio_telemetry import (
    MotorTelemetry,
    TARGETS,
    SPEEDS,
)

from src.execution.thymio_stop_confirmation import (
    StopConfirmation,
)


class StopConfirmationTests(unittest.TestCase):

    def setUp(self):

        self.telemetry = MotorTelemetry()

        self.after = 1_000_000_000

        self.confirmation = StopConfirmation(
            self.telemetry,
            after_ns=self.after,
        )

    def feed(self, timestamp, speed=0):

        self.telemetry.ingest(
            dict.fromkeys(TARGETS, 0),
            received_ns=timestamp,
        )

        self.telemetry.ingest(
            {
                SPEEDS[0]: speed,
                SPEEDS[1]: 0,
            },
            received_ns=timestamp + 10_000_000,
        )

        return self.confirmation.observe(
            timestamp + 20_000_000
        )

    def test_01_no_telemetry(self):

        self.assertFalse(
            self.confirmation.observe(
                1_050_000_000
            )[0]
        )

    def test_02_single_observation_insufficient(self):

        self.assertFalse(
            self.feed(1_100_000_000)[0]
        )

    def test_03_two_independent_observations(self):

        self.feed(1_100_000_000)

        self.assertEqual(
            self.feed(1_600_000_000),
            (True, "STOP_TELEMETRY_CONFIRMED"),
        )

    def test_04_repeated_observation(self):

        self.feed(1_100_000_000)

        for _ in range(10):

            self.assertFalse(
                self.confirmation.observe(
                    1_150_000_000
                )[0]
            )

        self.assertEqual(
            len(self.confirmation.accepted),
            1,
        )

    def test_05_negative_one_rejected(self):

        self.assertFalse(
            self.feed(1_100_000_000, 65535)[0]
        )

        self.assertTrue(
            self.confirmation.fault_latched
        )

    def test_06_negative_two_rejected(self):

        self.assertFalse(
            self.feed(1_100_000_000, 65534)[0]
        )

        self.assertTrue(
            self.confirmation.fault_latched
        )

    def test_07_no_recovery_after_fault(self):

        self.feed(1_100_000_000, 65535)

        self.assertFalse(
            self.feed(1_600_000_000)[0]
        )

        self.assertFalse(
            self.feed(2_100_000_000)[0]
        )

    def test_08_timeout(self):

        self.assertEqual(
            self.confirmation.observe(
                3_000_000_000
            ),
            (False, "STOP_CONFIRMATION_TIMEOUT"),
        )

    def test_09_old_observations_rejected(self):

        self.feed(900_000_000)

        self.assertFalse(
            self.confirmation.observe(
                1_100_000_000
            )[0]
        )

    def test_10_partial_refresh_insufficient(self):

        self.feed(1_100_000_000)

        self.telemetry.ingest(
            dict.fromkeys(TARGETS, 0),
            received_ns=1_140_000_000,
        )

        self.assertFalse(
            self.confirmation.observe(
                1_150_000_000
            )[0]
        )

    def test_11_nonzero_after_first_observation(self):

        self.feed(1_100_000_000)

        self.assertFalse(
            self.feed(1_600_000_000, 65534)[0]
        )

        self.assertTrue(
            self.confirmation.fault_latched
        )

    def test_12_unsynchronized_messages(self):

        self.telemetry.ingest(
            dict.fromkeys(TARGETS, 0),
            received_ns=1_100_000_000,
        )

        self.telemetry.ingest(
            dict.fromkeys(SPEEDS, 0),
            received_ns=1_200_000_000,
        )

        self.assertEqual(
            self.confirmation.observe(
                1_210_000_000
            ),
            (False, "WAITING_FOR_SYNCHRONIZATION"),
        )


if __name__ == "__main__":
    unittest.main()

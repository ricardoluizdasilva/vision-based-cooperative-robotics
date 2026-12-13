"""V409.2 - Motor telemetry validation tests."""

import unittest

from src.execution.thymio_telemetry import (
    MotorTelemetry,
    TARGETS,
    SPEEDS,
    signed16,
)


class MotorTelemetryTests(unittest.TestCase):

    def setUp(self):

        self.telemetry = MotorTelemetry()

        self.after = 1_000_000_000
        self.targets_ns = 1_100_000_000
        self.speeds_ns = 1_110_000_000
        self.now = 1_120_000_000

    def populate(
        self,
        target=0,
        speed=0,
        targets_ns=None,
        speeds_ns=None,
    ):

        self.telemetry.ingest(
            {
                TARGETS[0]: target,
                TARGETS[1]: 0,
            },
            received_ns=(
                self.targets_ns
                if targets_ns is None
                else targets_ns
            ),
        )

        self.telemetry.ingest(
            {
                SPEEDS[0]: speed,
                SPEEDS[1]: 0,
            },
            received_ns=(
                self.speeds_ns
                if speeds_ns is None
                else speeds_ns
            ),
        )

    def validate(self, now=None):

        return self.telemetry.validate(
            after_ns=self.after,
            now_ns=self.now if now is None else now,
        )

    def test_01_signed_conversion(self):

        self.assertEqual(signed16(65535), -1)
        self.assertEqual(signed16(65534), -2)
        self.assertEqual(signed16(0), 0)

    def test_02_invalid_int16(self):

        with self.assertRaises(ValueError):
            signed16(65536)

    def test_03_missing_variables(self):

        self.assertEqual(
            self.validate(),
            (False, "MISSING_VARIABLES"),
        )

    def test_04_valid_zero_telemetry(self):

        self.populate()

        self.assertEqual(
            self.validate(),
            (True, "ZERO_MOTOR_TELEMETRY"),
        )

    def test_05_nonzero_target(self):

        self.populate(target=100)

        self.assertEqual(
            self.validate(),
            (False, "NONZERO_MOTOR_TARGET"),
        )

    def test_06_negative_one_speed(self):

        self.populate(speed=65535)

        self.assertEqual(
            self.validate(),
            (False, "NONZERO_MOTOR_SPEED"),
        )

    def test_07_negative_two_speed(self):

        self.populate(speed=65534)

        self.assertEqual(
            self.validate(),
            (False, "NONZERO_MOTOR_SPEED"),
        )

    def test_08_pre_stop_telemetry(self):

        self.populate(
            targets_ns=self.after - 1
        )

        self.assertEqual(
            self.validate(),
            (False, "PRE_STOP_TELEMETRY"),
        )

    def test_09_at_stop_telemetry(self):

        self.populate(
            targets_ns=self.after
        )

        self.assertEqual(
            self.validate(),
            (False, "PRE_STOP_TELEMETRY"),
        )

    def test_10_stale_telemetry(self):

        self.populate()

        self.assertEqual(
            self.validate(now=2_000_000_000),
            (False, "STALE_TELEMETRY"),
        )

    def test_11_future_telemetry(self):

        self.populate()

        self.assertEqual(
            self.validate(now=1_105_000_000),
            (False, "FUTURE_TELEMETRY"),
        )

    def test_12_unsynchronized_telemetry(self):

        self.populate(
            speeds_ns=1_200_000_000
        )

        self.assertEqual(
            self.validate(now=1_210_000_000),
            (False, "UNSYNCHRONIZED_TELEMETRY"),
        )

    def test_13_timestamp_regression(self):

        self.populate()

        with self.assertRaises(ValueError):

            self.telemetry.ingest(
                {TARGETS[0]: 0},
                received_ns=1_050_000_000,
            )

    def test_14_snapshot_independence(self):

        self.populate()

        snapshot = self.telemetry.snapshot()

        snapshot[TARGETS[0]]["value"] = 100

        self.assertTrue(self.validate()[0])

    def test_15_boolean_rejected(self):

        with self.assertRaises(ValueError):

            signed16(True)


if __name__ == "__main__":
    unittest.main()

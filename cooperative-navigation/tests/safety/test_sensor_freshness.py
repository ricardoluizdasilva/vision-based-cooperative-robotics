"""Sensor acquisition freshness tests."""

import unittest

from src.safety.sensor_freshness import (
    validate_sensor_freshness,
)


class SensorFreshnessTests(unittest.TestCase):

    NOW = 10_000_000_000

    def state(self, age_ms=300):

        return {
            "localization_valid": True,
            "sensor_timestamp_ns": (
                self.NOW - age_ms * 1_000_000
            ),
        }

    def test_01_fresh_frame(self):

        self.assertEqual(
            validate_sensor_freshness(
                self.state(),
                now_ns=self.NOW,
            ),
            (True, "SENSOR_FRAME_VALID"),
        )

    def test_02_stale_frame(self):

        self.assertEqual(
            validate_sensor_freshness(
                self.state(501),
                now_ns=self.NOW,
            ),
            (False, "STALE_SENSOR_FRAME"),
        )

    def test_03_future_frame(self):

        self.assertEqual(
            validate_sensor_freshness(
                self.state(-1),
                now_ns=self.NOW,
            ),
            (False, "FUTURE_SENSOR_TIMESTAMP"),
        )

    def test_04_missing_timestamp(self):

        state = self.state()

        del state["sensor_timestamp_ns"]

        self.assertEqual(
            validate_sensor_freshness(
                state,
                now_ns=self.NOW,
            ),
            (False, "INVALID_SENSOR_TIMESTAMP"),
        )

    def test_05_invalid_localization(self):

        state = self.state()

        state["localization_valid"] = False

        self.assertEqual(
            validate_sensor_freshness(
                state,
                now_ns=self.NOW,
            ),
            (False, "LOCALIZATION_INVALID"),
        )

    def test_06_frame_before_stop(self):

        self.assertEqual(
            validate_sensor_freshness(
                self.state(300),
                after_stop_ns=self.NOW - 200_000_000,
                now_ns=self.NOW,
            ),
            (False, "FRAME_ACQUIRED_BEFORE_STOP"),
        )

    def test_07_frame_after_stop(self):

        self.assertEqual(
            validate_sensor_freshness(
                self.state(300),
                after_stop_ns=self.NOW - 400_000_000,
                now_ns=self.NOW,
            ),
            (True, "SENSOR_FRAME_VALID"),
        )

    def test_08_frame_at_stop(self):

        self.assertEqual(
            validate_sensor_freshness(
                self.state(300),
                after_stop_ns=self.NOW - 300_000_000,
                now_ns=self.NOW,
            ),
            (False, "FRAME_ACQUIRED_BEFORE_STOP"),
        )


if __name__ == "__main__":

    unittest.main(verbosity=2)

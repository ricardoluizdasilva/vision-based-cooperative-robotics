"""Regression tests for stationary pose collection."""

import unittest
from unittest.mock import patch

from src.navigation.characterization import (
    VisualCharacterizer,
)


class CharacterizationFreshnessTests(unittest.TestCase):

    def setUp(self):

        self.characterizer = VisualCharacterizer(
            state_path="unused.json",
            validator=None,
        )

    @staticmethod
    def frame(frame_id):

        return {
            "frame_id": frame_id,
            "sensor_timestamp_ns": frame_id * 100000000,
            "session": "test-session",
            "robots": {
                "0": {
                    "x_cm": 20.0,
                    "y_cm": 30.0,
                    "robot_heading_deg": 90.0,
                },
                "1": {
                    "x_cm": 50.0,
                    "y_cm": 40.0,
                    "robot_heading_deg": 90.0,
                },
            },
        }

    def test_01_collect_recovers_after_stale_frame(self):

        sequence = [
            RuntimeError("STALE_SENSOR_FRAME"),
            self.frame(1),
            self.frame(2),
            self.frame(3),
        ]

        with patch.object(
            self.characterizer,
            "read",
            side_effect=sequence,
        ):

            result = self.characterizer.collect(
                samples=3,
                timeout_s=2,
            )

        self.assertEqual(
            len(result["samples"]),
            3,
        )

    def test_02_stale_frame_preserves_valid_samples(self):

        sequence = [
            self.frame(1),
            RuntimeError("STALE_SENSOR_FRAME"),
            self.frame(2),
            self.frame(3),
        ]

        with patch.object(
            self.characterizer,
            "read",
            side_effect=sequence,
        ):

            result = self.characterizer.collect(
                samples=2,
                timeout_s=2,
            )

        ids = [
            item["frame_id"]
            for item in result["samples"]
        ]

        self.assertEqual(ids, [1, 2])

    def test_03_persistent_stale_frames_timeout(self):

        with patch.object(
            self.characterizer,
            "read",
            side_effect=RuntimeError(
                "STALE_SENSOR_FRAME"
            ),
        ):

            with self.assertRaisesRegex(
                RuntimeError,
                "POSE_COLLECTION_TIMEOUT",
            ):

                self.characterizer.collect(
                    samples=1,
                    timeout_s=0.1,
                )

    def test_04_invalid_localization_remains_fatal(self):

        with patch.object(
            self.characterizer,
            "read",
            side_effect=RuntimeError(
                "LOCALIZATION_INVALID"
            ),
        ):

            with self.assertRaisesRegex(
                RuntimeError,
                "LOCALIZATION_INVALID",
            ):

                self.characterizer.collect(
                    samples=1,
                    timeout_s=1,
                )

    def test_05_future_timestamp_remains_fatal(self):

        with patch.object(
            self.characterizer,
            "read",
            side_effect=RuntimeError(
                "FUTURE_SENSOR_TIMESTAMP"
            ),
        ):

            with self.assertRaisesRegex(
                RuntimeError,
                "FUTURE_SENSOR_TIMESTAMP",
            ):

                self.characterizer.collect(
                    samples=1,
                    timeout_s=1,
                )

    def test_06_session_change_remains_fatal(self):

        with patch.object(
            self.characterizer,
            "read",
            side_effect=RuntimeError(
                "SESSION_CHANGED"
            ),
        ):

            with self.assertRaisesRegex(
                RuntimeError,
                "SESSION_CHANGED",
            ):

                self.characterizer.collect(
                    samples=1,
                    timeout_s=1,
                )

    def test_07_supervision_callback_remains_active(self):

        calls = []

        sequence = [
            RuntimeError("STALE_SENSOR_FRAME"),
            RuntimeError("STALE_SENSOR_FRAME"),
            self.frame(1),
        ]

        with patch.object(
            self.characterizer,
            "read",
            side_effect=sequence,
        ):

            self.characterizer.collect(
                samples=1,
                timeout_s=2,
                on_wait=lambda: calls.append(True),
            )

        self.assertEqual(len(calls), 3)


if __name__ == "__main__":
    unittest.main()

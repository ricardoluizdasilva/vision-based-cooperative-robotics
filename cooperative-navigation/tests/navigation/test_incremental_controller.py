"""V408 incremental controller tests."""

import unittest

from src.navigation.incremental_controller import (
    Action,
    Pose,
    Waypoint,
    MotionProfile,
    IncrementalController,
    normalize_angle,
)


class IncrementalControllerTests(unittest.TestCase):

    def setUp(self):

        self.keyestudio = IncrementalController(
            MotionProfile(
                1.3275004478490853,
                2.772410532951445,
                -1.5162878464864018,
                100,
            )
        )

        self.thymio = IncrementalController(
            MotionProfile(
                1.6,
                22.5,
                -22.5,
                500,
            )
        )

    def test_01_forward_x(self):

        result = self.keyestudio.decide(
            Pose(20, 20, 0),
            Waypoint(40, 20),
        )

        self.assertEqual(result.action, Action.FORWARD)

    def test_02_forward_y(self):

        result = self.keyestudio.decide(
            Pose(20, 20, 90),
            Waypoint(20, 40),
        )

        self.assertEqual(result.action, Action.FORWARD)

    def test_03_turn_left(self):

        result = self.keyestudio.decide(
            Pose(20, 20, 0),
            Waypoint(20, 40),
        )

        self.assertEqual(result.action, Action.TURN_LEFT)

    def test_04_turn_right(self):

        result = self.keyestudio.decide(
            Pose(20, 20, 90),
            Waypoint(40, 20),
        )

        self.assertEqual(result.action, Action.TURN_RIGHT)

    def test_05_goal_reached(self):

        result = self.keyestudio.decide(
            Pose(20, 20, 0),
            Waypoint(21, 20),
        )

        self.assertEqual(result.action, Action.GOAL_REACHED)

    def test_06_invalid_pose(self):

        result = self.keyestudio.decide(
            Pose(float("nan"), 20, 0),
            Waypoint(40, 20),
        )

        self.assertEqual(result.action, Action.STOP)

    def test_07_angle_wrap_positive(self):

        self.assertEqual(normalize_angle(350), -10)

    def test_08_angle_wrap_negative(self):

        self.assertEqual(normalize_angle(-350), 10)

    def test_09_thymio_angular_quantization(self):

        self.assertEqual(
            self.thymio.heading_tolerance_deg,
            11.25,
        )

    def test_10_keyestudio_angular_tolerance(self):

        self.assertEqual(
            self.keyestudio.heading_tolerance_deg,
            5.0,
        )

    def test_11_asymmetric_motion_profile(self):

        self.assertNotEqual(
            self.keyestudio.profile.left_deg,
            abs(self.keyestudio.profile.right_deg),
        )

    def test_12_invalid_motion_profile(self):

        with self.assertRaises(ValueError):

            MotionProfile(1.0, 3.0, 2.0, 100)

    def test_13_invalid_tolerance(self):

        with self.assertRaises(ValueError):

            IncrementalController(
                self.keyestudio.profile,
                goal_tolerance_cm=-1,
            )

    def test_14_small_heading_error(self):

        result = self.keyestudio.decide(
            Pose(20, 20, 3),
            Waypoint(40, 20),
        )

        self.assertEqual(result.action, Action.FORWARD)

    def test_15_invalid_waypoint(self):

        result = self.thymio.decide(
            Pose(20, 20, 0),
            Waypoint(float("inf"), 20),
        )

        self.assertEqual(result.action, Action.STOP)


if __name__ == "__main__":
    unittest.main()

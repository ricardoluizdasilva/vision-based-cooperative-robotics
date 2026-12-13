"""Characterization geometry regression tests."""

import unittest

from src.navigation.characterization import (
    calculate_motion,
    angular_difference,
    circular_mean,
)


class CharacterizationTests(unittest.TestCase):

    def pose(self, x, y, heading):

        return {
            "x_cm": x,
            "y_cm": y,
            "heading_deg": heading,
        }

    def test_01_forward_x(self):

        result = calculate_motion(
            self.pose(30, 40, 0),
            self.pose(32, 40, 0),
            100,
        )

        self.assertAlmostEqual(
            result["longitudinal_displacement_cm"], 2
        )

        self.assertAlmostEqual(
            result["lateral_displacement_cm"], 0
        )

    def test_02_forward_y(self):

        result = calculate_motion(
            self.pose(30, 40, 90),
            self.pose(30, 42, 90),
            100,
        )

        self.assertAlmostEqual(
            result["longitudinal_displacement_cm"], 2
        )

        self.assertAlmostEqual(
            result["lateral_displacement_cm"], 0
        )

    def test_03_lateral_displacement(self):

        result = calculate_motion(
            self.pose(30, 40, 90),
            self.pose(29, 42, 90),
            100,
        )

        self.assertAlmostEqual(
            result["longitudinal_displacement_cm"], 2
        )

        self.assertAlmostEqual(
            result["lateral_displacement_cm"], 1
        )

    def test_04_positive_angle_wrap(self):

        self.assertEqual(
            angular_difference(1, 359), 2
        )

    def test_05_negative_angle_wrap(self):

        self.assertEqual(
            angular_difference(359, 1), -2
        )

    def test_06_circular_mean(self):

        mean = circular_mean([359, 1])

        self.assertAlmostEqual(
            angular_difference(mean, 0), 0
        )


if __name__ == "__main__":

    unittest.main(verbosity=2)

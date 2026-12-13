"""V409.1 - Action mapping regression tests."""

import unittest

from src.execution.action_mapper import prepare_command
from src.execution.models import MotorCommand
from src.navigation.incremental_controller import Action


class ActionMapperTests(unittest.TestCase):

    def check_command(
        self, robot_id, action, expected
    ):

        command = prepare_command(robot_id, action)

        self.assertIsInstance(command, MotorCommand)

        self.assertEqual(
            command.robot_id,
            robot_id,
        )

        self.assertEqual(
            (
                command.left,
                command.right,
                command.duration_ms,
            ),
            expected,
        )

    def test_01_thymio_forward(self):

        self.check_command(
            "0", Action.FORWARD, (100, 100, 500)
        )

    def test_02_thymio_left(self):

        self.check_command(
            "0", Action.TURN_LEFT, (-100, 100, 500)
        )

    def test_03_thymio_right(self):

        self.check_command(
            "0", Action.TURN_RIGHT, (100, -100, 500)
        )

    def test_04_keyestudio_forward(self):

        self.check_command(
            "1", Action.FORWARD, (30, 30, 100)
        )

    def test_05_keyestudio_left(self):

        self.check_command(
            "1", Action.TURN_LEFT, (-30, 30, 100)
        )

    def test_06_keyestudio_right(self):

        self.check_command(
            "1", Action.TURN_RIGHT, (30, -30, 100)
        )

    def test_07_stop_not_motion(self):

        with self.assertRaises(ValueError):

            prepare_command("0", Action.STOP)

    def test_08_goal_reached_not_motion(self):

        with self.assertRaises(ValueError):

            prepare_command("1", Action.GOAL_REACHED)

    def test_09_invalid_robot(self):

        with self.assertRaises(ValueError):

            prepare_command("2", Action.FORWARD)

    def test_10_unique_command_ids(self):

        first = prepare_command(
            "0", Action.FORWARD
        )

        second = prepare_command(
            "0", Action.FORWARD
        )

        self.assertNotEqual(
            first.command_id,
            second.command_id,
        )

    def test_11_invalid_action(self):

        with self.assertRaises(ValueError):

            prepare_command("1", "UNKNOWN")


if __name__ == "__main__":
    unittest.main()

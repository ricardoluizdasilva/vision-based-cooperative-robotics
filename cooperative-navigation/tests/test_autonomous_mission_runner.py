"""V420.4.3.5 - Autonomous model runner tests."""

import unittest
from dataclasses import dataclass

import test_autonomous_mission_client as client_tests

from src.execution.autonomous_mission_heartbeat import (
    AutonomousMissionHeartbeat,
)
from src.execution.autonomous_mission_session import (
    AutonomousMissionSession,
)
from src.execution.autonomous_model_runner import (
    AutonomousModelRunner,
)


@dataclass
class Pose:

    x_cm: float
    y_cm: float
    heading_deg: float


class TestPlanner:

    def __init__(self, actions):

        self.actions = iter(actions)
        self.completed = False

    def next_step(self, pose, thymio_position):

        action = next(self.actions, "GOAL_REACHED")

        self.completed = action == "GOAL_REACHED"

        return {
            "action": action,
            "navigation_authorized": False,
            "predicted_pose": {
                "x_cm": pose.x_cm + 1.0,
                "y_cm": pose.y_cm,
                "heading_deg": pose.heading_deg,
            },
        }


class AutonomousModelRunnerTests(unittest.TestCase):

    def setUp(self):

        self.fixture = (
            client_tests.AutonomousMissionClientTests(
                methodName="test_connect"
            )
        )

        self.fixture.setUp()

        self.addCleanup(self.fixture.tearDown)

        self.client = self.fixture.client

        self.heartbeat = AutonomousMissionHeartbeat(
            self.client,
            interval_s=0.05,
        )

        self.session = AutonomousMissionSession(
            self.client,
            self.heartbeat,
        )

        self.addCleanup(self.session.close)

        self.runner = AutonomousModelRunner(
            self.session
        )

        self.pose = Pose(20.0, 20.0, 90.0)

    def run_mission(self, actions):

        return self.runner.run(
            TestPlanner(actions),
            self.pose,
            (40.0, 40.0),
            mission_id="model-mission-1",
        )

    def test_complete_model_mission(self):

        result = self.run_mission([
            "FORWARD",
            "TURN_LEFT",
            "FORWARD",
        ])

        self.assertTrue(result["completed"])
        self.assertEqual(result["total_actions"], 3)
        self.assertEqual(
            result["session"]["state"],
            "COMPLETED",
        )

        self.assertFalse(self.client.connected)

    def test_model_pose_evolution(self):

        self.run_mission([
            "FORWARD",
            "FORWARD",
            "FORWARD",
        ])

        self.assertEqual(
            self.runner.final_pose.x_cm,
            23.0,
        )

    def test_goal_reached_without_actions(self):

        result = self.run_mission([])

        self.assertTrue(result["completed"])
        self.assertEqual(result["total_actions"], 0)

    def test_action_limit(self):

        with self.assertRaisesRegex(
            RuntimeError,
            "ACTION_LIMIT_REACHED",
        ):

            self.run_mission(
                ["FORWARD"] * 11
            )

        self.assertFalse(self.runner.completed)
        self.assertEqual(len(self.runner.steps), 10)
        self.assertEqual(self.session.state, "FAULT")
        self.assertFalse(self.client.connected)

    def test_invalid_model_action(self):

        with self.assertRaisesRegex(
            RuntimeError,
            "INVALID_MODEL_ACTION",
        ):

            self.run_mission(["INVALID"])

        self.assertEqual(self.session.state, "FAULT")
        self.assertFalse(self.client.connected)

    def test_runner_reuse_forbidden(self):

        self.run_mission(["FORWARD"])

        with self.assertRaisesRegex(
            RuntimeError,
            "RUNNER_REUSE_FORBIDDEN",
        ):

            self.run_mission(["FORWARD"])

    def test_no_physical_commands(self):

        result = self.run_mission([
            "FORWARD",
            "TURN_RIGHT",
        ])

        self.assertEqual(
            result["physical_commands_sent"], 0
        )

        self.assertFalse(
            result["physical_motion_enabled"]
        )

        self.assertFalse(
            result["navigation_authorized"]
        )

        for request in self.fixture.received:

            self.assertNotIn(
                request["command"],
                {"ARM", "MOVE", "DISARM", "RESET"},
            )

    def test_model_verification_mode(self):

        result = self.run_mission(["FORWARD"])

        self.assertEqual(
            result["steps"][0]["verification_mode"],
            "MODEL_ONLY",
        )



    def test_simulation_budget_bounds(self):

        self.assertEqual(
            self.runner.maximum_actions, 10
        )

        runner = AutonomousModelRunner(
            self.session,
            maximum_actions=100,
        )

        self.assertEqual(
            runner.maximum_actions, 100
        )

        for value in (0, 101, -1, True, 10.5):

            with self.subTest(value=value), self.assertRaises(ValueError):

                AutonomousModelRunner(
                    self.session,
                    maximum_actions=value,
                )


if __name__ == "__main__":
    unittest.main()

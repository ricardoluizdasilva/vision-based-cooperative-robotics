"""V420.4.3.5b - Real planner integration tests.

Historical experimental fixture, model execution only.
No physical movement or live perception certification.
"""

import json
import unittest
from pathlib import Path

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
from src.navigation.autonomous_mission_v420 import (
    AutonomousMission,
)
from src.navigation.experimental_motion_model import (
    ExperimentalMotionModel,
)
from src.navigation.incremental_controller import Pose


class RealPlannerIntegrationTests(unittest.TestCase):

    MISSION_PATH = Path(
        "evidencias/missoes/"
        "V420_MISSION_20261208_001044_751984.json"
    )

    REFERENCE_PATH = Path(
        "evidencias/missoes/"
        "V4202_AUTONOMOUS_20261208_001435_882236.json"
    )

    def setUp(self):

        self.mission = json.loads(
            self.MISSION_PATH.read_text()
        )

        self.reference = json.loads(
            self.REFERENCE_PATH.read_text()
        )

        self.model = ExperimentalMotionModel(
            "config/robots/"
            "motion_model_keyestudio_v407.json"
        )

        self.manager = AutonomousMission(
            self.mission,
            self.model,
        )

        self.pose = Pose(
            **self.mission["poses"]["1"]
        )

        thymio = self.mission["poses"]["0"]

        self.thymio_position = (
            thymio["x_cm"],
            thymio["y_cm"],
        )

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
            interval_s=0.2,
        )

        self.session = AutonomousMissionSession(
            self.client,
            self.heartbeat,
        )

        self.addCleanup(self.session.close)

        self.runner = AutonomousModelRunner(
            self.session,
            maximum_actions=10,
        )

    def test_reference_is_model_only(self):

        self.assertEqual(
            self.reference["result"], "PASS"
        )

        self.assertEqual(
            self.reference["physical_commands_sent"], 0
        )

        self.assertIs(
            self.reference["navigation_authorized"],
            False,
        )

        self.assertEqual(
            Path(self.reference["source_mission"]).resolve(),
            self.MISSION_PATH.resolve(),
        )

    def test_real_planner_first_decision(self):

        decision = self.manager.next_step(
            self.pose,
            self.thymio_position,
        )

        expected = self.reference["steps"][0]

        self.assertEqual(
            decision["action"],
            expected["action"],
        )

        self.assertIs(
            decision["navigation_authorized"],
            False,
        )

    def test_real_planner_krpc_integration(self):

        expected_actions = self.reference[
            "total_impulses"
        ]

        if expected_actions <= 10:

            result = self.runner.run(
                self.manager,
                self.pose,
                self.thymio_position,
                mission_id="real-planner-model-1",
            )

            self.assertTrue(result["completed"])

            self.assertEqual(
                result["total_actions"],
                expected_actions,
            )

            self.assertEqual(
                self.session.state,
                "COMPLETED",
            )

            print(
                "\nREAL PLANNER: MODEL MISSION COMPLETED"
            )

        else:

            with self.assertRaisesRegex(
                RuntimeError,
                "ACTION_LIMIT_REACHED",
            ):

                self.runner.run(
                    self.manager,
                    self.pose,
                    self.thymio_position,
                    mission_id="real-planner-model-1",
                )

            self.assertEqual(
                len(self.runner.steps), 10
            )

            self.assertFalse(self.runner.completed)

            self.assertEqual(
                self.session.state, "FAULT"
            )

            print(
                "\nREAL PLANNER: ACTION LIMIT ENFORCED"
            )

        observed = [
            step["action"]
            for step in self.runner.steps
        ]

        expected = [
            step["action"]
            for step in self.reference["steps"]
            if step["action"] != "GOAL_REACHED"
        ][:10]

        self.assertEqual(observed, expected)

        self.assertFalse(self.client.connected)

        self.assertFalse(
            self.heartbeat.thread.is_alive()
        )

        for request in self.fixture.received:

            self.assertNotIn(
                request["command"],
                {"ARM", "MOVE", "DISARM", "RESET"},
            )

        print("REFERENCE ACTIONS:", expected_actions)
        print("EXECUTED SIMULATED ACTIONS:", len(observed))
        print("ACTION SEQUENCE:", observed)
        print("SESSION STATE:", self.session.state)
        print("PHYSICAL COMMANDS SENT: 0")



    def test_full_reference_mission(self):

        self.runner = AutonomousModelRunner(
            self.session,
            maximum_actions=100,
        )

        result = self.runner.run(
            self.manager,
            self.pose,
            self.thymio_position,
            mission_id="full-reference-model-1",
        )

        self.assertTrue(result["completed"])

        self.assertEqual(
            result["total_actions"],
            self.reference["total_impulses"],
        )

        self.assertEqual(
            self.session.state,
            "COMPLETED",
        )

        observed = [
            step["action"]
            for step in self.runner.steps
        ]

        expected = [
            step["action"]
            for step in self.reference["steps"]
            if step["action"] != "GOAL_REACHED"
        ]

        self.assertEqual(observed, expected)

        for field in ("x_cm", "y_cm", "heading_deg"):

            self.assertAlmostEqual(
                getattr(self.runner.final_pose, field),
                self.reference["final_pose"][field],
                places=6,
            )

        self.assertFalse(self.client.connected)
        self.assertFalse(self.heartbeat.thread.is_alive())

        self.assertEqual(
            result["physical_commands_sent"], 0
        )

        self.assertFalse(
            result["navigation_authorized"]
        )

        commands = [
            request["command"]
            for request in self.fixture.received
        ]

        self.assertEqual(
            commands.count("MISSION_ACTION"),
            self.reference["total_impulses"],
        )

        self.assertEqual(
            commands.count("MISSION_VERIFY"),
            self.reference["total_impulses"],
        )

        self.assertEqual(
            commands.count("MISSION_COMPLETE"), 1
        )

        self.assertEqual(
            commands[-1], "MISSION_COMPLETE"
        )

        self.assertTrue(
            {"ARM", "MOVE", "DISARM", "RESET"}
            .isdisjoint(commands)
        )

        print("\nFULL REFERENCE MISSION: PASS")
        print("SIMULATED ACTIONS:", result["total_actions"])
        print("FINAL POSE:", self.runner.final_pose)
        print("SESSION STATE:", self.session.state)
        print("PHYSICAL COMMANDS SENT: 0")


if __name__ == "__main__":
    unittest.main()

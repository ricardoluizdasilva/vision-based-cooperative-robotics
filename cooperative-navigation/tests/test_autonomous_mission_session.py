"""V420.4.3.4 - Mission session tests."""

import unittest

import test_autonomous_mission_client as client_tests

from src.execution.autonomous_mission_heartbeat import (
    AutonomousMissionHeartbeat,
)
from src.execution.autonomous_mission_session import (
    AutonomousMissionSession,
)


class AutonomousMissionSessionTests(unittest.TestCase):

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

    def begin(self):

        self.session.connect()
        self.session.start_mission("mission-1")

    def action(self, action="FORWARD"):

        return self.session.request_action(
            action,
            simulated_perception_valid=True,
        )

    def verify(self):

        return self.session.verify_action(
            simulated_stop_verified=True,
        )

    def test_complete_mission(self):

        self.begin()

        for action in (
            "FORWARD",
            "TURN_LEFT",
            "TURN_RIGHT",
        ):

            self.action(action)
            self.verify()

        response = self.session.complete_mission(
            simulated_goal_verified=True,
        )

        self.assertEqual(response["status"], "ACK")

        state = self.session.status()

        self.assertEqual(state["state"], "COMPLETED")
        self.assertTrue(state["completed"])
        self.assertEqual(state["completed_actions"], 3)
        self.assertIsNone(state["fault_reason"])

        self.assertFalse(self.client.connected)
        self.assertFalse(self.heartbeat.thread.is_alive())

    def test_action_identifier_correlation(self):

        self.begin()

        response = self.action()

        action_id = response["command_id"]

        self.verify()

        messages = [
            request
            for request in self.fixture.received
            if request["command"] == "MISSION_VERIFY"
        ]

        self.assertEqual(len(messages), 1)

        self.assertEqual(
            messages[0]["payload"]["action_command_id"],
            action_id,
        )

    def test_start_requires_connection(self):

        with self.assertRaises(RuntimeError):

            self.session.start_mission("mission-1")

        self.assertEqual(self.session.state, "FAULT")

    def test_second_action_requires_verification(self):

        self.begin()
        self.action()

        with self.assertRaises(RuntimeError):

            self.action()

        self.assertEqual(self.session.state, "FAULT")

        self.assertFalse(self.client.connected)

    def test_verify_requires_pending_action(self):

        self.begin()

        with self.assertRaises(RuntimeError):

            self.verify()

        self.assertEqual(self.session.state, "FAULT")

    def test_complete_requires_verified_action(self):

        self.begin()
        self.action()

        with self.assertRaises(RuntimeError):

            self.session.complete_mission(
                simulated_goal_verified=True,
            )

        self.assertEqual(self.session.state, "FAULT")

    def test_abort_mission(self):

        self.begin()

        self.session.abort()

        self.assertEqual(self.session.state, "FAULT")
        self.assertFalse(self.client.connected)

        self.assertFalse(
            self.heartbeat.thread.is_alive()
        )

        self.assertTrue(
            any(
                request["command"] == "STOP"
                for request in self.fixture.received
            )
        )

    def test_invalid_action_revokes_session(self):

        self.begin()

        with self.assertRaises(RuntimeError):

            self.action("INVALID")

        self.assertEqual(self.session.state, "FAULT")
        self.assertTrue(self.client.fault_latched)

    def test_server_rejection(self):

        self.begin()

        self.fixture.response_mode = "ERROR"

        with self.assertRaises(RuntimeError):

            self.action()

        self.assertEqual(self.session.state, "FAULT")

        self.assertFalse(self.client.connected)

    def test_session_reuse_forbidden(self):

        self.begin()

        self.session.abort()

        with self.assertRaises(RuntimeError):

            self.session.connect()

    def test_close_active_mission(self):

        self.begin()

        self.session.close()

        self.assertEqual(self.session.state, "FAULT")
        self.assertFalse(self.client.connected)

    def test_physical_commands_disabled(self):

        self.begin()

        self.action()
        self.verify()

        state = self.session.status()

        self.assertEqual(
            state["physical_commands_sent"], 0
        )

        self.assertFalse(
            state["physical_motion_enabled"]
        )

        self.assertFalse(
            state["navigation_authorized"]
        )

        for request in self.fixture.received:

            self.assertNotIn(
                request["command"],
                {"ARM", "MOVE", "DISARM", "RESET"},
            )


if __name__ == "__main__":
    unittest.main()

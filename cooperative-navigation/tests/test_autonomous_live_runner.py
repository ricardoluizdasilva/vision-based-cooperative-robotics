"""V420.4.5a - Live runner safety regression.

Simulation only. No network or physical actuator access.
"""

import unittest
from unittest.mock import Mock, patch

from src.execution.autonomous_live_runner import (
    AutonomousLiveRunner,
)
from src.execution.autonomous_mission_client import (
    AutonomousMissionClient,
)
from src.execution.autonomous_mission_heartbeat import (
    AutonomousMissionHeartbeat,
)
from src.execution.autonomous_mission_session import (
    AutonomousMissionSession,
)


class LiveRunnerTests(unittest.TestCase):

    def setUp(self):

        client = AutonomousMissionClient(
            host="127.0.0.1",
            port=18768,
            timeout_s=0.2,
        )

        heartbeat = AutonomousMissionHeartbeat(client)

        self.session = AutonomousMissionSession(
            client,
            heartbeat,
        )

        self.feedback = Mock()

        self.runner = AutonomousLiveRunner(
            self.session,
            self.feedback,
        )

        self.now = 10_000_000_000

        self.result = {
            "physical_commands_sent": 0,
            "physical_motion_authorized": False,
            "navigation_authorized": False,
            "sensor_timestamp_ns": (
                self.now - 350_000_000
            ),
            "decision": {
                "action": "TURN_RIGHT",
                "navigation_authorized": False,
            },
        }

        self.feedback.next_decision.return_value = (
            self.result
        )

        clock = patch(
            "src.execution.autonomous_live_runner.boottime_ns",
            return_value=self.now,
        )

        clock.start()
        self.addCleanup(clock.stop)

        for name in (
            "connect",
            "start_mission",
            "check_communication",
            "request_action",
            "verify_action",
            "close",
        ):

            setattr(self.session, name, Mock())

        self.session.request_action.return_value = {
            "command_id": "simulated-command-1"
        }

    def assert_rejected(self, reason):

        with self.assertRaisesRegex(
            RuntimeError, reason
        ):
            self.runner.run(mission_id="test-mission")

        self.session.request_action.assert_not_called()
        self.session.verify_action.assert_not_called()
        self.session.close.assert_called_once()

        self.assertTrue(self.runner.failed)

    def test_valid_decision(self):

        report = self.runner.run(
            mission_id="test-mission"
        )

        self.assertEqual(report["result"], "PASS")

        self.session.request_action.assert_called_once_with(
            "TURN_RIGHT",
            simulated_perception_valid=True,
        )

        self.session.verify_action.assert_called_once_with(
            simulated_stop_verified=True,
        )

        self.session.close.assert_called_once()

        self.assertFalse(report["mechanical_stop_verified"])
        self.assertFalse(report["goal_completion_claimed"])
        self.assertEqual(report["physical_commands_sent"], 0)

    def test_stale_frame_rejected(self):

        self.result["sensor_timestamp_ns"] = (
            self.now - 501_000_000
        )

        self.assert_rejected(
            "STALE_OR_INVALID_LIVE_DECISION"
        )

    def test_future_frame_rejected(self):

        self.result["sensor_timestamp_ns"] = (
            self.now + 1_000_000
        )

        self.assert_rejected(
            "STALE_OR_INVALID_LIVE_DECISION"
        )

    def test_insufficient_dispatch_margin(self):

        self.result["sensor_timestamp_ns"] = (
            self.now - 480_000_000
        )

        self.assert_rejected(
            "INSUFFICIENT_FRESHNESS_MARGIN"
        )

    def test_physical_authorization_rejected(self):

        self.result["physical_motion_authorized"] = True

        self.assert_rejected(
            "UNEXPECTED_PHYSICAL_AUTHORIZATION"
        )

    def test_navigation_authorization_rejected(self):

        self.result["decision"][
            "navigation_authorized"
        ] = True

        self.assert_rejected(
            "UNEXPECTED_NAVIGATION_AUTHORIZATION"
        )

    def test_invalid_action_rejected(self):

        self.result["decision"]["action"] = "ARM"

        self.assert_rejected("INVALID_LIVE_ACTION")

    def test_missing_observation_rejected(self):

        self.feedback.next_decision.side_effect = (
            RuntimeError("FRESH_OBSERVATION_TIMEOUT")
        )

        self.assert_rejected(
            "FRESH_OBSERVATION_TIMEOUT"
        )

    def test_expiration_during_request(self):

        with patch(
            "src.execution.autonomous_live_runner.boottime_ns",
            side_effect=[
                self.now,
                self.now + 200_000_000,
            ],
        ), self.assertRaisesRegex(
            RuntimeError,
            "STALE_OR_INVALID_LIVE_DECISION",
        ):

            self.runner.run(
                mission_id="test-mission"
            )

        self.session.request_action.assert_called_once()
        self.session.verify_action.assert_not_called()
        self.session.close.assert_called_once()

        self.assertTrue(self.runner.failed)

    def test_runner_reuse_rejected(self):

        self.runner.run(mission_id="test-mission")

        with self.assertRaisesRegex(
            RuntimeError,
            "LIVE_RUNNER_REUSE_FORBIDDEN",
        ):
            self.runner.run(mission_id="second-mission")

        self.session.request_action.assert_called_once()


if __name__ == "__main__":
    unittest.main()

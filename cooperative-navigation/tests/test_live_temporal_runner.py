"""EXP58C - Live temporal runner tests."""

import unittest
from unittest.mock import MagicMock, patch

from src.execution.live_temporal_runner import (
    LiveTemporalRunner,
)
from src.execution.live_temporal_session import (
    LiveTemporalSession,
)

BASE = 10_000_000_000
MS = 1_000_000


class TestLiveTemporalRunner(unittest.TestCase):

    def setUp(self):

        self.session = object.__new__(
            LiveTemporalSession
        )

        for method in (
            "connect",
            "start_mission",
            "request_challenge",
            "request_live_action",
            "verify_action",
            "close",
        ):

            setattr(
                self.session,
                method,
                MagicMock(),
            )

        self.session.request_challenge.return_value = {
            "received_boottime_ns": BASE + 10 * MS,
        }

        self.session.request_live_action.return_value = {
            "command_id": "command-1",
        }

        self.feedback = MagicMock()

        self.observation = {
            "session": "visual-session-1",
            "frame_id": 100,
            "sensor_timestamp_ns": BASE + 80 * MS,
            "decision": {
                "action": "TURN_RIGHT",
            },
        }

        self.feedback.next_decision.return_value = (
            self.observation
        )

        self.runner = LiveTemporalRunner(
            self.session,
            self.feedback,
        )

    def execute(self, times=None):

        if times is None:
            times = [0, 11, 330, 331, 340]

        with patch(
            "src.execution.live_temporal_runner.boottime_ns",
            side_effect=[
                BASE + value * MS
                for value in times
            ],
        ):

            return self.runner.run(
                mission_id="exp58c-test"
            )

    def test_valid_transaction(self):

        report = self.execute()

        self.assertEqual(report["result"], "PASS")
        self.assertEqual(report["physical_commands_sent"], 0)

        self.assertEqual(
            report["challenge_to_action_ack_ms"],
            340.0,
        )

        self.assertEqual(
            report["local_remaining_budget_ms"],
            160.0,
        )

        self.assertTrue(
            report["post_challenge_observation"]
        )

        self.assertFalse(
            report["mechanical_stop_verified"]
        )

        self.feedback.next_decision.assert_called_once_with(
            after_stop_ns=BASE + 10 * MS
        )

        self.session.verify_action.assert_called_once_with(
            simulated_stop_verified=True
        )

        self.session.close.assert_called_once()

    def test_observation_before_challenge(self):

        self.observation["sensor_timestamp_ns"] = BASE

        with self.assertRaisesRegex(
            RuntimeError,
            "OBSERVATION_NOT_POST_CHALLENGE",
        ):
            self.execute()

        self.session.request_live_action.assert_not_called()
        self.session.close.assert_called_once()

    def test_observation_at_challenge(self):

        self.observation["sensor_timestamp_ns"] = (
            BASE + 10 * MS
        )

        with self.assertRaisesRegex(
            RuntimeError,
            "OBSERVATION_NOT_POST_CHALLENGE",
        ):
            self.execute()

        self.session.request_live_action.assert_not_called()

    def test_future_observation(self):

        self.observation["sensor_timestamp_ns"] = (
            BASE + 400 * MS
        )

        with self.assertRaisesRegex(
            RuntimeError,
            "OBSERVATION_NOT_POST_CHALLENGE",
        ):
            self.execute()

        self.session.request_live_action.assert_not_called()

    def test_budget_expired_before_dispatch(self):

        with self.assertRaisesRegex(
            RuntimeError,
            "CHALLENGE_BUDGET_EXPIRED_BEFORE_DISPATCH",
        ):
            self.execute([0, 11, 500])

        self.session.request_live_action.assert_not_called()
        self.session.close.assert_called_once()

    def test_budget_expired_after_ack(self):

        with self.assertRaisesRegex(
            RuntimeError,
            "LOCAL_BUDGET_EXPIRED_AFTER_ACK",
        ):
            self.execute([0, 11, 450, 451, 500])

        self.session.request_live_action.assert_called_once()
        self.session.verify_action.assert_not_called()
        self.session.close.assert_called_once()

    def test_invalid_challenge_timestamp(self):

        self.session.request_challenge.return_value = {
            "received_boottime_ns": BASE - MS,
        }

        with self.assertRaisesRegex(
            RuntimeError,
            "INVALID_CHALLENGE_TIMESTAMP",
        ):
            self.execute([0])

        self.feedback.next_decision.assert_not_called()
        self.session.close.assert_called_once()

    def test_perception_failure(self):

        self.feedback.next_decision.side_effect = (
            RuntimeError("FRESH_OBSERVATION_TIMEOUT")
        )

        with self.assertRaisesRegex(
            RuntimeError,
            "FRESH_OBSERVATION_TIMEOUT",
        ):
            self.execute([0, 11])

        self.session.request_live_action.assert_not_called()
        self.session.close.assert_called_once()
        self.assertTrue(self.runner.failed)

    def test_network_failure(self):

        self.session.request_live_action.side_effect = (
            RuntimeError("COMMUNICATION_LOST")
        )

        with self.assertRaisesRegex(
            RuntimeError,
            "COMMUNICATION_LOST",
        ):
            self.execute([0, 11, 330, 331])

        self.session.verify_action.assert_not_called()
        self.session.close.assert_called_once()

    def test_runner_reuse_forbidden(self):

        self.execute()

        with self.assertRaisesRegex(
            RuntimeError,
            "RUNNER_REUSE_FORBIDDEN",
        ):
            self.runner.run(
                mission_id="exp58c-test"
            )

        self.session.request_live_action.assert_called_once()


if __name__ == "__main__":
    unittest.main()

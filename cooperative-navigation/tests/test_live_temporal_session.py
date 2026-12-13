"""V420.4.5b - Temporal client validation."""

import json
import unittest
from unittest.mock import patch

from src.execution.autonomous_mission_client import (
    AutonomousMissionClient,
)
from src.execution.autonomous_mission_heartbeat import (
    AutonomousMissionHeartbeat,
)
from src.execution.live_temporal_codec import (
    LiveTemporalCodec,
)
from src.execution.live_temporal_session import (
    LiveTemporalSession,
)

MISSION_ID = "exp58c-live-temporal"
NONCE = "a" * 32
BASE_NS = 10_000_000_000


def challenge_payload():

    return {
        "accepted": True,
        "reason": "TEMPORAL_CHALLENGE_ISSUED",
        "mission_id": MISSION_ID,
        "nonce": NONCE,
        "ttl_ms": 500,
        "allowed_actions": [
            "FORWARD",
            "TURN_LEFT",
            "TURN_RIGHT",
        ],
        "simulated": True,
        "physical_commands_sent": 0,
        "physical_motion_enabled": False,
        "navigation_authorized": False,
    }


def action_payload():

    return {
        "mission_id": MISSION_ID,
        "action": "TURN_RIGHT",
        "nonce": NONCE,
        "visual_session": "visual-session-1",
        "frame_id": 100,
        "simulated_perception_valid": True,
    }


class TestLiveTemporalCodec(unittest.TestCase):

    def setUp(self):

        self.codec = LiveTemporalCodec()

    def validate_challenge(self, payload):

        request, _ = self.codec.prepare_request(
            "MISSION_CHALLENGE",
            {"mission_id": MISSION_ID},
        )

        response = {
            "protocol_version": request[
                "protocol_version"
            ],
            "robot_id": request["robot_id"],
            "command_id": request["command_id"],
            "status": "ACK",
            "payload": payload,
        }

        return self.codec.validate_response(
            (json.dumps(response) + "\n").encode(),
            request,
        )

    def test_valid_challenge(self):

        response = self.validate_challenge(
            challenge_payload()
        )

        self.assertEqual(
            response["payload"]["nonce"],
            NONCE,
        )

    def test_invalid_challenge_fields(self):

        cases = [
            ("nonce", "invalid"),
            ("ttl_ms", 501),
            ("ttl_ms", True),
            ("mission_id", "other-mission"),
            ("allowed_actions", []),
            ("allowed_actions", ["INVALID"]),
            (
                "allowed_actions",
                ["FORWARD", "FORWARD"],
            ),
            ("physical_motion_enabled", True),
            ("physical_commands_sent", 1),
            ("navigation_authorized", True),
            ("simulated", False),
            ("accepted", False),
            ("reason", "INVALID_REASON"),
        ]

        for field, value in cases:

            with self.subTest(field=field, value=value):

                payload = challenge_payload()
                payload[field] = value

                with self.assertRaises(RuntimeError):

                    self.validate_challenge(payload)

    def test_valid_live_action(self):

        request, encoded = self.codec.prepare_request(
            "MISSION_ACTION_LIVE",
            action_payload(),
        )

        self.assertEqual(
            request["command"],
            "MISSION_ACTION_LIVE",
        )

        self.assertTrue(encoded.endswith(b"\n"))

    def test_invalid_live_action_fields(self):

        cases = [
            ("action", "INVALID"),
            ("nonce", "invalid"),
            ("visual_session", ""),
            ("frame_id", 0),
            ("frame_id", True),
            ("simulated_perception_valid", False),
        ]

        for field, value in cases:

            with self.subTest(field=field, value=value):

                payload = action_payload()
                payload[field] = value

                with self.assertRaises(RuntimeError):

                    self.codec.prepare_request(
                        "MISSION_ACTION_LIVE",
                        payload,
                    )

    def test_legacy_and_physical_commands_blocked(self):

        for command in (
            "MISSION_ACTION",
            "ARM",
            "MOVE",
            "RESET",
        ):

            with (
                self.subTest(command=command),
                self.assertRaises(RuntimeError),
            ):
                self.codec.prepare_request(command)


class TestLiveTemporalSession(unittest.TestCase):

    def setUp(self):

        self.client = AutonomousMissionClient(
            port=18769,
            timeout_s=0.2,
        )

        self.client.codec = LiveTemporalCodec()

        self.heartbeat = AutonomousMissionHeartbeat(
            self.client,
            interval_s=0.2,
        )

        self.session = LiveTemporalSession(
            self.client,
            self.heartbeat,
        )

        self.session.state = "MISSION_ACTIVE"
        self.session.mission_id = MISSION_ID

        self.session.challenge = {
            "nonce": NONCE,
            "allowed_actions": (
                "FORWARD",
                "TURN_LEFT",
                "TURN_RIGHT",
            ),
            "ttl_ms": 500,
        }

        self.session.challenge_requested_ns = BASE_NS

        self.session.challenge_received_ns = (
            BASE_NS + 10_000_000
        )

        self.observation = {
            "session": "visual-session-1",
            "frame_id": 100,
            "sensor_timestamp_ns": (
                BASE_NS + 50_000_000
            ),
            "physical_commands_sent": 0,
            "physical_motion_authorized": False,
            "navigation_authorized": False,
            "decision": {
                "action": "TURN_RIGHT",
                "navigation_authorized": False,
            },
        }

        patches = [
            patch.object(
                self.session,
                "check_communication",
            ),
            patch.object(
                self.client,
                "_fail",
            ),
            patch.object(
                self.heartbeat,
                "stop",
            ),
            patch(
                "src.execution.live_temporal_session."
                "boottime_ns",
                return_value=BASE_NS + 300_000_000,
            ),
        ]

        for item in patches:

            item.start()
            self.addCleanup(item.stop)

        self.request_mock = patch.object(
            self.client,
            "request",
            return_value={
                "command_id": "action-command-1",
                "payload": {
                    "reason": (
                        "SIMULATED_LIVE_ACTION_ACCEPTED"
                    ),
                },
            },
        )

        self.request = self.request_mock.start()

        self.addCleanup(self.request_mock.stop)

    def assert_rejected(self):

        with self.assertRaises(RuntimeError):

            self.session.request_live_action(
                self.observation
            )

        self.request.assert_not_called()

        self.assertEqual(
            self.session.state,
            "FAULT",
        )

    def test_valid_live_action(self):

        self.session.request_live_action(
            self.observation
        )

        self.assertEqual(
            self.session.state,
            "VERIFY_PENDING",
        )

        self.assertTrue(
            self.session.challenge_consumed
        )

        self.request.assert_called_once_with(
            "MISSION_ACTION_LIVE",
            action_payload(),
        )

    def test_observation_before_challenge(self):

        self.observation["sensor_timestamp_ns"] = (
            BASE_NS
        )

        self.assert_rejected()

    def test_observation_at_challenge(self):

        self.observation["sensor_timestamp_ns"] = (
            self.session.challenge_received_ns
        )

        self.assert_rejected()

    def test_future_observation(self):

        self.observation["sensor_timestamp_ns"] = (
            BASE_NS + 400_000_000
        )

        self.assert_rejected()

    def test_expired_local_budget(self):

        self.session.challenge_requested_ns = (
            BASE_NS - 200_000_000
        )

        self.assert_rejected()

    def test_action_outside_scope(self):

        self.session.challenge[
            "allowed_actions"
        ] = ("FORWARD",)

        self.assert_rejected()

    def test_physical_authorization_rejected(self):

        self.observation[
            "physical_motion_authorized"
        ] = True

        self.assert_rejected()

    def test_navigation_authorization_rejected(self):

        self.observation["decision"][
            "navigation_authorized"
        ] = True

        self.assert_rejected()

    def test_missing_challenge(self):

        self.session.challenge = None

        self.assert_rejected()

    def test_consumed_challenge(self):

        self.session.challenge_consumed = True

        self.assert_rejected()

    def test_legacy_action_blocked(self):

        with self.assertRaises(RuntimeError):

            self.session.request_action(
                "TURN_RIGHT",
                simulated_perception_valid=True,
            )

        self.request.assert_not_called()

    def test_network_failure_prevents_retry(self):

        self.request.side_effect = RuntimeError(
            "COMMUNICATION_LOST"
        )

        with self.assertRaises(RuntimeError):

            self.session.request_live_action(
                self.observation
            )

        self.assertTrue(
            self.session.challenge_consumed
        )

        self.assertEqual(
            self.session.state,
            "FAULT",
        )

        with self.assertRaises(RuntimeError):

            self.session.request_live_action(
                self.observation
            )

        self.request.assert_called_once()

    def test_challenge_acquisition(self):

        self.session.challenge = None

        self.request.return_value = {
            "payload": challenge_payload(),
        }

        grant = self.session.request_challenge()

        self.assertEqual(grant["nonce"], NONCE)

        self.assertEqual(
            grant["received_boottime_ns"],
            BASE_NS + 300_000_000,
        )

        self.request.assert_called_once_with(
            "MISSION_CHALLENGE",
            {"mission_id": MISSION_ID},
        )

    def test_second_challenge_rejected(self):

        with self.assertRaises(RuntimeError):

            self.session.request_challenge()

        self.request.assert_not_called()


if __name__ == "__main__":

    unittest.main()

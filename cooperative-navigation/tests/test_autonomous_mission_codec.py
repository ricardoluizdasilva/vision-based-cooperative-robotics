"""V420.4.3.1 - Autonomous mission codec tests."""

import json
import unittest

from src.execution.autonomous_mission_codec import (
    AutonomousMissionCodec,
)
from src.execution.krcp_transport import KRCPMessageCodec


class AutonomousMissionCodecTests(unittest.TestCase):

    def setUp(self):

        self.codec = AutonomousMissionCodec()

    def response(self, request):

        return {
            "protocol_version": 1,
            "robot_id": "keyestudio",
            "command_id": request["command_id"],
            "status": "ACK",
            "payload": {
                "response": "PONG",
                "simulated": True,
                "physical_motion_enabled": False,
                "navigation_authorized": False,
            },
        }

    @staticmethod
    def encode(response):

        return (
            json.dumps(response) + "\n"
        ).encode("utf-8")

    def test_ping_request(self):

        request, raw = self.codec.prepare_request("PING")

        self.assertEqual(request["command"], "PING")
        self.assertEqual(request["payload"], {})
        self.assertTrue(raw.endswith(b"\n"))
        self.assertEqual(json.loads(raw), request)

    def test_unique_command_ids(self):

        first, _ = self.codec.prepare_request("PING")
        second, _ = self.codec.prepare_request("PING")

        self.assertNotEqual(
            first["command_id"],
            second["command_id"],
        )

    def test_all_mission_commands(self):

        commands = {
            "MISSION_START": {
                "mission_id": "mission-1",
            },
            "MISSION_ACTION": {
                "mission_id": "mission-1",
                "action": "FORWARD",
                "simulated_perception_valid": True,
            },
            "MISSION_VERIFY": {
                "mission_id": "mission-1",
                "action_command_id": "action-1",
                "simulated_stop_verified": True,
            },
            "MISSION_COMPLETE": {
                "mission_id": "mission-1",
                "simulated_goal_verified": True,
            },
            "STATUS": {},
            "HEARTBEAT": {},
            "STOP": {},
        }

        for command, payload in commands.items():

            with self.subTest(command=command):

                request, raw = self.codec.prepare_request(
                    command,
                    payload,
                )

                self.assertEqual(
                    request["payload"],
                    payload,
                )

                self.assertLessEqual(len(raw), 4096)

    def test_original_codec_preserved(self):

        codec = KRCPMessageCodec()

        self.assertEqual(
            codec.ALLOWED_COMMANDS,
            frozenset({"PING", "STATUS"}),
        )

    def test_physical_commands_blocked(self):

        for command in ("ARM", "MOVE", "DISARM", "RESET"):

            with self.subTest(command=command), self.assertRaises(RuntimeError):

                self.codec.prepare_request(command)

    def test_remote_operator_authorization_blocked(self):

        with self.assertRaises(RuntimeError):

            self.codec.prepare_request(
                "MISSION_START",
                {
                    "mission_id": "mission-1",
                    "operator_confirmed": True,
                },
            )

    def test_invalid_action(self):

        with self.assertRaises(RuntimeError):

            self.codec.prepare_request(
                "MISSION_ACTION",
                {
                    "mission_id": "mission-1",
                    "action": "INVALID",
                    "simulated_perception_valid": True,
                },
            )

    def test_invalid_boolean(self):

        with self.assertRaises(RuntimeError):

            self.codec.prepare_request(
                "MISSION_COMPLETE",
                {
                    "mission_id": "mission-1",
                    "simulated_goal_verified": 1,
                },
            )

    def test_invalid_mission_identifier(self):

        with self.assertRaises(RuntimeError):

            self.codec.prepare_request(
                "MISSION_START",
                {"mission_id": ""},
            )

    def test_invalid_command_identifier(self):

        with self.assertRaises(RuntimeError):

            self.codec.prepare_request(
                "PING",
                command_id="x" * 129,
            )

    def test_valid_ping_response(self):

        request, _ = self.codec.prepare_request("PING")

        response = self.response(request)

        result = self.codec.validate_response(
            self.encode(response),
            request,
        )

        self.assertEqual(result, response)

    def test_response_id_mismatch(self):

        request, _ = self.codec.prepare_request("PING")

        response = self.response(request)
        response["command_id"] = "wrong-id"

        with self.assertRaises(RuntimeError):

            self.codec.validate_response(
                self.encode(response),
                request,
            )

    def test_error_response_rejected(self):

        request, _ = self.codec.prepare_request("PING")

        response = self.response(request)
        response["status"] = "ERROR"

        with self.assertRaises(RuntimeError):

            self.codec.validate_response(
                self.encode(response),
                request,
            )

    def test_unsafe_response_rejected(self):

        request, _ = self.codec.prepare_request("PING")

        for field in (
            "physical_motion_enabled",
            "navigation_authorized",
        ):

            with self.subTest(field=field):

                response = self.response(request)
                response["payload"][field] = True

                with self.assertRaises(RuntimeError):

                    self.codec.validate_response(
                        self.encode(response),
                        request,
                    )

    def test_missing_simulation_confirmation(self):

        request, _ = self.codec.prepare_request("PING")

        response = self.response(request)

        del response["payload"]["simulated"]

        with self.assertRaises(RuntimeError):

            self.codec.validate_response(
                self.encode(response),
                request,
            )

    def test_invalid_framing(self):

        request, _ = self.codec.prepare_request("PING")

        for raw in (
            b"",
            b"{}",
            b"x" * 4097,
            b"{}\n{}\n",
        ):

            with self.subTest(raw=raw[:20]), self.assertRaises(RuntimeError):

                self.codec.validate_response(
                    raw,
                    request,
                )

    def test_duplicate_json_keys(self):

        request, _ = self.codec.prepare_request("PING")

        raw = b'{"command_id":"a","command_id":"b"}\n'

        with self.assertRaises(RuntimeError):

            self.codec.validate_response(raw, request)

    def test_valid_action_response(self):

        request, _ = self.codec.prepare_request(
            "MISSION_ACTION",
            {
                "mission_id": "mission-1",
                "action": "FORWARD",
                "simulated_perception_valid": True,
            },
        )

        response = self.response(request)

        response["payload"] = {
            "accepted": True,
            "reason": "SIMULATED_ACTION_ACCEPTED",
            "simulated": True,
            "physical_commands_sent": 0,
            "physical_motion_enabled": False,
            "navigation_authorized": False,
        }

        self.assertEqual(
            self.codec.validate_response(
                self.encode(response),
                request,
            ),
            response,
        )

    def test_physical_command_count_rejected(self):

        request, _ = self.codec.prepare_request("STATUS")

        response = self.response(request)

        response["payload"]["physical_commands_sent"] = 1

        with self.assertRaises(RuntimeError):

            self.codec.validate_response(
                self.encode(response),
                request,
            )


if __name__ == "__main__":
    unittest.main()

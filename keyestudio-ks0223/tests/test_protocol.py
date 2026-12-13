"""V404.7 - KRCP protocol unit tests."""

import json
import unittest
from unittest.mock import MagicMock

from src.communication.protocol import KRCPProtocol


class ProtocolTests(unittest.TestCase):
    def setUp(self):
        self.executor = MagicMock()

        self.executor.heartbeat.return_value = True
        self.executor.arm.return_value = True
        self.executor.disarm.return_value = True
        self.executor.move.return_value = True
        self.executor.stop.return_value = True
        self.executor.reset.return_value = True

        self.executor.status.return_value = {
            "state": "DISARMED",
            "executor_ready": True,
            "supervision_valid": True,
        }

        self.protocol = KRCPProtocol(self.executor)

    def request(self, command="PING", **overrides):
        message = {
            "protocol_version": 1,
            "command_id": "test-001",
            "robot_id": "keyestudio",
            "command": command,
        }

        message.update(overrides)

        return self.protocol.process_message(json.dumps(message).encode("utf-8"))

    def movement(self, **overrides):
        payload = {
            "left": 30,
            "right": 30,
            "duration_ms": 200,
        }

        payload.update(overrides)

        return self.request(
            "MOVE",
            payload=payload,
        )

    def assert_ack(self, response):
        self.assertEqual(
            response["status"],
            "ACK",
        )

    def assert_error(self, response):
        self.assertEqual(
            response["status"],
            "ERROR",
        )

    # ==================================================
    # DIAGNOSTIC COMMANDS
    # ==================================================

    def test_ping(self):
        response = self.request()

        self.assert_ack(response)

        self.assertEqual(
            response["payload"]["response"],
            "PONG",
        )

    def test_status(self):
        response = self.request("STATUS")

        self.assert_ack(response)

        self.assertEqual(
            response["payload"]["state"],
            "DISARMED",
        )

        self.executor.status.assert_called_once()

    def test_heartbeat(self):
        response = self.request("HEARTBEAT")

        self.assert_ack(response)

        self.executor.heartbeat.assert_called_once()

    # ==================================================
    # OPERATIONAL COMMANDS
    # ==================================================

    def test_arm(self):
        self.assert_ack(self.request("ARM"))

        self.executor.arm.assert_called_once()

    def test_disarm(self):
        self.assert_ack(self.request("DISARM"))

        self.executor.disarm.assert_called_once()

    def test_move(self):
        self.assert_ack(self.movement())

        self.executor.move.assert_called_once_with(30, 30, 200)

    def test_differential_move(self):
        self.assert_ack(self.movement(left=-30, right=30))

        self.executor.move.assert_called_once_with(-30, 30, 200)

    def test_stop(self):
        self.assert_ack(self.request("STOP"))

        self.executor.stop.assert_called_once()

    def test_reset(self):
        self.assert_ack(self.request("RESET"))

        self.executor.reset.assert_called_once()

    def test_executor_rejection(self):
        self.executor.move.return_value = False

        response = self.movement()

        self.assert_error(response)

        self.assertEqual(
            response["payload"]["code"],
            "COMMAND_REJECTED",
        )

    def test_heartbeat_rejection(self):
        self.executor.heartbeat.return_value = False

        self.assert_error(self.request("HEARTBEAT"))

    # ==================================================
    # MESSAGE VALIDATION
    # ==================================================

    def test_invalid_json(self):
        self.assert_error(self.protocol.process_message(b'{"command":'))

    def test_invalid_utf8(self):
        self.assert_error(self.protocol.process_message(b"\xff\xfe"))

    def test_empty_message(self):
        self.assert_error(self.protocol.process_message(b""))

    def test_oversized_message(self):
        self.assert_error(self.protocol.process_message(b"x" * 4097))

    def test_non_object_message(self):
        for raw in (
            b"[]",
            b"null",
            b"42",
            b'"PING"',
        ):
            with self.subTest(raw=raw):
                self.assert_error(self.protocol.process_message(raw))

    def test_invalid_protocol_version(self):
        for version in (0, 2, True, 1.0, "1"):
            with self.subTest(version=version):
                self.assert_error(self.request(protocol_version=version))

    def test_invalid_robot_id(self):
        self.assert_error(self.request(robot_id="thymio"))

    def test_invalid_command_id(self):
        for value in (
            None,
            "",
            " ",
            123,
            "x" * 129,
        ):
            with self.subTest(value=value):
                self.assert_error(self.request(command_id=value))

    def test_unknown_command(self):
        self.assert_error(self.request("UNKNOWN"))

    def test_invalid_command_type(self):
        self.assert_error(self.request(command=["MOVE"]))

    def test_invalid_payload_type(self):
        self.assert_error(self.request("MOVE", payload=[]))

        self.executor.move.assert_not_called()

    def test_duplicate_json_keys(self):
        raw = b'{"command":"PING","command":"MOVE"}'

        self.assert_error(self.protocol.process_message(raw))

        self.executor.move.assert_not_called()

    # ==================================================
    # MOVEMENT VALIDATION
    # ==================================================

    def test_invalid_left_speed(self):
        for value in (
            31,
            -31,
            True,
            "30",
            float("nan"),
            float("inf"),
        ):
            with self.subTest(value=value):
                self.assert_error(self.movement(left=value))

        self.executor.move.assert_not_called()

    def test_invalid_right_speed(self):
        self.assert_error(self.movement(right=31))

        self.executor.move.assert_not_called()

    def test_invalid_duration(self):
        for value in (
            0,
            -1,
            201,
            True,
            20.5,
            "200",
        ):
            with self.subTest(value=value):
                self.assert_error(self.movement(duration_ms=value))

        self.executor.move.assert_not_called()

    def test_missing_movement_parameter(self):
        self.assert_error(
            self.request(
                "MOVE",
                payload={
                    "left": 30,
                    "right": 30,
                },
            )
        )

        self.executor.move.assert_not_called()

    def test_unknown_movement_parameter(self):
        self.assert_error(self.movement(extra=True))

        self.executor.move.assert_not_called()

    def test_unexpected_payload(self):
        self.assert_error(
            self.request(
                "ARM",
                payload={"force": True},
            )
        )

        self.executor.arm.assert_not_called()

    # ==================================================
    # RESPONSE AND FAILURE HANDLING
    # ==================================================

    def test_response_envelope(self):
        response = self.request()

        self.assertEqual(response["protocol_version"], 1)

        self.assertEqual(response["robot_id"], "keyestudio")

        self.assertEqual(response["command_id"], "test-001")

    def test_ndjson_encoding(self):
        response = self.request()

        encoded = self.protocol.encode_response(response)

        self.assertTrue(encoded.endswith(b"\n"))

        self.assertEqual(
            json.loads(encoded),
            response,
        )

    def test_executor_exception_disconnects(self):
        self.executor.move.side_effect = RuntimeError("Simulated failure")

        response = self.movement()

        self.assert_error(response)

        self.executor.disconnect.assert_called_once()

        self.assertEqual(
            response["payload"]["code"],
            "INTERNAL_ERROR",
        )

    def test_disconnect_failure_reported(self):
        self.executor.move.side_effect = RuntimeError("Simulated failure")

        self.executor.disconnect.side_effect = RuntimeError("Disconnect failure")

        response = self.movement()

        self.assert_error(response)

        self.assertEqual(
            response["payload"]["code"],
            "STOP_UNCONFIRMED",
        )


if __name__ == "__main__":
    unittest.main()

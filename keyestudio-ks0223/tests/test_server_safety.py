"""V404.10.1 - TCP command safety regression tests."""

import json
import unittest
from unittest.mock import MagicMock

from src.communication.protocol import KRCPProtocol
from src.communication.server import KRCPServer


class ServerSafetyTests(unittest.TestCase):
    def setUp(self):
        self.executor = MagicMock()
        self.executor.move.return_value = True
        self.executor.stop.return_value = True

        self.protocol = KRCPProtocol(self.executor)

        self.server = KRCPServer(self.protocol)

    def frame(self, command, command_id):
        request = {
            "protocol_version": 1,
            "robot_id": "keyestudio",
            "command_id": command_id,
            "command": command,
            "payload": {},
        }

        if command == "MOVE":
            request["payload"] = {
                "left": 30,
                "right": 30,
                "duration_ms": 200,
            }

        return (json.dumps(request) + "\n").encode()

    def test_duplicate_stop_is_processed(self):
        history = set()

        frame = self.frame("STOP", "stop-001")

        first = self.server._process_frame(frame, history)

        second = self.server._process_frame(frame, history)

        self.assertEqual(first["status"], "ACK")
        self.assertEqual(second["status"], "ACK")

        self.assertEqual(self.executor.stop.call_count, 2)

    def test_move_replay_across_sessions(self):
        first_history = set()
        second_history = set()

        frame = self.frame("MOVE", "move-001")

        first = self.server._process_frame(frame, first_history)

        second = self.server._process_frame(frame, second_history)

        self.assertEqual(first["status"], "ACK")
        self.assertEqual(second["status"], "ERROR")

        self.assertEqual(
            second["payload"]["code"],
            "DUPLICATE_COMMAND",
        )

        self.executor.move.assert_called_once()

    def test_stop_allowed_when_history_full(self):
        self.server.MAX_SESSION_COMMANDS = 1

        history = {"previous-command"}

        response = self.server._process_frame(
            self.frame("STOP", "stop-002"),
            history,
        )

        self.assertEqual(response["status"], "ACK")
        self.executor.stop.assert_called_once()


if __name__ == "__main__":
    unittest.main()

"""Tests for the experimental single-pulse policy."""

import json
import unittest
import uuid

from src.communication.arena_protocol import ArenaProtocol


class FakeExecutor:

    def __init__(self):

        self.moves = []
        self.arm_calls = 0
        self.stop_calls = 0
        self.reset_calls = 0
        self.disconnect_calls = 0

        self.reject_move = False
        self.reject_arm = False

    def status(self):
        return {"state": "SIMULATED"}

    def heartbeat(self):
        return True

    def arm(self):
        self.arm_calls += 1
        return not self.reject_arm

    def move(self, left, right, duration_ms):

        self.moves.append(
            (left, right, duration_ms)
        )

        return not self.reject_move

    def stop(self):
        self.stop_calls += 1
        return True

    def disarm(self):
        return True

    def reset(self):
        self.reset_calls += 1
        return True

    def disconnect(self):
        self.disconnect_calls += 1


class ArenaProtocolTests(unittest.TestCase):

    def setUp(self):

        self.executor = FakeExecutor()

        self.protocol = ArenaProtocol(
            self.executor,
            action="FORWARD",
        )

    def send(self, command, payload=None):

        message = {
            "protocol_version": 1,
            "robot_id": "keyestudio",
            "command_id": uuid.uuid4().hex,
            "command": command,
            "payload": payload or {},
        }

        return self.protocol.process_message(
            json.dumps(message).encode()
        )

    def forward(self):

        return self.send(
            "MOVE",
            {
                "left": 30,
                "right": 30,
                "duration_ms": 100,
            },
        )

    def test_01_status_available(self):

        self.assertEqual(
            self.send("STATUS")["status"], "ACK"
        )

    def test_02_move_before_arm_rejected(self):

        self.assertEqual(
            self.forward()["status"], "ERROR"
        )

        self.assertEqual(len(self.executor.moves), 0)

    def test_03_single_arm(self):

        self.assertEqual(
            self.send("ARM")["status"], "ACK"
        )

        self.assertEqual(
            self.send("ARM")["status"], "ERROR"
        )

        self.assertEqual(self.executor.arm_calls, 1)

    def test_04_single_move(self):

        self.send("ARM")

        self.assertEqual(
            self.forward()["status"], "ACK"
        )

        self.assertEqual(
            self.forward()["status"], "ERROR"
        )

        self.assertEqual(len(self.executor.moves), 1)

    def test_05_wrong_action(self):

        self.send("ARM")

        result = self.send(
            "MOVE",
            {
                "left": -30,
                "right": 30,
                "duration_ms": 100,
            },
        )

        self.assertEqual(result["status"], "ERROR")
        self.assertEqual(len(self.executor.moves), 0)

    def test_06_duration_limit(self):

        self.send("ARM")

        result = self.send(
            "MOVE",
            {
                "left": 30,
                "right": 30,
                "duration_ms": 101,
            },
        )

        self.assertEqual(result["status"], "ERROR")
        self.assertEqual(len(self.executor.moves), 0)

    def test_07_duty_limit(self):

        self.send("ARM")

        result = self.send(
            "MOVE",
            {
                "left": 31,
                "right": 30,
                "duration_ms": 100,
            },
        )

        self.assertEqual(result["status"], "ERROR")
        self.assertEqual(len(self.executor.moves), 0)

    def test_08_reset_forbidden(self):

        self.assertEqual(
            self.send("RESET")["status"], "ERROR"
        )

        self.assertEqual(self.executor.reset_calls, 0)

    def test_09_stop_remains_available(self):

        self.send("ARM")
        self.forward()

        self.assertEqual(
            self.send("STOP")["status"], "ACK"
        )

        self.assertEqual(
            self.send("STOP")["status"], "ACK"
        )

        self.assertEqual(self.executor.stop_calls, 2)

    def test_10_no_move_after_stop(self):

        self.send("ARM")
        self.send("STOP")

        self.assertEqual(
            self.forward()["status"], "ERROR"
        )

    def test_11_no_rearm_after_disarm(self):

        self.send("ARM")
        self.send("DISARM")

        self.assertEqual(
            self.send("ARM")["status"], "ERROR"
        )

    def test_12_rejected_move_consumed(self):

        self.send("ARM")

        self.executor.reject_move = True

        self.assertEqual(
            self.forward()["status"], "ERROR"
        )

        self.executor.reject_move = False

        self.assertEqual(
            self.forward()["status"], "ERROR"
        )

        self.assertEqual(len(self.executor.moves), 1)

    def test_13_rejected_arm_consumed(self):

        self.executor.reject_arm = True

        self.assertEqual(
            self.send("ARM")["status"], "ERROR"
        )

        self.executor.reject_arm = False

        self.assertEqual(
            self.send("ARM")["status"], "ERROR"
        )

    def test_14_disconnect_invalidates_session(self):

        self.send("ARM")

        self.protocol.invalidate_session()

        self.assertEqual(
            self.forward()["status"], "ERROR"
        )

        self.assertEqual(
            self.executor.disconnect_calls, 1
        )

    def test_15_boolean_motor_value(self):

        self.send("ARM")

        result = self.send(
            "MOVE",
            {
                "left": True,
                "right": 30,
                "duration_ms": 100,
            },
        )

        self.assertEqual(result["status"], "ERROR")
        self.assertEqual(len(self.executor.moves), 0)


    def test_16_invalid_move_revokes_authorization(self):

        self.send("ARM")

        response = self.send(
            "MOVE",
            {
                "left": 30,
                "right": 30,
                "duration_ms": 101,
            },
        )

        self.assertEqual(response["status"], "ERROR")
        self.assertTrue(self.protocol.terminal)

        self.assertEqual(
            self.forward()["status"], "ERROR"
        )

        self.assertEqual(len(self.executor.moves), 0)

    def test_17_malformed_json_revokes_authorization(self):

        self.send("ARM")

        response = self.protocol.process_message(
            b"{invalid json"
        )

        self.assertEqual(response["status"], "ERROR")
        self.assertTrue(self.protocol.terminal)

        self.assertEqual(
            self.forward()["status"], "ERROR"
        )

        self.assertEqual(len(self.executor.moves), 0)


if __name__ == "__main__":

    unittest.main(verbosity=2)

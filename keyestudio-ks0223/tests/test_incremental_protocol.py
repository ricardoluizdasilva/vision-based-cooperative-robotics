"""V411.2 - Incremental protocol integration tests."""

import json
import unittest

from src.communication.incremental_protocol import (
    IncrementalProtocol,
    IncrementalSimulatedExecutor,
)


class IncrementalProtocolTests(unittest.TestCase):

    def setUp(self):

        self.now = 1.0
        self.sequence = 0

        self.executor = IncrementalSimulatedExecutor(
            clock=lambda: self.now
        )

        self.protocol = IncrementalProtocol(
            self.executor,
            max_pulses=10,
        )

    def request(
        self,
        command,
        payload=None,
        command_id=None,
    ):

        self.sequence += 1

        data = {
            "protocol_version": 1,
            "robot_id": "keyestudio",
            "command_id": (
                command_id or f"cmd-{self.sequence}"
            ),
            "command": command,
            "payload": (
                {} if payload is None else payload
            ),
        }

        return self.protocol.process_message(
            json.dumps(data).encode()
        )

    def ack(self, command, payload=None):

        response = self.request(command, payload)

        self.assertEqual(
            response["status"],
            "ACK",
            response,
        )

        return response["payload"]

    def arm(self):

        self.ack("HEARTBEAT")
        self.ack("ARM")

    def move(self, left=30, right=30):

        return self.request(
            "MOVE",
            {
                "left": left,
                "right": right,
                "duration_ms": 100,
            },
        )

    def complete_pulse(self):

        self.now += 0.11

        state = self.ack("STATUS")

        self.assertEqual(
            state["state"],
            "READY",
        )

        self.assertIsNone(
            state["incremental_policy"][
                "pending_command"
            ]
        )

        self.ack("HEARTBEAT")

        return state

    def test_01_initial_status(self):

        status = self.ack("STATUS")

        self.assertEqual(
            status["state"],
            "DISARMED",
        )

    def test_02_arm(self):

        self.arm()

        self.assertTrue(
            self.protocol.policy.armed
        )

    def test_03_move_before_arm(self):

        self.assertEqual(
            self.move()["status"],
            "ERROR",
        )

    def test_04_ten_sequential_pulses(self):

        self.arm()

        for _ in range(10):

            self.assertEqual(
                self.move()["status"],
                "ACK",
            )

            state = self.complete_pulse()

        self.assertEqual(
            state["incremental_policy"][
                "completed_commands"
            ],
            10,
        )

        self.assertEqual(
            len(self.executor.moves),
            10,
        )

    def test_05_mixed_actions(self):

        self.arm()

        for left, right in (
            (30, 30),
            (-30, 30),
            (30, -30),
        ):

            self.assertEqual(
                self.move(left, right)["status"],
                "ACK",
            )

            self.complete_pulse()

        self.assertEqual(
            len(self.executor.moves),
            3,
        )

    def test_06_concurrent_move(self):

        self.arm()
        self.move()

        self.assertEqual(
            self.move()["status"],
            "ERROR",
        )

        self.assertEqual(
            self.executor.state,
            "FAULT",
        )

    def test_07_status_during_movement(self):

        self.arm()
        self.move()

        state = self.ack("STATUS")

        self.assertEqual(
            state["state"],
            "MOVING",
        )

        self.assertIsNotNone(
            state["incremental_policy"][
                "pending_command"
            ]
        )

    def test_08_missing_stop_confirmation(self):

        self.arm()
        self.move()

        self.now += 0.11

        # No STATUS confirmation of the previous pulse.

        self.assertEqual(
            self.move()["status"],
            "ERROR",
        )

    def test_09_watchdog_timeout(self):

        self.arm()
        self.move()

        self.now += 0.6

        state = self.ack("STATUS")

        self.assertEqual(
            state["state"],
            "FAULT",
        )

        self.assertTrue(
            self.protocol.policy.terminal
        )

    def test_10_invalid_pwm(self):

        self.arm()

        self.assertEqual(
            self.move(31, 31)["status"],
            "ERROR",
        )

    def test_11_invalid_duration(self):

        self.arm()

        response = self.request(
            "MOVE",
            {
                "left": 30,
                "right": 30,
                "duration_ms": 101,
            },
        )

        self.assertEqual(
            response["status"],
            "ERROR",
        )

    def test_12_duplicate_command(self):

        self.request(
            "PING",
            command_id="duplicate",
        )

        response = self.request(
            "PING",
            command_id="duplicate",
        )

        self.assertEqual(
            response["status"],
            "ERROR",
        )

    def test_13_reset_forbidden(self):

        self.arm()

        self.assertEqual(
            self.request("RESET")["status"],
            "ERROR",
        )

    def test_14_stop_terminal(self):

        self.arm()
        self.move()

        self.ack("STOP")

        self.assertTrue(
            self.protocol.policy.terminal
        )

        self.assertEqual(
            self.executor.state,
            "DISARMED",
        )

        self.assertEqual(
            self.move()["status"],
            "ERROR",
        )

    def test_15_disconnect(self):

        self.arm()
        self.move()

        self.protocol.invalidate_session()

        self.assertEqual(
            self.executor.state,
            "FAULT",
        )

        self.assertTrue(
            self.protocol.policy.terminal
        )

    def test_16_physical_executor_rejected(self):

        with self.assertRaises(TypeError):

            IncrementalProtocol(object())

    def test_17_pulse_limit(self):

        self.arm()

        for _ in range(10):

            self.move()
            self.complete_pulse()

        self.assertEqual(
            self.move()["status"],
            "ERROR",
        )

        self.assertEqual(
            len(self.executor.moves),
            10,
        )

    def test_18_arm_without_heartbeat(self):

        self.assertEqual(
            self.request("ARM")["status"],
            "ERROR",
        )


if __name__ == "__main__":
    unittest.main()

"""V411.4 - Incremental guarded simulation tests."""

import json
import time
import unittest
import uuid

import test_safety_executor as safety_fixture

from src.communication.incremental_safety_protocol import (
    GuardedSimulationAdapter,
    GuardedSimulationProtocol,
)


class IncrementalSafetyTestsFixture(safety_fixture.SafetyExecutorTestsFixture):
    def setUp(self):

        super().setUp()

        self.enable()

        self.adapter = GuardedSimulationAdapter(
            self.executor
        )

        self.protocol = GuardedSimulationProtocol(
            self.adapter,
            max_pulses=10,
        )

    def request(self, command, payload=None):

        data = {
            "protocol_version": 1,
            "robot_id": "keyestudio",
            "command_id": uuid.uuid4().hex,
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

    def arm_protocol(self):

        self.ack("HEARTBEAT")
        self.ack("ARM")

    def send_move(self, left=30, right=30):

        return self.request(
            "MOVE",
            {
                "left": left,
                "right": right,
                "duration_ms": 100,
            },
        )

    def wait_confirmed(self, expected):

        deadline = time.monotonic() + 0.4

        while time.monotonic() < deadline:

            state = self.ack("STATUS")

            policy = state["incremental_policy"]

            if (
                state["state"] == "READY"
                and state["stopped"] is True
                and state["stop_pending"] is False
                and policy["pending_command"] is None
                and policy["completed_commands"] == expected
            ):

                return state

            self.ack("HEARTBEAT")

            time.sleep(0.005)

        self.fail("STOP_CONFIRMATION_TIMEOUT")


class IncrementalSafetyTests(IncrementalSafetyTestsFixture, unittest.TestCase):
    def test_incremental_01_initial_state(self):

        state = self.ack("STATUS")

        self.assertEqual(
            state["state"],
            "DISARMED",
        )

        self.assertTrue(state["healthy"])
        self.assertTrue(state["simulated"])

        self.assertFalse(
            state["physical_motion_enabled"]
        )

    def test_incremental_02_ten_pulses(self):

        self.arm_protocol()

        commands = (
            (30, 30),
            (-30, 30),
            (30, -30),
        )

        for index in range(10):

            self.ack("HEARTBEAT")

            left, right = commands[index % 3]

            self.assertEqual(
                self.send_move(left, right)["status"],
                "ACK",
            )

            final = self.wait_confirmed(index + 1)

        self.assertEqual(
            final["incremental_policy"][
                "completed_commands"
            ],
            10,
        )

        self.assertEqual(
            self.motor.move.call_count,
            10,
        )

        self.ack("STOP")

        self.assertTrue(
            self.protocol.policy.terminal
        )

    def test_incremental_03_concurrent_move(self):

        self.arm_protocol()

        self.assertEqual(
            self.send_move()["status"],
            "ACK",
        )

        self.assertEqual(
            self.send_move()["status"],
            "ERROR",
        )

        self.assertTrue(
            self.protocol.policy.terminal
        )

        self.wait_stopped()

    def test_incremental_04_power_fault(self):

        self.arm_protocol()

        self.send_move()

        self.assertTrue(
            self.started.wait(0.3)
        )

        self.flags = 0x50000

        self.assertTrue(
            self.cancelled.wait(0.15)
        )

        state = self.wait_stopped()

        self.assertEqual(
            state["state"],
            "FAULT",
        )

        self.assertEqual(
            self.send_move()["status"],
            "ERROR",
        )

    def test_incremental_05_disconnect(self):

        self.arm_protocol()

        self.send_move()

        self.assertTrue(
            self.started.wait(0.3)
        )

        self.protocol.invalidate_session()

        self.assertTrue(
            self.cancelled.wait(0.15)
        )

        self.wait_stopped()

        self.assertTrue(
            self.protocol.policy.terminal
        )

        self.assertEqual(
            self.send_move()["status"],
            "ERROR",
        )

    def test_incremental_06_reset_forbidden(self):

        self.arm_protocol()

        response = self.request("RESET")

        self.assertEqual(
            response["status"],
            "ERROR",
        )

        self.assertTrue(
            self.protocol.policy.terminal
        )

    def test_incremental_07_secondary_loss(self):

        self.arm_protocol()

        self.send_move()

        self.assertTrue(
            self.started.wait(0.3)
        )

        self.secondary.stop()

        self.assertTrue(
            self.cancelled.wait(0.15)
        )

        state = self.wait_stopped()

        self.assertEqual(
            state["state"],
            "FAULT",
        )

        self.assertEqual(
            self.send_move()["status"],
            "ERROR",
        )

    def test_incremental_08_stop_after_fault(self):

        self.arm_protocol()

        self.executor.power_fault(
            "TEST_PERMANENT_FAULT"
        )

        self.wait_stopped()

        self.ack("STOP")

        self.assertTrue(
            self.protocol.policy.terminal
        )

        self.assertEqual(
            self.executor.status()["state"],
            "FAULT",
        )



def load_tests(loader, standard_tests, pattern):
    """Discover only the eight incremental tests here.

    Original SafetyExecutor tests remain discoverable
    in test_safety_executor.py.
    """

    names = [
        name
        for name in loader.getTestCaseNames(
            IncrementalSafetyTests
        )
        if name.startswith("test_incremental_")
    ]

    assert len(names) == 8

    return unittest.TestSuite(
        IncrementalSafetyTests(name)
        for name in names
    )


if __name__ == "__main__":

    names = [
        name for name in dir(IncrementalSafetyTests)
        if name.startswith("test_incremental_")
    ]

    suite = unittest.TestSuite(
        IncrementalSafetyTests(name)
        for name in names
    )

    result = unittest.TextTestRunner(
        verbosity=2
    ).run(suite)

    raise SystemExit(
        0 if result.wasSuccessful() else 1
    )

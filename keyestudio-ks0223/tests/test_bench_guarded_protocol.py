"""V411.9.3 - Guarded bench integration tests.

Mock motor backend only.
"""

import json
import unittest
import uuid

import test_incremental_safety_protocol as fixture

from src.communication.bench_guarded_protocol import (
    GuardedBenchProtocol,
)


class GuardedBenchTestsFixture(fixture.IncrementalSafetyTestsFixture):
    def setUp(self):

        super().setUp()

        self.protocol = GuardedBenchProtocol(
            self.adapter
        )

    def request(self, command, payload=None, cid=None):

        request = {
            "protocol_version": 1,
            "robot_id": "keyestudio",
            "command_id": cid or uuid.uuid4().hex,
            "command": command,
            "payload": payload or {},
        }

        return self.protocol.process_message(
            json.dumps(request).encode()
        )

    def authorize(self, cid, action):

        return self.protocol.authorize_local(
            cid,
            action,
            operator_confirmed=True,
        )

    def move(self, cid, left=30, right=30):

        return self.request(
            "MOVE",
            {
                "left": left,
                "right": right,
                "duration_ms": 100,
            },
            cid=cid,
        )


class GuardedBenchTests(GuardedBenchTestsFixture, unittest.TestCase):
    def test_bench_01_three_authorized_pulses(self):

        self.arm_protocol()

        actions = (
            ("FORWARD", 30, 30),
            ("TURN_LEFT", -30, 30),
            ("TURN_RIGHT", 30, -30),
        )

        for index, (action, left, right) in enumerate(
            actions, start=1
        ):

            cid = f"bench-{index}"

            self.ack("HEARTBEAT")

            self.assertTrue(
                self.authorize(cid, action)[0]
            )

            self.assertEqual(
                self.move(cid, left, right)["status"],
                "ACK",
            )

            self.wait_confirmed(index)

            self.assertTrue(
                self.protocol.confirm_local_stop(
                    cid,
                    operator_stopped=True,
                )[0]
            )

        self.assertEqual(
            self.motor.move.call_count,
            3,
        )

        self.assertEqual(
            self.protocol.authorization.index,
            3,
        )

        self.assertTrue(
            self.protocol.authorization.terminal
        )

        self.ack("STOP")

    def test_bench_02_no_authorization(self):

        self.arm_protocol()

        self.assertEqual(
            self.move("bench-1")["status"],
            "ERROR",
        )

        self.motor.move.assert_not_called()

    def test_bench_03_stop_revokes_authorization(self):

        self.arm_protocol()

        self.assertTrue(
            self.authorize("bench-1", "FORWARD")[0]
        )

        self.ack("STOP")

        self.assertEqual(
            self.move("bench-1")["status"],
            "ERROR",
        )

        self.motor.move.assert_not_called()

    def test_bench_04_disconnect_revokes_authorization(self):

        self.arm_protocol()

        self.assertTrue(
            self.authorize("bench-1", "FORWARD")[0]
        )

        self.protocol.invalidate_session()

        self.assertEqual(
            self.move("bench-1")["status"],
            "ERROR",
        )

        self.motor.move.assert_not_called()

    def test_bench_05_power_fault_during_move(self):

        self.arm_protocol()

        self.authorize("bench-1", "FORWARD")

        self.assertEqual(
            self.move("bench-1")["status"],
            "ACK",
        )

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

        self.assertFalse(
            self.protocol.confirm_local_stop(
                "bench-1",
                operator_stopped=True,
            )[0]
        )

    def test_bench_06_operator_confirmation_required(self):

        self.arm_protocol()

        self.authorize("bench-1", "FORWARD")
        self.move("bench-1")

        self.wait_confirmed(1)

        self.assertFalse(
            self.protocol.confirm_local_stop(
                "bench-1",
                operator_stopped=False,
            )[0]
        )

        self.assertTrue(
            self.protocol.authorization.terminal
        )

    def test_bench_07_stop_after_fault(self):

        self.arm_protocol()

        self.executor.power_fault(
            "TEST_PERMANENT_FAULT"
        )

        self.wait_stopped()

        self.ack("STOP")

        self.assertTrue(
            self.protocol.authorization.terminal
        )

        self.assertEqual(
            self.executor.status()["state"],
            "FAULT",
        )

    def test_bench_08_second_pulse_without_confirmation(self):

        self.arm_protocol()

        self.authorize("bench-1", "FORWARD")
        self.move("bench-1")

        self.wait_confirmed(1)

        # Software stop alone is insufficient.
        # Local operator confirmation is still missing.

        self.assertFalse(
            self.authorize(
                "bench-2",
                "TURN_LEFT",
            )[0]
        )

        self.assertEqual(
            self.motor.move.call_count,
            1,
        )


def load_tests(loader, standard_tests, pattern):

    names = [
        name for name in loader.getTestCaseNames(
            GuardedBenchTests
        )
        if name.startswith("test_bench_")
    ]

    assert len(names) == 8

    return unittest.TestSuite(
        GuardedBenchTests(name)
        for name in names
    )


if __name__ == "__main__":

    unittest.main()

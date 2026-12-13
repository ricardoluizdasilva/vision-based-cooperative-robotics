"""V413.7 - KRCP lifecycle integration tests.

Mock motor backend only.
"""

import json
import time
import unittest
import uuid

import test_bench_lifecycle_guarded as fixture

from src.communication.bench_lifecycle_protocol import (
    BenchLifecycleProtocol,
)
from src.communication.physical_bench_policy import (
    BenchState,
)


class LifecycleProtocolTestsFixture(fixture.GuardedLifecycleTestsFixture):
    def setUp(self):

        super().setUp()

        self.protocol = BenchLifecycleProtocol(
            self.manager
        )

    def request(
        self,
        command,
        payload=None,
        cid=None,
    ):

        data = {
            "protocol_version": 1,
            "robot_id": "keyestudio",
            "command_id": cid or uuid.uuid4().hex,
            "command": command,
            "payload": payload or {},
        }

        return self.protocol.process_message(
            json.dumps(data).encode()
        )

    def remote_move(
        self,
        cid="bench-1",
        left=30,
        right=30,
    ):

        return self.request(
            "MOVE",
            {
                "left": left,
                "right": right,
                "duration_ms": 100,
            },
            cid=cid,
        )

    def wait_remote_stop(self):

        deadline = time.monotonic() + 0.4

        while time.monotonic() < deadline:

            response = self.request("HEARTBEAT")

            self.assertEqual(
                response["status"],
                "ACK",
                response,
            )

            state = self.request("STATUS")["payload"]

            if (
                state["policy"]["state"]
                == "VERIFY_PENDING"
            ):

                self.assertEqual(
                    state["executor"]["state"],
                    "DISARMED",
                )

                return

            time.sleep(0.005)

        self.fail("STOP_CONFIRMATION_TIMEOUT")

    def _scenario_protocol_01_complete_sequence(self):

        actions = (
            ("FORWARD", 30, 30),
            ("TURN_LEFT", -30, 30),
            ("TURN_RIGHT", 30, -30),
        )

        for index, (action, left, right) in enumerate(
            actions, 1
        ):

            cid = f"bench-{index}"

            self.assertTrue(
                self.protocol.authorize_local(
                    cid,
                    action,
                    operator_confirmed=True,
                )[0]
            )

            self.assertEqual(
                self.remote_move(
                    cid, left, right
                )["status"],
                "ACK",
            )

            self.wait_remote_stop()

            self.assertTrue(
                self.protocol.verify_local_stop(
                    cid,
                    operator_stopped=True,
                )[0]
            )

        self.assertEqual(
            self.manager.policy.state,
            BenchState.COMPLETED,
        )

        self.assertEqual(
            self.motor.move.call_count,
            3,
        )

    def _scenario_protocol_02_remote_arm_forbidden(self):

        self.assertEqual(
            self.request("ARM")["status"],
            "ERROR",
        )

        self.motor.move.assert_not_called()

    def _scenario_protocol_05_unauthorized_move(self):

        self.assertEqual(
            self.remote_move()["status"],
            "ERROR",
        )

        self.motor.move.assert_not_called()

    def _scenario_protocol_06_duplicate_move(self):

        self.assertTrue(self.authorize()[0])

        self.assertEqual(
            self.remote_move()["status"],
            "ACK",
        )

        self.assertEqual(
            self.remote_move()["status"],
            "ERROR",
        )

        self.assertLessEqual(
            self.motor.move.call_count,
            1,
        )

        self.assertEqual(
            self.manager.policy.state,
            BenchState.FAULT,
        )

    def _scenario_protocol_07_remote_stop(self):

        self.assertTrue(self.authorize()[0])

        self.assertEqual(
            self.remote_move()["status"],
            "ACK",
        )

        self.assertTrue(
            self.started.wait(0.3)
        )

        self.assertEqual(
            self.request("STOP")["status"],
            "ACK",
        )

        self.assertTrue(
            self.cancelled.wait(0.15)
        )

        self.assertEqual(
            self.manager.policy.state,
            BenchState.FAULT,
        )

    def _scenario_protocol_08_disconnect(self):

        self.assertTrue(self.authorize()[0])

        self.protocol.invalidate_session()

        self.assertEqual(
            self.remote_move()["status"],
            "ERROR",
        )

        self.motor.move.assert_not_called()

    def _scenario_protocol_09_remote_authorization_forbidden(self):

        response = self.request(
            "AUTHORIZE",
            {
                "action": "FORWARD",
                "operator_confirmed": True,
            },
        )

        self.assertEqual(
            response["status"],
            "ERROR",
        )

        self.motor.move.assert_not_called()


class LifecycleProtocolTests(LifecycleProtocolTestsFixture, unittest.TestCase):
    def test_protocol_01_complete_sequence(self):
        self._scenario_protocol_01_complete_sequence()

    def test_protocol_02_remote_arm_forbidden(self):
        self._scenario_protocol_02_remote_arm_forbidden()

    def test_protocol_03_remote_disarm_forbidden(self):

        self.assertEqual(
            self.request("DISARM")["status"],
            "ERROR",
        )

        self.motor.move.assert_not_called()

    def test_protocol_04_remote_reset_forbidden(self):

        self.assertEqual(
            self.request("RESET")["status"],
            "ERROR",
        )

        self.motor.move.assert_not_called()

    def test_protocol_05_unauthorized_move(self):
        self._scenario_protocol_05_unauthorized_move()

    def test_protocol_06_duplicate_move(self):
        self._scenario_protocol_06_duplicate_move()

    def test_protocol_07_remote_stop(self):
        self._scenario_protocol_07_remote_stop()

    def test_protocol_08_disconnect(self):
        self._scenario_protocol_08_disconnect()

    def test_protocol_09_remote_authorization_forbidden(self):
        self._scenario_protocol_09_remote_authorization_forbidden()

    def test_protocol_10_status_simulation_only(self):

        response = self.request("STATUS")

        self.assertEqual(
            response["status"],
            "ACK",
        )

        state = response["payload"]

        self.assertIs(
            state["simulated"], True
        )

        self.assertIs(
            state["physical_motion_enabled"],
            False,
        )

        self.assertIs(
            state["navigation_authorized"],
            False,
        )


def load_tests(loader, standard_tests, pattern):

    names = [
        name for name in loader.getTestCaseNames(
            LifecycleProtocolTests
        )
        if name.startswith("test_protocol_")
    ]

    assert len(names) == 10

    return unittest.TestSuite(
        LifecycleProtocolTests(name)
        for name in names
    )


if __name__ == "__main__":
    unittest.main()

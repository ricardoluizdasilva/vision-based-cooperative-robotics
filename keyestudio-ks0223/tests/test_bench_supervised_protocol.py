"""V413.9 - Supervised protocol integration tests.

Mock motor backend exclusively.
"""

import time
import unittest

import test_bench_lifecycle_protocol as fixture

from src.communication.bench_lifecycle_supervisor import (
    BenchLifecycleSupervisor,
)
from src.communication.bench_supervised_protocol import (
    SupervisedBenchProtocol,
)
from src.communication.physical_bench_policy import (
    BenchState,
)


class SupervisedProtocolTestsFixture(fixture.LifecycleProtocolTestsFixture):
    def setUp(self):

        super().setUp()

        self.supervisor = BenchLifecycleSupervisor(
            self.manager
        )

        self.protocol = SupervisedBenchProtocol(
            self.manager,
            self.supervisor,
        )

        self.addCleanup(self.supervisor.stop)


class SupervisedProtocolTests(SupervisedProtocolTestsFixture, unittest.TestCase):
    def test_supervised_01_complete_sequence(self):

        self.supervisor.start()

        self._scenario_protocol_01_complete_sequence()

        self.assertEqual(
            self.manager.policy.state,
            BenchState.COMPLETED,
        )

    def test_supervised_02_heartbeat_keeps_session_alive(self):

        self.supervisor.start()

        deadline = time.monotonic() + 0.8

        while time.monotonic() < deadline:

            response = self.request("HEARTBEAT")

            self.assertEqual(
                response["status"],
                "ACK",
                response,
            )

            time.sleep(0.05)

        self.assertEqual(
            self.manager.policy.state,
            BenchState.DISARMED,
        )

        self.motor.move.assert_not_called()

    def test_supervised_03_no_heartbeat_timeout(self):

        self.supervisor.start()

        deadline = time.monotonic() + 0.8

        while time.monotonic() < deadline:

            if self.manager.policy.state == BenchState.FAULT:
                break

            time.sleep(0.005)

        self.assertEqual(
            self.manager.policy.state,
            BenchState.FAULT,
        )

        self.assertEqual(
            self.supervisor.status()["fault_reason"],
            "COMMUNICATION_TIMEOUT",
        )

        self.motor.move.assert_not_called()

    def test_supervised_04_movement_without_supervisor(self):

        self.assertTrue(self.authorize()[0])

        response = self.remote_move()

        self.assertEqual(
            response["status"],
            "ERROR",
        )

        self.motor.move.assert_not_called()

    def test_supervised_05_remote_stop(self):

        self.supervisor.start()

        self._scenario_protocol_07_remote_stop()

    def test_supervised_06_disconnect(self):

        self.supervisor.start()

        self._scenario_protocol_08_disconnect()

    def test_supervised_07_status(self):

        self.supervisor.start()

        response = self.request("STATUS")

        self.assertEqual(
            response["status"],
            "ACK",
        )

        state = response["payload"]

        self.assertTrue(
            state["supervisor"]["running"]
        )

        self.assertIs(
            state["physical_motion_enabled"],
            False,
        )

        self.assertIs(
            state["navigation_authorized"],
            False,
        )

    def test_supervised_08_stop_without_supervisor(self):

        response = self.request("STOP")

        self.assertEqual(
            response["status"],
            "ACK",
        )

        self.assertEqual(
            self.manager.policy.state,
            BenchState.FAULT,
        )

        self.motor.move.assert_not_called()


def load_tests(loader, standard_tests, pattern):

    names = [
        name for name in loader.getTestCaseNames(
            SupervisedProtocolTests
        )
        if name.startswith("test_supervised_")
    ]

    assert len(names) == 8

    return unittest.TestSuite(
        SupervisedProtocolTests(name)
        for name in names
    )


if __name__ == "__main__":
    unittest.main()

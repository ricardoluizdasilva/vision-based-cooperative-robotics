"""V414.5 - Final communication guard validation.

Mock motor backend exclusively.
"""

import unittest
from unittest.mock import Mock

import test_bench_supervised_protocol as fixture

from src.communication.physical_bench_policy import (
    BenchState,
)


class FinalCommunicationGuardTestsFixture(fixture.SupervisedProtocolTestsFixture):
    pass


class FinalCommunicationGuardTests(
    FinalCommunicationGuardTestsFixture,
    unittest.TestCase,
):
    def test_guard_01_valid_communication(self):

        self.supervisor.start()

        self.manager.communication_guard = Mock(
            return_value=True
        )

        self.assertTrue(self.authorize()[0])

        response = self.remote_move()

        self.assertEqual(
            response["status"],
            "ACK",
        )

        self.manager.communication_guard.assert_called_once()

        self.wait_remote_stop()

        self.assertTrue(self.verify()[0])

    def test_guard_02_invalid_before_move(self):

        self.supervisor.start()

        self.assertTrue(self.authorize()[0])

        self.manager.communication_guard = Mock(
            return_value=False
        )

        response = self.remote_move()

        self.assertEqual(
            response["status"],
            "ERROR",
        )

        self.motor.move.assert_not_called()

        self.assertEqual(
            self.manager.policy.state,
            BenchState.FAULT,
        )

        self.assertEqual(
            self.manager.policy.fault_reason,
            "COMMUNICATION_EXPIRED_BEFORE_MOVE",
        )

    def test_guard_03_guard_exception(self):

        self.supervisor.start()

        self.assertTrue(self.authorize()[0])

        self.manager.communication_guard = Mock(
            side_effect=RuntimeError(
                "INJECTED_GUARD_FAILURE"
            )
        )

        response = self.remote_move()

        self.assertEqual(
            response["status"],
            "ERROR",
        )

        self.motor.move.assert_not_called()

        self.assertEqual(
            self.manager.policy.state,
            BenchState.FAULT,
        )

    def test_guard_04_no_retry_after_rejection(self):

        self.supervisor.start()

        self.assertTrue(self.authorize()[0])

        self.manager.communication_guard = Mock(
            return_value=False
        )

        self.assertEqual(
            self.remote_move()["status"],
            "ERROR",
        )

        self.manager.communication_guard = Mock(
            return_value=True
        )

        self.assertEqual(
            self.remote_move()["status"],
            "ERROR",
        )

        self.motor.move.assert_not_called()

    def test_guard_05_guard_connected(self):

        self.assertEqual(
            self.manager.communication_guard,
            self.supervisor.communication_valid,
        )

        self.assertFalse(
            self.manager.status()[
                "physical_motion_enabled"
            ]
        )


def load_tests(loader, standard_tests, pattern):

    names = [
        name for name in loader.getTestCaseNames(
            FinalCommunicationGuardTests
        )
        if name.startswith("test_guard_")
    ]

    assert len(names) == 5

    return unittest.TestSuite(
        FinalCommunicationGuardTests(name)
        for name in names
    )


if __name__ == "__main__":
    unittest.main()

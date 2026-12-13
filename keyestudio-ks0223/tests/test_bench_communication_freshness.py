"""V414.4 - Communication freshness tests.

Mock motor backend only.
"""

import time
import unittest
from unittest.mock import patch

import test_bench_supervised_protocol as fixture

from src.communication.physical_bench_policy import (
    BenchState,
)


class CommunicationFreshnessTestsFixture(fixture.SupervisedProtocolTestsFixture):
    pass


class CommunicationFreshnessTests(
    CommunicationFreshnessTestsFixture,
    unittest.TestCase,
):
    def test_freshness_01_not_started(self):

        self.assertFalse(
            self.supervisor.communication_valid()
        )

    def test_freshness_02_active_supervision(self):

        self.supervisor.start()

        self.assertTrue(
            self.supervisor.communication_valid()
        )

    def test_freshness_03_stale_heartbeat(self):

        self.supervisor.start()

        with self.supervisor.lock:

            self.supervisor.last_heartbeat = (
                time.monotonic() - 0.6
            )

            self.assertFalse(
                self.supervisor.communication_valid()
            )

    def test_freshness_04_move_rejected(self):

        self.supervisor.start()

        self.assertTrue(self.authorize()[0])

        with patch.object(
            self.supervisor,
            "communication_valid",
            return_value=False,
        ):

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

    def test_freshness_05_future_heartbeat(self):

        self.supervisor.start()

        with self.supervisor.lock:

            self.supervisor.last_heartbeat = (
                time.monotonic() + 1
            )

            self.assertFalse(
                self.supervisor.communication_valid()
            )

    def test_freshness_06_stopped_supervisor(self):

        self.supervisor.start()
        self.supervisor.stop()

        self.assertFalse(
            self.supervisor.communication_valid()
        )

    def test_freshness_07_faulted_supervisor(self):

        self.supervisor.start()

        with self.supervisor.lock:

            self.supervisor.fault_reason = (
                "INJECTED_TEST_FAULT"
            )

            self.assertFalse(
                self.supervisor.communication_valid()
            )


def load_tests(loader, standard_tests, pattern):

    names = [
        name for name in loader.getTestCaseNames(
            CommunicationFreshnessTests
        )
        if name.startswith("test_freshness_")
    ]

    assert len(names) == 7

    return unittest.TestSuite(
        CommunicationFreshnessTests(name)
        for name in names
    )


if __name__ == "__main__":
    unittest.main()

"""V414.6 - Supervisor lock ordering regression.

Mock motor backend only.
"""

import threading
import time
import unittest
from unittest.mock import patch

import test_bench_supervised_protocol as fixture

from src.communication.physical_bench_policy import (
    BenchState,
)


class BenchLockOrderTestsFixture(fixture.SupervisedProtocolTestsFixture):
    pass


class BenchLockOrderTests(BenchLockOrderTestsFixture, unittest.TestCase):
    def test_lock_01_failure_outside_supervisor_lock(self):

        acquired = threading.Event()

        workers = []

        original_fail = self.manager.fail

        def inspect_lock():

            with self.supervisor.lock:

                acquired.set()

        def guarded_fail(reason):

            worker = threading.Thread(
                target=inspect_lock,
                daemon=True,
            )

            workers.append(worker)

            worker.start()

            if not acquired.wait(0.5):

                raise RuntimeError(
                    "SUPERVISOR_LOCK_HELD_DURING_FAILURE"
                )

            return original_fail(reason)

        self.supervisor.last_heartbeat = (
            time.monotonic() - 0.6
        )

        try:

            with patch.object(
                self.manager,
                "fail",
                side_effect=guarded_fail,
            ):

                self.assertFalse(
                    self.supervisor.heartbeat()
                )

        finally:

            for worker in workers:

                worker.join(timeout=1)

        self.assertTrue(acquired.is_set())

        self.assertEqual(
            self.manager.policy.state,
            BenchState.FAULT,
        )

        self.motor.move.assert_not_called()

    def test_lock_02_timeout_revokes_session(self):

        self.supervisor.last_heartbeat = (
            time.monotonic() - 0.6
        )

        self.assertFalse(
            self.supervisor.heartbeat()
        )

        self.assertTrue(
            self.supervisor.stop_event.is_set()
        )

        self.assertEqual(
            self.supervisor.fault_reason,
            "COMMUNICATION_TIMEOUT",
        )

        self.assertFalse(
            self.supervisor.communication_valid()
        )

        self.assertFalse(
            self.supervisor.heartbeat()
        )

        self.motor.move.assert_not_called()


def load_tests(loader, standard_tests, pattern):

    names = [
        name for name in loader.getTestCaseNames(
            BenchLockOrderTests
        )
        if name.startswith("test_lock_")
    ]

    return unittest.TestSuite(
        BenchLockOrderTests(name)
        for name in names
    )


if __name__ == "__main__":
    unittest.main()

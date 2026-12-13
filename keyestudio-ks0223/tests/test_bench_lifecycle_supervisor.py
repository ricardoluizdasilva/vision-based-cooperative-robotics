"""V413.8 - Independent lifecycle supervision tests."""

import time
import unittest

import test_bench_lifecycle_guarded as fixture

from src.communication.bench_lifecycle_supervisor import (
    BenchLifecycleSupervisor,
)
from src.communication.physical_bench_policy import (
    BenchState,
)


class LifecycleSupervisorTestsFixture(fixture.GuardedLifecycleTestsFixture):
    def setUp(self):

        super().setUp()

        self.supervisor = BenchLifecycleSupervisor(
            self.manager
        )

        self.addCleanup(
            self.supervisor.stop
        )

    def wait_state(self, expected, timeout=1):

        deadline = time.monotonic() + timeout

        while time.monotonic() < deadline:

            with self.manager.lock:

                if self.manager.policy.state == expected:
                    return

            time.sleep(0.005)

        self.fail(
            f"STATE_TIMEOUT: {expected}"
        )


class LifecycleSupervisorTests(LifecycleSupervisorTestsFixture, unittest.TestCase):
    def test_supervisor_01_independent_stop_confirmation(self):

        self.supervisor.start()

        self.assertTrue(self.authorize()[0])
        self.assertTrue(self.execute()[0])

        # No manual manager.tick() calls.

        self.wait_state(
            BenchState.VERIFY_PENDING,
            timeout=0.35,
        )

        self.assertEqual(
            self.executor.status()["state"],
            "DISARMED",
        )

        self.assertTrue(self.verify()[0])

        self.assertGreater(
            self.supervisor.status()["cycles"],
            0,
        )

    def test_supervisor_02_communication_timeout(self):

        self.supervisor.start()

        self.wait_state(
            BenchState.FAULT,
            timeout=0.8,
        )

        self.assertEqual(
            self.supervisor.status()["fault_reason"],
            "COMMUNICATION_TIMEOUT",
        )

        self.motor.move.assert_not_called()

    def test_supervisor_03_pending_authorization_revoked(self):

        self.supervisor.start()

        self.assertTrue(self.authorize()[0])

        self.wait_state(
            BenchState.FAULT,
            timeout=0.8,
        )

        self.assertFalse(self.execute()[0])

        self.motor.move.assert_not_called()

    def test_supervisor_04_power_fault_during_move(self):

        self.supervisor.start()

        self.assertTrue(self.authorize()[0])
        self.assertTrue(self.execute()[0])

        self.assertTrue(
            self.started.wait(0.3)
        )

        self.flags = 0x50000

        self.assertTrue(
            self.cancelled.wait(0.15)
        )

        self.wait_state(
            BenchState.FAULT,
            timeout=0.4,
        )

    def test_supervisor_05_shutdown_during_move(self):

        self.supervisor.start()

        self.assertTrue(self.authorize()[0])
        self.assertTrue(self.execute()[0])

        self.assertTrue(
            self.started.wait(0.3)
        )

        self.supervisor.stop()

        self.assertTrue(
            self.cancelled.wait(0.15)
        )

        self.assertEqual(
            self.manager.policy.state,
            BenchState.FAULT,
        )

        self.assertFalse(
            self.supervisor.status()["running"]
        )

    def test_supervisor_06_late_heartbeat_rejected(self):

        self.supervisor.start()

        self.wait_state(
            BenchState.FAULT,
            timeout=0.8,
        )

        self.assertFalse(
            self.supervisor.heartbeat()
        )

    def test_supervisor_07_restart_forbidden(self):

        self.supervisor.start()
        self.supervisor.stop()

        with self.assertRaises(RuntimeError):

            self.supervisor.start()

    def test_supervisor_08_no_physical_authorization(self):

        state = self.supervisor.status()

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
            LifecycleSupervisorTests
        )
        if name.startswith("test_supervisor_")
    ]

    assert len(names) == 8

    return unittest.TestSuite(
        LifecycleSupervisorTests(name)
        for name in names
    )


if __name__ == "__main__":
    unittest.main()

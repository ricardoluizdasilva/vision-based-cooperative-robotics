"""V413.6 - Guarded lifecycle integration tests.

Mock motor backend only.
"""

import time
import unittest

import test_incremental_safety_protocol as fixture

from src.communication.bench_lifecycle_guarded_simulation import (
    GuardedBenchLifecycleSimulation,
)
from src.communication.physical_bench_policy import (
    BenchState,
)


class GuardedLifecycleTestsFixture(fixture.IncrementalSafetyTestsFixture):
    def setUp(self):

        super().setUp()

        self.manager = GuardedBenchLifecycleSimulation(
            self.adapter
        )

    def authorize(
        self,
        cid="bench-1",
        action="FORWARD",
    ):

        return self.manager.authorize_local(
            cid,
            action,
            operator_confirmed=True,
        )

    def execute(
        self,
        cid="bench-1",
        action="FORWARD",
    ):

        return self.manager.execute_authorized(
            cid,
            action,
        )

    def wait_verification(self):

        deadline = time.monotonic() + 0.4

        while time.monotonic() < deadline:

            accepted, reason = self.manager.tick()

            self.assertTrue(accepted, reason)

            if (
                self.manager.policy.state
                == BenchState.VERIFY_PENDING
            ):

                return

            time.sleep(0.005)

        self.fail("VERIFICATION_TIMEOUT")

    def verify(self, cid="bench-1"):

        return self.manager.verify_local_stop(
            cid,
            operator_stopped=True,
        )


class GuardedLifecycleTests(GuardedLifecycleTestsFixture, unittest.TestCase):
    def test_lifecycle_01_three_pulses(self):

        actions = (
            "FORWARD",
            "TURN_LEFT",
            "TURN_RIGHT",
        )

        for index, action in enumerate(actions, 1):

            cid = f"bench-{index}"

            self.assertEqual(
                self.executor.status()["state"],
                "DISARMED",
            )

            accepted, reason = self.authorize(
                cid, action
            )

            self.assertTrue(accepted, reason)

            accepted, reason = self.execute(
                cid, action
            )

            self.assertTrue(accepted, reason)

            self.wait_verification()

            self.assertEqual(
                self.executor.status()["state"],
                "DISARMED",
            )

            accepted, reason = self.verify(cid)

            self.assertTrue(accepted, reason)

        self.assertEqual(
            self.manager.policy.state,
            BenchState.COMPLETED,
        )

        self.assertEqual(
            self.motor.move.call_count,
            3,
        )

    def test_lifecycle_02_missing_authorization(self):

        self.assertFalse(self.execute()[0])

        self.motor.move.assert_not_called()

        self.assertEqual(
            self.manager.policy.state,
            BenchState.FAULT,
        )

    def test_lifecycle_03_disconnect_before_move(self):

        self.assertTrue(self.authorize()[0])

        self.manager.disconnect()

        self.assertFalse(self.execute()[0])

        self.motor.move.assert_not_called()

    def test_lifecycle_04_disconnect_during_move(self):

        self.assertTrue(self.authorize()[0])
        self.assertTrue(self.execute()[0])

        self.assertTrue(
            self.started.wait(0.3)
        )

        self.manager.disconnect()

        self.assertTrue(
            self.cancelled.wait(0.15)
        )

        self.assertEqual(
            self.manager.policy.state,
            BenchState.FAULT,
        )

    def test_lifecycle_05_power_fault(self):

        self.assertTrue(self.authorize()[0])
        self.assertTrue(self.execute()[0])

        self.assertTrue(
            self.started.wait(0.3)
        )

        self.flags = 0x50000

        self.assertTrue(
            self.cancelled.wait(0.15)
        )

        self.wait_stopped()

        self.assertFalse(
            self.manager.tick()[0]
        )

        self.assertEqual(
            self.manager.policy.state,
            BenchState.FAULT,
        )

    def test_lifecycle_06_operator_rejects_stop(self):

        self.assertTrue(self.authorize()[0])
        self.assertTrue(self.execute()[0])

        self.wait_verification()

        accepted, reason = (
            self.manager.verify_local_stop(
                "bench-1",
                operator_stopped=False,
            )
        )

        self.assertFalse(accepted)

        self.assertEqual(
            self.manager.policy.state,
            BenchState.FAULT,
        )

    def test_lifecycle_07_no_second_pulse_before_verification(self):

        self.assertTrue(self.authorize()[0])
        self.assertTrue(self.execute()[0])

        self.wait_verification()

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

    def test_lifecycle_08_simulation_restrictions(self):

        state = self.manager.status()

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
            GuardedLifecycleTests
        )
        if name.startswith("test_lifecycle_")
    ]

    assert len(names) == 8

    return unittest.TestSuite(
        GuardedLifecycleTests(name)
        for name in names
    )


if __name__ == "__main__":
    unittest.main()

"""V414.9 - Restricted bench adapter tests.

Mock motor backend exclusively.
"""

import unittest

import test_incremental_safety_protocol as fixture

from src.communication.restricted_bench_adapter import (
    RestrictedBenchAdapter,
)


class RestrictedBenchAdapterTestsFixture(fixture.IncrementalSafetyTestsFixture):
    def setUp(self):

        super().setUp()

        self.restricted = RestrictedBenchAdapter(
            self.adapter
        )

    def arm_restricted(self):

        self.assertTrue(
            self.restricted.heartbeat()
        )

        self.assertTrue(
            self.restricted.arm()
        )


class RestrictedBenchAdapterTests(
    RestrictedBenchAdapterTestsFixture,
    unittest.TestCase,
):
    def test_adapter_01_initial_state(self):

        state = self.restricted.status()

        self.assertEqual(
            state["state"],
            "DISARMED",
        )

        self.assertTrue(state["healthy"])

        self.assertFalse(
            state["physical_motion_enabled"]
        )

    def test_adapter_02_characterized_forward(self):

        self.arm_restricted()

        self.assertTrue(
            self.restricted.move(30, 30, 100)
        )

        self.assertTrue(
            self.started.wait(0.3)
        )

        self.restricted.stop()

        self.assertTrue(
            self.cancelled.wait(0.15)
        )

    def test_adapter_03_excessive_duration(self):

        self.arm_restricted()

        self.assertFalse(
            self.restricted.move(30, 30, 200)
        )

        self.motor.move.assert_not_called()

    def test_adapter_04_excessive_pwm(self):

        self.arm_restricted()

        self.assertFalse(
            self.restricted.move(40, 40, 100)
        )

        self.motor.move.assert_not_called()

    def test_adapter_05_uncharacterized_action(self):

        self.arm_restricted()

        self.assertFalse(
            self.restricted.move(20, 30, 100)
        )

        self.motor.move.assert_not_called()

    def test_adapter_06_move_without_arm(self):

        self.assertFalse(
            self.restricted.move(30, 30, 100)
        )

        self.motor.move.assert_not_called()

    def test_adapter_07_invalid_types(self):

        self.arm_restricted()

        self.assertFalse(
            self.restricted.move(30.0, 30, 100)
        )

        self.motor.move.assert_not_called()

    def test_adapter_08_reset_forbidden(self):

        self.assertFalse(
            self.restricted.reset()
        )

        self.assertTrue(
            self.restricted.fault_latched
        )

    def test_adapter_09_disconnect(self):

        self.arm_restricted()

        self.restricted.disconnect()

        self.assertFalse(
            self.restricted.move(30, 30, 100)
        )

        self.motor.move.assert_not_called()

    def test_adapter_10_no_rearm_after_fault(self):

        self.restricted.reset()

        self.assertFalse(
            self.restricted.arm()
        )

        self.motor.move.assert_not_called()

    def test_adapter_11_stop_after_fault(self):

        self.restricted.reset()

        self.restricted.stop()

        self.assertTrue(
            self.restricted.fault_latched
        )

        self.motor.move.assert_not_called()

    def test_adapter_12_invalid_backend(self):

        with self.assertRaises(TypeError):

            RestrictedBenchAdapter(object())


def load_tests(loader, standard_tests, pattern):

    names = [
        name for name in loader.getTestCaseNames(
            RestrictedBenchAdapterTests
        )
        if name.startswith("test_adapter_")
    ]

    assert len(names) == 12

    return unittest.TestSuite(
        RestrictedBenchAdapterTests(name)
        for name in names
    )


if __name__ == "__main__":
    unittest.main()

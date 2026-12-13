"""V413.4 - Physical bench lifecycle rejection tests.

Policy model only.
No physical hardware access.
"""

import unittest

from src.communication.physical_bench_policy import (
    PhysicalBenchPolicy,
    BenchState,
)


class PhysicalBenchPolicyTests(unittest.TestCase):

    def setUp(self):

        self.now = 1.0

        self.policy = PhysicalBenchPolicy(
            clock=lambda: self.now
        )

        self.cid = "bench-1"

    def authorize(self, **overrides):

        arguments = {
            "operator_confirmed": True,
            "healthy": True,
            "disarmed": True,
        }

        arguments.update(overrides)

        return self.policy.authorize(
            self.cid,
            "FORWARD",
            **arguments,
        )

    def request_arm(self):

        return self.policy.request_arm(
            self.cid,
            "FORWARD",
            healthy=True,
            disarmed=True,
        )

    def prepare_armed(self):

        self.assertTrue(self.authorize()[0])

        self.assertTrue(self.request_arm()[0])

        self.assertTrue(
            self.policy.confirm_arm(
                self.cid,
                healthy=True,
                ready=True,
                stopped=True,
            )[0]
        )

    def prepare_moving(self):

        self.prepare_armed()

        self.assertTrue(
            self.policy.record_movement(
                self.cid,
                accepted=True,
            )[0]
        )

    def prepare_verification(self):

        self.prepare_moving()

        self.assertTrue(
            self.policy.confirm_software_stop(
                self.cid,
                healthy=True,
                stopped=True,
            )[0]
        )

        self.assertTrue(
            self.policy.confirm_disarm(
                self.cid,
                healthy=True,
                disarmed=True,
            )[0]
        )

    def assert_rejected(self, response):

        self.assertFalse(response[0])

        self.assertEqual(
            self.policy.state,
            BenchState.FAULT,
        )

        self.assertTrue(
            self.policy.authorization.terminal
        )

        self.assertIsNone(
            self.policy.authorization.pending
        )

    def test_01_authorization_denied(self):

        self.assert_rejected(
            self.authorize(
                operator_confirmed=False
            )
        )

    def test_02_unhealthy_executor(self):

        self.assert_rejected(
            self.authorize(healthy=False)
        )

    def test_03_executor_not_disarmed(self):

        self.assert_rejected(
            self.authorize(disarmed=False)
        )

    def test_04_arm_without_authorization(self):

        self.assert_rejected(
            self.request_arm()
        )

    def test_05_expired_authorization(self):

        self.assertTrue(self.authorize()[0])

        self.now += 2.001

        self.assert_rejected(
            self.request_arm()
        )

    def test_06_wrong_command_id(self):

        self.assertTrue(self.authorize()[0])

        self.assert_rejected(
            self.policy.request_arm(
                "unexpected-command",
                "FORWARD",
                healthy=True,
                disarmed=True,
            )
        )

    def test_07_wrong_action(self):

        self.assertTrue(self.authorize()[0])

        self.assert_rejected(
            self.policy.request_arm(
                self.cid,
                "TURN_LEFT",
                healthy=True,
                disarmed=True,
            )
        )

    def test_08_arm_not_confirmed(self):

        self.assertTrue(self.authorize()[0])

        self.assertTrue(self.request_arm()[0])

        self.assert_rejected(
            self.policy.confirm_arm(
                self.cid,
                healthy=True,
                ready=False,
                stopped=True,
            )
        )

    def test_09_movement_without_arm(self):

        self.assert_rejected(
            self.policy.record_movement(
                self.cid,
                accepted=True,
            )
        )

    def test_10_executor_rejects_movement(self):

        self.prepare_armed()

        self.assert_rejected(
            self.policy.record_movement(
                self.cid,
                accepted=False,
            )
        )

    def test_11_software_stop_unconfirmed(self):

        self.prepare_moving()

        self.assert_rejected(
            self.policy.confirm_software_stop(
                self.cid,
                healthy=True,
                stopped=False,
            )
        )

    def test_12_disarm_unconfirmed(self):

        self.prepare_moving()

        self.assertTrue(
            self.policy.confirm_software_stop(
                self.cid,
                healthy=True,
                stopped=True,
            )[0]
        )

        self.assert_rejected(
            self.policy.confirm_disarm(
                self.cid,
                healthy=True,
                disarmed=False,
            )
        )

    def test_13_operator_stop_unconfirmed(self):

        self.prepare_verification()

        self.assert_rejected(
            self.policy.verify_local_stop(
                self.cid,
                operator_stopped=False,
                healthy=True,
                disarmed=True,
            )
        )

    def test_14_new_pulse_before_verification(self):

        self.prepare_verification()

        self.assert_rejected(
            self.policy.authorize(
                "bench-2",
                "TURN_LEFT",
                operator_confirmed=True,
                healthy=True,
                disarmed=True,
            )
        )

    def test_15_disconnect_before_arm(self):

        self.assertTrue(self.authorize()[0])

        self.assert_rejected(
            self.policy.disconnect()
        )

        self.assertFalse(self.request_arm()[0])

    def test_16_disconnect_during_movement(self):

        self.prepare_moving()

        self.assert_rejected(
            self.policy.disconnect()
        )

        self.assertFalse(
            self.policy.confirm_software_stop(
                self.cid,
                healthy=True,
                stopped=True,
            )[0]
        )

    def test_17_disconnect_before_verification(self):

        self.prepare_verification()

        self.assert_rejected(
            self.policy.disconnect()
        )

        self.assertFalse(
            self.policy.verify_local_stop(
                self.cid,
                operator_stopped=True,
                healthy=True,
                disarmed=True,
            )[0]
        )

    def test_18_fault_cannot_be_reset_by_authorization(self):

        self.policy.fail("TEST_FAULT")

        self.assert_rejected(
            self.authorize()
        )

        self.assertEqual(
            self.policy.fault_reason,
            "TEST_FAULT",
        )

    def test_19_duplicate_movement(self):

        self.prepare_moving()

        self.assert_rejected(
            self.policy.record_movement(
                self.cid,
                accepted=True,
            )
        )

    def test_20_physical_operation_disabled(self):

        status = self.policy.status()

        self.assertIs(
            status["physical_motion_enabled"],
            False,
        )

        self.assertIs(
            status["navigation_authorized"],
            False,
        )


if __name__ == "__main__":
    unittest.main()

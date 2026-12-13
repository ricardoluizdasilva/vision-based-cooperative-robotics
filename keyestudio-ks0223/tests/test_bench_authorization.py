"""V411.9 - Local authorization model tests."""

import unittest

from src.communication.bench_authorization import (
    BenchAuthorization,
)


class BenchAuthorizationTests(unittest.TestCase):

    def setUp(self):

        self.now = 1.0

        self.policy = BenchAuthorization(
            clock=lambda: self.now
        )

    def authorize(
        self,
        cid="cmd-1",
        action="FORWARD",
        confirmed=True,
    ):

        return self.policy.authorize(
            cid,
            action,
            operator_confirmed=confirmed,
        )

    def consume(self, cid="cmd-1", action="FORWARD"):

        return self.policy.consume(cid, action)

    def stop(self, cid="cmd-1"):

        return self.policy.confirm_stop(
            cid,
            software_stopped=True,
            operator_stopped=True,
        )

    def test_01_three_sequential_pulses(self):

        for i, action in enumerate(
            self.policy.ACTIONS,
            start=1,
        ):

            cid = f"cmd-{i}"

            self.assertTrue(
                self.authorize(cid, action)[0]
            )

            self.assertTrue(
                self.consume(cid, action)[0]
            )

            self.assertTrue(
                self.stop(cid)[0]
            )

        self.assertEqual(self.policy.index, 3)
        self.assertTrue(self.policy.terminal)

    def test_02_no_local_authorization(self):

        self.assertFalse(self.consume()[0])

    def test_03_operator_denied(self):

        self.assertFalse(
            self.authorize(confirmed=False)[0]
        )

    def test_04_expired_authorization(self):

        self.authorize()

        self.now += 2.1

        self.assertFalse(self.consume()[0])
        self.assertTrue(self.policy.terminal)

    def test_05_wrong_command_id(self):

        self.authorize()

        self.assertFalse(
            self.consume("wrong-id")[0]
        )

    def test_06_wrong_action(self):

        self.authorize()

        self.assertFalse(
            self.consume(action="TURN_RIGHT")[0]
        )

    def test_07_authorization_reuse(self):

        self.authorize()
        self.consume()

        self.assertFalse(self.consume()[0])

    def test_08_previous_stop_unconfirmed(self):

        self.authorize()
        self.consume()

        self.assertFalse(
            self.authorize(
                "cmd-2",
                "TURN_LEFT",
            )[0]
        )

    def test_09_software_stop_unconfirmed(self):

        self.authorize()
        self.consume()

        self.assertFalse(
            self.policy.confirm_stop(
                "cmd-1",
                software_stopped=False,
                operator_stopped=True,
            )[0]
        )

    def test_10_operator_stop_unconfirmed(self):

        self.authorize()
        self.consume()

        self.assertFalse(
            self.policy.confirm_stop(
                "cmd-1",
                software_stopped=True,
                operator_stopped=False,
            )[0]
        )

    def test_11_disconnect(self):

        self.authorize()

        self.policy.disconnect()

        self.assertFalse(self.consume()[0])

    def test_12_physical_navigation_disabled(self):

        status = self.policy.status()

        self.assertIs(
            status["physical_motion_enabled"],
            False,
        )

        self.assertIs(
            status["navigation_authorized"],
            False,
        )

    def test_13_wrong_stop_command(self):

        self.authorize()
        self.consume()

        self.assertFalse(
            self.stop("wrong-id")[0]
        )

    def test_14_duplicate_authorization(self):

        self.authorize()

        self.assertFalse(
            self.authorize()[0]
        )

    def test_15_no_recovery_after_fault(self):

        self.consume()

        self.assertFalse(
            self.authorize()[0]
        )

    def test_16_invalid_sequence(self):

        self.assertFalse(
            self.authorize(action="TURN_RIGHT")[0]
        )


if __name__ == "__main__":
    unittest.main()

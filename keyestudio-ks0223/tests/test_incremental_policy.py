"""V411.1 - Incremental policy regression tests."""

import unittest

from src.communication.incremental_policy import (
    IncrementalPolicy,
)


class IncrementalPolicyTests(unittest.TestCase):

    def setUp(self):
        self.policy = IncrementalPolicy(max_pulses=10)

    def arm(self):
        self.assertTrue(
            self.policy.arm(
                stopped=True,
                healthy=True,
            )[0]
        )

    def request(
        self,
        command_id="cmd-1",
        action="FORWARD",
        stopped=True,
        healthy=True,
    ):
        return self.policy.request(
            command_id,
            *self.policy.ACTIONS[action],
            stopped=stopped,
            healthy=healthy,
        )

    def confirm(self, command_id="cmd-1"):
        return self.policy.confirm_stop(
            command_id,
            stopped=True,
            healthy=True,
        )

    def test_01_initial_disarmed(self):
        self.assertFalse(
            self.policy.status()["armed"]
        )

    def test_02_arm(self):
        self.arm()

    def test_03_disarmed_move_rejected(self):
        self.assertFalse(self.request()[0])

    def test_04_sequential_forward(self):
        self.arm()

        for i in range(10):
            cid = f"cmd-{i}"

            self.assertTrue(self.request(cid)[0])
            self.assertTrue(self.confirm(cid)[0])

        self.assertEqual(self.policy.pulses, 10)

    def test_05_mixed_actions(self):
        self.arm()

        for i, action in enumerate((
            "FORWARD",
            "TURN_LEFT",
            "TURN_RIGHT",
        )):
            cid = f"cmd-{i}"

            self.assertTrue(
                self.request(cid, action)[0]
            )

            self.assertTrue(self.confirm(cid)[0])

    def test_06_concurrent_request(self):
        self.arm()
        self.request("cmd-1")

        self.assertFalse(
            self.request("cmd-2")[0]
        )

        self.assertTrue(self.policy.terminal)

    def test_07_duplicate_command(self):
        self.arm()
        self.request()
        self.confirm()

        self.assertFalse(self.request()[0])

    def test_08_wrong_stop_sequence(self):
        self.arm()
        self.request()

        self.assertFalse(
            self.confirm("wrong-command")[0]
        )

    def test_09_stop_unconfirmed(self):
        self.arm()
        self.request()

        result = self.policy.confirm_stop(
            "cmd-1",
            stopped=False,
            healthy=True,
        )

        self.assertFalse(result[0])
        self.assertTrue(self.policy.terminal)

    def test_10_unhealthy_executor(self):
        self.arm()

        self.assertFalse(
            self.request(healthy=False)[0]
        )

    def test_11_invalid_pwm(self):
        self.arm()

        result = self.policy.request(
            "cmd-1",
            31, 31, 100,
            stopped=True,
            healthy=True,
        )

        self.assertFalse(result[0])

    def test_12_invalid_duration(self):
        self.arm()

        result = self.policy.request(
            "cmd-1",
            30, 30, 101,
            stopped=True,
            healthy=True,
        )

        self.assertFalse(result[0])

    def test_13_pulse_limit(self):
        self.arm()

        for i in range(10):
            cid = f"cmd-{i}"

            self.assertTrue(self.request(cid)[0])
            self.assertTrue(self.confirm(cid)[0])

        self.assertFalse(
            self.request("cmd-11")[0]
        )

    def test_14_disconnect(self):
        self.arm()
        self.request()

        self.policy.disconnect()

        self.assertTrue(self.policy.terminal)
        self.assertFalse(self.request("new")[0])

    def test_15_no_rearm(self):
        self.arm()
        self.policy.stop()

        self.assertFalse(
            self.policy.arm(
                stopped=True,
                healthy=True,
            )[0]
        )

    def test_16_physical_disabled(self):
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

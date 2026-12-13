"""V404.3 - Deterministic state machine tests."""

import unittest

from src.control.states import RobotStateMachine, State


class FakeClock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now

    def advance(self, seconds):
        self.now += seconds


class StateMachineTests(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()

        self.robot = RobotStateMachine(clock=self.clock)

    def prepare_robot(self):
        self.robot.heartbeat()
        self.assertTrue(self.robot.arm())

    def test_initial_state(self):
        self.assertEqual(
            self.robot.state,
            State.DISARMED,
        )
        self.assertFalse(self.robot.stop_pending)

    def test_move_without_arm(self):
        self.assertFalse(self.robot.move(0.1))

    def test_arm_without_heartbeat(self):
        self.assertFalse(self.robot.arm())

    def test_arm_with_valid_heartbeat(self):
        self.prepare_robot()

        self.assertEqual(
            self.robot.state,
            State.READY,
        )

    def test_arm_with_expired_heartbeat(self):
        self.robot.heartbeat()
        self.clock.advance(0.5)

        self.assertFalse(self.robot.arm())

    def test_valid_move(self):
        self.prepare_robot()

        self.assertTrue(self.robot.move(0.2))

        self.assertEqual(
            self.robot.state,
            State.MOVING,
        )

        self.assertTrue(self.robot.stop_pending)

    def test_invalid_duration(self):
        self.prepare_robot()

        for value in (
            0,
            -0.1,
            0.201,
            float("nan"),
            float("inf"),
            True,
            "invalid",
        ):
            with self.subTest(value=value):
                self.assertFalse(self.robot.move(value))

    def test_concurrent_move_rejected(self):
        self.prepare_robot()

        self.assertTrue(self.robot.move(0.2))

        self.assertFalse(self.robot.move(0.1))

    def test_move_deadline_requests_stop(self):
        self.prepare_robot()

        self.robot.move(0.2)

        self.clock.advance(0.2)

        self.robot.tick()

        self.assertTrue(self.robot.stop_requested)

        self.assertEqual(
            self.robot.state,
            State.MOVING,
        )

    def test_stop_requires_confirmation(self):
        self.prepare_robot()

        self.robot.move(0.2)
        self.robot.stop()

        self.assertTrue(self.robot.stop_pending)
        self.assertTrue(self.robot.stop_requested)

        self.assertFalse(self.robot.move(0.1))

    def test_confirm_stop_returns_ready(self):
        self.prepare_robot()

        self.robot.move(0.2)
        self.robot.stop()
        self.robot.confirm_stopped()

        self.assertEqual(
            self.robot.state,
            State.READY,
        )

        self.assertFalse(self.robot.stop_pending)
        self.assertFalse(self.robot.stop_requested)

    def test_heartbeat_does_not_extend_movement(self):
        self.prepare_robot()

        self.robot.move(0.2)

        deadline = self.robot.move_deadline

        self.clock.advance(0.1)
        self.robot.heartbeat()

        self.assertEqual(
            self.robot.move_deadline,
            deadline,
        )

    def test_watchdog_timeout_ready(self):
        self.prepare_robot()

        self.clock.advance(0.5)

        self.robot.tick()

        self.assertEqual(
            self.robot.state,
            State.FAULT,
        )

        self.assertEqual(
            self.robot.fault_reason,
            "WATCHDOG_TIMEOUT",
        )

    def test_watchdog_timeout_moving(self):
        self.prepare_robot()

        self.clock.advance(0.4)

        self.assertTrue(self.robot.move(0.2))

        self.clock.advance(0.11)

        self.robot.tick()

        self.assertEqual(
            self.robot.state,
            State.FAULT,
        )

        self.assertTrue(self.robot.stop_requested)

    def test_late_heartbeat_cannot_hide_timeout(self):
        self.prepare_robot()

        self.clock.advance(0.6)

        self.assertFalse(self.robot.heartbeat())

        self.assertEqual(
            self.robot.state,
            State.FAULT,
        )

    def test_disconnect(self):
        self.prepare_robot()

        self.robot.move(0.2)

        self.robot.disconnect()

        self.assertEqual(
            self.robot.state,
            State.FAULT,
        )

        self.assertEqual(
            self.robot.fault_reason,
            "COMMUNICATION_LOST",
        )

        self.assertTrue(self.robot.stop_requested)

    def test_reset_requires_stop_confirmation(self):
        self.prepare_robot()

        self.robot.disconnect()

        self.assertFalse(self.robot.reset())

        self.robot.confirm_stopped()

        self.assertTrue(self.robot.reset())

        self.assertEqual(
            self.robot.state,
            State.DISARMED,
        )

    def test_heartbeat_cannot_rearm_fault(self):
        self.prepare_robot()

        self.robot.disconnect()
        self.robot.confirm_stopped()

        self.robot.heartbeat()

        self.assertFalse(self.robot.arm())

        self.assertFalse(self.robot.move(0.1))

    def test_explicit_recovery(self):
        self.prepare_robot()

        self.robot.disconnect()
        self.robot.confirm_stopped()
        self.robot.reset()

        self.assertFalse(self.robot.arm())

        self.robot.heartbeat()

        self.assertTrue(self.robot.arm())

    def test_disarm(self):
        self.prepare_robot()

        self.assertTrue(self.robot.disarm())

        self.assertEqual(
            self.robot.state,
            State.DISARMED,
        )

        self.assertFalse(self.robot.move(0.1))

    def test_snapshot(self):
        self.prepare_robot()

        result = self.robot.snapshot()

        self.assertEqual(result["state"], "READY")

        self.assertTrue(result["heartbeat_valid"])

        self.assertIsNone(result["fault_reason"])


if __name__ == "__main__":
    unittest.main()

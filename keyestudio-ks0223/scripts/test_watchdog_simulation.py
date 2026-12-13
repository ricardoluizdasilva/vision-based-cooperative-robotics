"""
V402 - EXP09
Local executor and watchdog simulation.

Deterministic tests with a simulated monotonic clock.
No GPIO, PWM, sensors or physical motors are accessed.
"""

import math
import time
import unittest
from enum import Enum


class State(Enum):
    DISARMED = "DISARMED"
    READY = "READY"
    MOVING = "MOVING"
    FAULT = "FAULT"


class FakeClock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now

    def advance(self, seconds):
        self.now += seconds


class SimulatedMotor:
    def __init__(self):
        self.active = False
        self.start_count = 0

    def start(self):
        self.active = True
        self.start_count += 1

    def stop(self):
        self.active = False


class RobotExecutor:
    WATCHDOG_TIMEOUT = 0.5
    MAX_MOVE_DURATION = 0.2

    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.motor = SimulatedMotor()
        self.state = State.DISARMED
        self.last_heartbeat = None
        self.move_deadline = None

    def heartbeat(self):
        self.tick()
        self.last_heartbeat = self.clock()

    def arm(self):
        self.tick()

        if self.state != State.DISARMED:
            return False

        if self.last_heartbeat is None:
            return False

        elapsed = self.clock() - self.last_heartbeat

        if elapsed >= self.WATCHDOG_TIMEOUT:
            return False

        self.state = State.READY
        return True

    def move(self, duration):
        self.tick()

        if self.state != State.READY:
            return False

        if (
            isinstance(duration, bool)
            or not isinstance(duration, (int, float))
            or not math.isfinite(duration)
            or not 0 < duration <= self.MAX_MOVE_DURATION
        ):
            return False

        self.move_deadline = self.clock() + duration

        self.motor.start()
        self.state = State.MOVING
        return True

    def stop(self):
        self.motor.stop()
        self.move_deadline = None

        if self.state == State.MOVING:
            self.state = State.READY

    def fault(self):
        self.motor.stop()
        self.move_deadline = None
        self.state = State.FAULT

    def disconnect(self):
        self.last_heartbeat = None
        self.fault()

    def reset(self):
        self.motor.stop()
        self.move_deadline = None
        self.last_heartbeat = None
        self.state = State.DISARMED

    def tick(self):
        now = self.clock()

        if self.state in (State.READY, State.MOVING):
            if (
                self.last_heartbeat is None
                or now - self.last_heartbeat >= self.WATCHDOG_TIMEOUT
            ):
                self.fault()
                return

        if self.state == State.MOVING:
            if now >= self.move_deadline:
                self.stop()


class WatchdogTests(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()
        self.robot = RobotExecutor(clock=self.clock)

    def prepare_robot(self):
        self.robot.heartbeat()
        self.assertTrue(self.robot.arm())

    def test_01_initial_state(self):
        self.assertEqual(self.robot.state, State.DISARMED)
        self.assertFalse(self.robot.motor.active)

    def test_02_move_without_arm(self):
        self.assertFalse(self.robot.move(0.1))
        self.assertFalse(self.robot.motor.active)

    def test_03_arm_without_heartbeat(self):
        self.assertFalse(self.robot.arm())

    def test_04_valid_move(self):
        self.prepare_robot()

        self.assertTrue(self.robot.move(0.2))
        self.assertEqual(self.robot.state, State.MOVING)
        self.assertTrue(self.robot.motor.active)

    def test_05_move_timer(self):
        self.prepare_robot()
        self.robot.move(0.2)

        self.clock.advance(0.201)
        self.robot.tick()

        self.assertEqual(self.robot.state, State.READY)
        self.assertFalse(self.robot.motor.active)

    def test_06_invalid_duration(self):
        self.prepare_robot()

        for duration in (
            -1,
            0,
            0.201,
            10,
            float("nan"),
            float("inf"),
            True,
            None,
        ):
            with self.subTest(duration=duration):
                self.assertFalse(self.robot.move(duration))
                self.assertFalse(self.robot.motor.active)

    def test_07_heartbeat_does_not_extend_move(self):
        self.prepare_robot()
        self.robot.move(0.2)

        self.clock.advance(0.1)
        self.robot.heartbeat()

        self.clock.advance(0.101)
        self.robot.tick()

        self.assertFalse(self.robot.motor.active)
        self.assertEqual(self.robot.state, State.READY)

    def test_08_watchdog_timeout(self):
        self.prepare_robot()

        self.clock.advance(0.501)
        self.robot.tick()

        self.assertEqual(self.robot.state, State.FAULT)
        self.assertFalse(self.robot.motor.active)

    def test_09_watchdog_during_move(self):
        self.prepare_robot()

        self.clock.advance(0.4)
        self.assertTrue(self.robot.move(0.2))

        self.clock.advance(0.101)
        self.robot.tick()

        self.assertEqual(self.robot.state, State.FAULT)
        self.assertFalse(self.robot.motor.active)

    def test_10_explicit_stop(self):
        self.prepare_robot()
        self.robot.move(0.2)
        self.robot.stop()

        self.assertEqual(self.robot.state, State.READY)
        self.assertFalse(self.robot.motor.active)

    def test_11_disconnect_during_move(self):
        self.prepare_robot()
        self.robot.move(0.2)
        self.robot.disconnect()

        self.assertEqual(self.robot.state, State.FAULT)
        self.assertFalse(self.robot.motor.active)

    def test_12_no_automatic_restart(self):
        self.prepare_robot()
        self.robot.move(0.2)
        self.robot.disconnect()

        self.robot.heartbeat()

        self.assertFalse(self.robot.arm())
        self.assertFalse(self.robot.move(0.1))
        self.assertEqual(self.robot.state, State.FAULT)
        self.assertEqual(self.robot.motor.start_count, 1)
        self.assertFalse(self.robot.motor.active)

    def test_13_explicit_recovery(self):
        self.prepare_robot()
        self.robot.disconnect()

        self.robot.reset()

        self.assertEqual(self.robot.state, State.DISARMED)
        self.assertFalse(self.robot.arm())
        self.assertFalse(self.robot.motor.active)

        self.robot.heartbeat()
        self.assertTrue(self.robot.arm())
        self.assertEqual(self.robot.state, State.READY)
        self.assertFalse(self.robot.motor.active)

    def test_14_late_heartbeat_cannot_hide_timeout(self):
        self.prepare_robot()

        self.clock.advance(0.501)
        self.robot.heartbeat()

        self.assertEqual(self.robot.state, State.FAULT)
        self.assertFalse(self.robot.motor.active)

    def test_15_move_cannot_replace_active_move(self):
        self.prepare_robot()
        self.robot.move(0.2)

        self.clock.advance(0.1)

        self.assertFalse(self.robot.move(0.2))
        self.assertEqual(self.robot.motor.start_count, 1)

        self.clock.advance(0.101)
        self.robot.tick()

        self.assertFalse(self.robot.motor.active)


if __name__ == "__main__":
    unittest.main(verbosity=2)

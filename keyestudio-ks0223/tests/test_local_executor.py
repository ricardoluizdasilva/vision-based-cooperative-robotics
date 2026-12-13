"""V404.4 - Local executor integration tests.

Real worker threads.
Simulated motor controller.
No physical GPIO operations.
"""

import threading
import time
import unittest

from src.control.executor import LocalExecutor


class SimulatedController:
    """Motor controller with observable execution state."""

    def __init__(self):
        self.owner = threading.current_thread()

        self.initialized = False
        self.closed = False
        self.active = False
        self.fail_move = False

        self.started = threading.Event()
        self.stopped = threading.Event()

        self.movements = []

    def check_owner(self):
        if threading.current_thread() is not self.owner:
            raise RuntimeError("Invalid motor owner")

    def initialize(self):
        self.check_owner()
        self.initialized = True

    def move(
        self,
        left,
        right,
        duration_ms,
        *,
        cancel_event=None,
    ):
        self.check_owner()

        if self.fail_move:
            raise RuntimeError("Simulated hardware failure")

        if cancel_event.is_set():
            return False

        self.active = True

        self.movements.append((left, right, duration_ms))

        self.started.set()

        try:
            cancelled = cancel_event.wait(duration_ms / 1000)

            return not cancelled

        finally:
            self.active = False
            self.stopped.set()

    def stop(self):
        self.check_owner()

        self.active = False
        self.stopped.set()

    def close(self):
        self.check_owner()

        self.stop()
        self.closed = True


class FakeClock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now

    def advance(self, seconds):
        self.now += seconds


class LocalExecutorTests(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()

        self.motor = None

        def motor_factory():
            self.motor = SimulatedController()

            return self.motor

        self.executor = LocalExecutor(
            motor_factory=motor_factory,
            clock=self.clock,
        )

        self.executor.start()

    def tearDown(self):
        try:
            self.executor.close()

        except RuntimeError:
            if not self.executor.status()["hardware_fault"]:
                raise

    def wait_for(self, predicate, timeout=2):
        deadline = time.monotonic() + timeout

        while time.monotonic() < deadline:
            if predicate():
                return

            time.sleep(0.005)

        self.fail("Timeout waiting for condition")

    def prepare_robot(self):
        self.assertTrue(self.executor.heartbeat())

        self.assertTrue(self.executor.arm())

    def state(self):
        return self.executor.status()["state"]

    def wait_stopped(self):
        self.wait_for(lambda: not self.executor.status()["stop_pending"])

        self.assertFalse(self.motor.active)

    # ==================================================
    # INITIALIZATION AND AUTHORIZATION
    # ==================================================

    def test_initial_state(self):
        self.assertEqual(
            self.state(),
            "DISARMED",
        )

        self.assertTrue(self.motor.initialized)

    def test_motor_created_in_worker(self):
        self.assertIsNot(
            self.motor.owner,
            threading.current_thread(),
        )

    def test_move_without_arm(self):
        self.assertFalse(self.executor.move(30, 30))

        self.assertEqual(
            len(self.motor.movements),
            0,
        )

    def test_arm_without_heartbeat(self):
        self.assertFalse(self.executor.arm())

    def test_arm_with_heartbeat(self):
        self.prepare_robot()

        self.assertEqual(
            self.state(),
            "READY",
        )

    # ==================================================
    # MOVEMENT EXECUTION
    # ==================================================

    def test_valid_movement(self):
        self.prepare_robot()

        self.assertTrue(
            self.executor.move(
                30,
                30,
                50,
            )
        )

        self.assertTrue(self.motor.started.wait(1))

        self.wait_stopped()

        self.assertEqual(
            self.state(),
            "READY",
        )

        self.assertEqual(
            self.motor.movements,
            [(30, 30, 50)],
        )

    def test_differential_movement(self):
        self.prepare_robot()

        self.assertTrue(
            self.executor.move(
                -30,
                30,
                50,
            )
        )

        self.wait_stopped()

        self.assertEqual(
            self.motor.movements,
            [(-30, 30, 50)],
        )

    def test_invalid_speed(self):
        self.prepare_robot()

        for value in (
            31,
            -31,
            float("nan"),
            float("inf"),
            True,
            "invalid",
        ):
            with self.subTest(value=value):
                self.assertFalse(
                    self.executor.move(
                        value,
                        30,
                    )
                )

    def test_invalid_duration(self):
        self.prepare_robot()

        for value in (
            0,
            -1,
            201,
            20.5,
            True,
            "200",
        ):
            with self.subTest(value=value):
                self.assertFalse(
                    self.executor.move(
                        30,
                        30,
                        value,
                    )
                )

    def test_concurrent_move_rejected(self):
        self.prepare_robot()

        self.assertTrue(
            self.executor.move(
                30,
                30,
                200,
            )
        )

        self.assertFalse(
            self.executor.move(
                30,
                -30,
                200,
            )
        )

        self.executor.stop()

        self.wait_stopped()

    # ==================================================
    # STOP AND CANCELLATION
    # ==================================================

    def test_explicit_stop(self):
        self.prepare_robot()

        self.executor.move(
            30,
            30,
            200,
        )

        self.assertTrue(self.motor.started.wait(1))

        self.assertTrue(self.executor.stop())

        self.wait_stopped()

        self.assertEqual(
            self.state(),
            "READY",
        )

    def test_idle_stop(self):
        self.prepare_robot()

        self.assertTrue(self.executor.stop())

        self.wait_stopped()

        self.assertEqual(
            self.state(),
            "READY",
        )

    def test_move_deadline(self):
        self.prepare_robot()

        self.executor.move(
            30,
            30,
            200,
        )

        self.assertTrue(self.motor.started.wait(1))

        self.clock.advance(0.2)

        self.executor.supervise()

        self.wait_stopped()

        self.assertEqual(
            self.state(),
            "READY",
        )

    # ==================================================
    # WATCHDOG AND DISCONNECTION
    # ==================================================

    def test_watchdog_timeout_ready(self):
        self.prepare_robot()

        self.clock.advance(0.5)

        self.executor.supervise()

        self.wait_stopped()

        self.assertEqual(
            self.state(),
            "FAULT",
        )

        self.assertEqual(
            self.executor.status()["fault_reason"],
            "WATCHDOG_TIMEOUT",
        )

    def test_watchdog_timeout_moving(self):
        self.prepare_robot()

        self.clock.advance(0.4)

        self.executor.move(
            30,
            30,
            200,
        )

        self.assertTrue(self.motor.started.wait(1))

        self.clock.advance(0.11)

        self.executor.supervise()

        self.wait_stopped()

        self.assertEqual(
            self.state(),
            "FAULT",
        )

    def test_disconnect_during_move(self):
        self.prepare_robot()

        self.executor.move(
            30,
            30,
            200,
        )

        self.assertTrue(self.motor.started.wait(1))

        self.executor.disconnect()

        self.wait_stopped()

        self.assertEqual(
            self.state(),
            "FAULT",
        )

    def test_late_heartbeat(self):
        self.prepare_robot()

        self.clock.advance(0.6)

        self.assertFalse(self.executor.heartbeat())

        self.wait_stopped()

        self.assertEqual(
            self.state(),
            "FAULT",
        )

    # ==================================================
    # RECOVERY
    # ==================================================

    def test_no_automatic_rearm(self):
        self.prepare_robot()

        self.executor.disconnect()

        self.wait_stopped()

        self.executor.heartbeat()

        self.assertFalse(self.executor.arm())

        self.assertFalse(self.executor.move(30, 30))

    def test_explicit_recovery(self):
        self.prepare_robot()

        self.executor.disconnect()

        self.wait_stopped()

        self.assertTrue(self.executor.reset())

        self.assertEqual(
            self.state(),
            "DISARMED",
        )

        self.assertFalse(self.executor.arm())

        self.prepare_robot()

        self.assertEqual(
            self.state(),
            "READY",
        )

    def test_hardware_fault(self):
        self.prepare_robot()

        self.motor.fail_move = True

        self.assertTrue(
            self.executor.move(
                30,
                30,
                200,
            )
        )

        self.wait_for(lambda: self.executor.status()["hardware_fault"])

        self.assertEqual(
            self.state(),
            "FAULT",
        )

        self.assertFalse(self.executor.reset())

        self.assertFalse(self.executor.arm())

    def test_disarm(self):
        self.prepare_robot()

        self.assertTrue(self.executor.disarm())

        self.assertEqual(
            self.state(),
            "DISARMED",
        )

    def test_shutdown(self):
        self.executor.close()

        self.assertTrue(self.motor.closed)

        self.assertFalse(self.motor.active)

        self.assertFalse(self.executor.move(30, 30))


if __name__ == "__main__":
    unittest.main()

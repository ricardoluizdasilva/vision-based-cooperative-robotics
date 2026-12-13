"""V404.6.1 - Mandatory watchdog supervision tests."""

import time
import unittest
from unittest.mock import MagicMock, patch

from src.control.guarded_executor import (
    GuardedExecutor,
    WatchdogAdapter,
)
from src.control.watchdog import Watchdog


class FakeClock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now

    def advance(self, seconds):
        self.now += seconds


class GuardedExecutorTests(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()

        self.motor = MagicMock()

        def move(
            left,
            right,
            duration_ms,
            *,
            cancel_event,
        ):
            return not cancel_event.wait(duration_ms / 1000)

        self.motor.move.side_effect = move

        self.executor = GuardedExecutor(
            motor_factory=lambda: self.motor,
            clock=self.clock,
        )

        self.executor.start()

        self.adapter = WatchdogAdapter(self.executor)

    def tearDown(self):
        self.executor.close()

    def prepare_robot(self):
        self.adapter.supervise()

        self.assertTrue(self.executor.heartbeat())

        self.assertTrue(self.executor.arm())

    def wait_stopped(self):
        deadline = time.monotonic() + 2

        while time.monotonic() < deadline:
            with self.executor._condition:
                pending = self.executor._machine.stop_pending

            if not pending:
                return

            time.sleep(0.001)

        self.fail("Stop confirmation timeout")

    def test_initial_supervision_invalid(self):
        status = self.executor.status()

        self.assertFalse(status["supervision_valid"])

        self.assertFalse(status["executor_ready"])

    def test_arm_without_watchdog_rejected(self):
        self.executor.heartbeat()

        self.assertFalse(self.executor.arm())

    def test_move_without_watchdog_rejected(self):
        self.assertFalse(self.executor.move(30, 30))

        self.motor.move.assert_not_called()

    def test_arm_with_valid_supervision(self):
        self.prepare_robot()

        self.assertEqual(
            self.executor.status()["state"],
            "READY",
        )

    def test_supervision_refresh(self):
        self.prepare_robot()

        self.clock.advance(0.03)

        self.adapter.supervise()

        self.clock.advance(0.03)

        self.assertTrue(self.executor.status()["supervision_valid"])

    def test_stale_supervision_blocks_move(self):
        self.prepare_robot()

        self.clock.advance(0.051)

        self.assertFalse(self.executor.move(30, 30))

        status = self.executor.status()

        self.assertEqual(
            status["state"],
            "FAULT",
        )

        self.assertTrue(status["watchdog_failed"])

        self.assertEqual(
            status["watchdog_error"],
            "SUPERVISION_TIMEOUT",
        )

    def test_late_cycle_cannot_hide_timeout(self):
        self.prepare_robot()

        self.clock.advance(0.06)

        self.adapter.supervise()

        self.assertFalse(self.executor.status()["supervision_valid"])

        self.assertTrue(self.executor.status()["watchdog_failed"])

    def test_watchdog_unavailable_latches_fault(self):
        self.prepare_robot()

        self.adapter.disconnect()

        self.wait_stopped()

        status = self.executor.status()

        self.assertEqual(
            status["state"],
            "FAULT",
        )

        self.assertEqual(
            status["watchdog_error"],
            "WATCHDOG_UNAVAILABLE",
        )

    def test_reset_after_watchdog_failure_rejected(self):
        self.prepare_robot()

        self.adapter.disconnect()

        self.wait_stopped()

        self.assertFalse(self.executor.reset())

    def test_rearm_after_watchdog_failure_rejected(self):
        self.prepare_robot()

        self.adapter.disconnect()

        self.wait_stopped()

        self.adapter.supervise()

        self.executor.heartbeat()

        self.assertFalse(self.executor.arm())

        self.assertFalse(self.executor.move(30, 30))

    def test_communication_fault_is_recoverable(self):
        self.prepare_robot()

        self.executor.disconnect()

        self.wait_stopped()

        self.assertTrue(self.executor.reset())

        self.assertFalse(self.executor.arm())

        self.prepare_robot()

        self.assertEqual(
            self.executor.status()["state"],
            "READY",
        )

    def test_stop_without_watchdog_allowed(self):
        self.assertTrue(self.executor.stop())

        self.wait_stopped()

        self.motor.stop.assert_called()

    def test_real_watchdog_shutdown_blocks_rearm(self):
        watchdog = Watchdog(self.adapter)

        try:
            watchdog.start()

            deadline = time.monotonic() + 1

            while not watchdog.status()["cycles"]:
                if time.monotonic() >= deadline:
                    self.fail("Watchdog startup timeout")

                time.sleep(0.001)

            self.prepare_robot()

            watchdog.stop()

            self.wait_stopped()

            self.assertFalse(self.executor.reset())

            self.assertFalse(self.executor.arm())

        finally:
            watchdog.stop()

    def test_real_watchdog_failure_blocks_reset(self):
        watchdog = Watchdog(self.adapter)

        try:
            watchdog.start()

            self.prepare_robot()

            with patch.object(
                self.adapter,
                "supervise",
                side_effect=RuntimeError("Injected watchdog failure"),
            ):
                deadline = time.monotonic() + 2

                while watchdog.status()["running"]:
                    if time.monotonic() >= deadline:
                        self.fail("Watchdog failure timeout")

                    time.sleep(0.001)

            self.wait_stopped()

            self.assertTrue(self.executor.status()["watchdog_failed"])

            self.assertFalse(self.executor.reset())

        finally:
            watchdog.stop()

    def test_invalid_supervision_timeout(self):
        for value in (
            0,
            -0.01,
            0.1,
            True,
            float("nan"),
            float("inf"),
            "invalid",
        ):
            with self.subTest(value=value):
                with self.assertRaises(ValueError):
                    GuardedExecutor(
                        motor_factory=lambda: self.motor,
                        supervision_timeout=value,
                    )


if __name__ == "__main__":
    unittest.main()

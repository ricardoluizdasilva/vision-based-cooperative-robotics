"""V404.11.4 - Integrated safety executor tests."""

import threading
import time
import unittest
from unittest.mock import MagicMock

from src.control.guarded_executor import WatchdogAdapter
from src.control.power_monitor import PowerMonitor
from src.control.safety_executor import (
    SafetyExecutor,
    SafetySupervisorAdapter,
)
from src.control.watchdog import Watchdog


class SafetyExecutorTestsFixture:
    def setUp(self):
        self.started = threading.Event()
        self.cancelled = threading.Event()

        self.flags = 0

        self.motor = MagicMock()
        self.motor.move.side_effect = self.simulated_move

        self.executor = SafetyExecutor(
            motor_factory=lambda: self.motor,
            watchdog_timeout=0.5,
            supervision_timeout=0.05,
        )

        self.executor.start()
        self.addCleanup(self.executor.close)

        self.primary = Watchdog(
            WatchdogAdapter(self.executor),
            interval_s=0.01,
        )

        self.primary.start()
        self.addCleanup(self.primary.stop)

        self.power = PowerMonitor(
            on_fault=self.executor.power_fault,
            reader=lambda: self.flags,
            interval_s=0.01,
        )

        self.power.start()
        self.addCleanup(self.power.stop)

        self.secondary = Watchdog(
            SafetySupervisorAdapter(self.executor),
            interval_s=0.01,
        )

        self.secondary.start()
        self.addCleanup(self.secondary.stop)

        deadline = time.monotonic() + 1

        while not self.executor.status()["supervision_valid"]:
            if time.monotonic() >= deadline:
                self.fail("Primary supervision unavailable")

            time.sleep(0.001)

    def simulated_move(
        self,
        left,
        right,
        duration_ms,
        *,
        cancel_event,
    ):
        self.started.set()

        result = cancel_event.wait(duration_ms / 1000)

        if result:
            self.cancelled.set()

        return not result

    def enable(self):
        self.executor.enable_safety(
            self.power,
            self.secondary,
        )

    def prepare_robot(self):
        self.enable()

        self.assertTrue(self.executor.heartbeat())

        self.assertTrue(self.executor.arm())

    def start_movement(self):
        self.assertTrue(self.executor.move(30, 30, 200))

        self.assertTrue(self.started.wait(1))

    def wait_stopped(self):
        deadline = time.monotonic() + 1

        while time.monotonic() < deadline:
            status = self.executor.status()

            if not status["stop_pending"]:
                return status

            time.sleep(0.001)

        self.fail("Stop confirmation timeout")


class SafetyExecutorTests(SafetyExecutorTestsFixture, unittest.TestCase):
    def test_arm_without_safety_rejected(self):
        self.assertFalse(self.executor.arm())

    def test_move_without_safety_rejected(self):
        self.assertFalse(self.executor.move(30, 30, 100))

    def test_stop_without_safety_allowed(self):
        self.assertTrue(self.executor.stop())

    def test_healthy_safety_allows_arm(self):
        self.prepare_robot()

        self.assertEqual(
            self.executor.status()["state"],
            "READY",
        )

    def test_healthy_safety_allows_move(self):
        self.prepare_robot()
        self.start_movement()

        self.assertTrue(self.executor.stop())

        status = self.wait_stopped()

        self.assertEqual(
            status["state"],
            "READY",
        )

    def test_power_fault_cancels_active_move(self):
        self.prepare_robot()
        self.start_movement()

        # Inject undervoltage without querying STATUS.
        self.flags = 0x50000

        self.assertTrue(self.cancelled.wait(0.15))

        status = self.wait_stopped()

        self.assertEqual(
            status["state"],
            "FAULT",
        )

        self.assertEqual(
            status["permanent_fault"],
            "POWER_FAULT: 0x50000",
        )

        self.assertFalse(self.executor.reset())
        self.assertFalse(self.executor.arm())
        self.assertFalse(self.executor.move(30, 30, 100))

    def test_power_recovery_does_not_clear_fault(self):
        self.prepare_robot()

        self.executor.power_fault("POWER_FAULT: 0x50000")

        self.wait_stopped()

        self.flags = 0

        self.assertFalse(self.executor.reset())

        self.assertEqual(
            self.executor.status()["state"],
            "FAULT",
        )

    def test_power_monitor_shutdown_blocks_operation(self):
        self.prepare_robot()
        self.start_movement()

        self.power.stop()

        # No STATUS or network requests trigger detection.
        self.assertTrue(self.cancelled.wait(0.15))

        status = self.wait_stopped()

        self.assertEqual(
            status["permanent_fault"],
            "POWER_MONITOR_UNAVAILABLE",
        )

        self.assertFalse(self.executor.reset())

    def test_secondary_supervisor_shutdown(self):
        self.prepare_robot()
        self.start_movement()

        self.secondary.stop()

        self.assertTrue(self.cancelled.wait(0.15))

        status = self.wait_stopped()

        self.assertEqual(
            status["permanent_fault"],
            "SAFETY_SUPERVISOR_UNAVAILABLE",
        )

        self.assertFalse(self.executor.reset())

    def test_primary_supervision_stall(self):
        # Replace the primary supervision operation
        # with a silent no-op.
        adapter = self.primary._executor

        self.prepare_robot()
        self.start_movement()

        adapter.supervise = lambda: None

        # No STATUS query is made before cancellation.
        self.assertTrue(self.cancelled.wait(0.15))

        status = self.wait_stopped()

        self.assertEqual(
            status["state"],
            "FAULT",
        )

        self.assertTrue(status["watchdog_failed"])

        self.assertEqual(
            status["watchdog_error"],
            "SUPERVISION_TIMEOUT",
        )

        self.assertFalse(self.executor.reset())

    def test_communication_fault_is_recoverable(self):
        self.prepare_robot()

        self.executor.disconnect()

        status = self.wait_stopped()

        self.assertEqual(
            status["state"],
            "FAULT",
        )

        self.assertIsNone(status["permanent_fault"])

        self.assertTrue(self.executor.reset())

        self.assertEqual(
            self.executor.status()["state"],
            "DISARMED",
        )

        self.assertFalse(self.executor.arm())

        self.assertTrue(self.executor.heartbeat())

        self.assertTrue(self.executor.arm())

    def test_stop_after_permanent_fault(self):
        self.prepare_robot()

        self.executor.power_fault("POWER_FAULT: 0x50000")

        self.wait_stopped()

        self.assertTrue(self.executor.stop())

        self.assertEqual(
            self.wait_stopped()["state"],
            "FAULT",
        )

    def test_primary_detects_secondary_stall(self):
        self.prepare_robot()
        self.start_movement()

        adapter = self.secondary._executor
        adapter.supervise = lambda: None

        # No STATUS request before cancellation.
        self.assertTrue(self.cancelled.wait(0.15))

        status = self.wait_stopped()

        self.assertEqual(status["state"], "FAULT")
        self.assertEqual(
            status["permanent_fault"],
            "SAFETY_SUPERVISION_TIMEOUT",
        )

        self.assertFalse(self.executor.reset())

    def test_stale_power_sample_blocks_movement(self):
        self.prepare_robot()

        # Simulate a reader that remains alive but
        # no longer produces fresh samples.
        self.executor.MAX_POWER_AGE_MS = 50

        blocked = threading.Event()
        entered = threading.Event()

        def blocked_reader():
            entered.set()
            blocked.wait(1)
            return 0

        self.power._reader = blocked_reader

        try:
            self.assertTrue(entered.wait(0.5))

            time.sleep(0.08)

            self.assertFalse(self.executor.move(30, 30, 100))

            status = self.executor.status()

            self.assertEqual(status["state"], "FAULT")
            self.assertEqual(
                status["permanent_fault"],
                "POWER_SUPERVISION_TIMEOUT",
            )

            self.assertFalse(self.executor.reset())

        finally:
            blocked.set()

    def test_stale_power_sample_cancels_active_move(self):
        self.prepare_robot()
        self.executor.MAX_POWER_AGE_MS = 50

        self.start_movement()

        blocked = threading.Event()
        entered = threading.Event()

        def blocked_reader():
            entered.set()
            blocked.wait(1)
            return 0

        self.power._reader = blocked_reader

        try:
            self.assertTrue(entered.wait(0.5))

            # Cancellation must not depend on STATUS.
            self.assertTrue(self.cancelled.wait(0.15))

            status = self.wait_stopped()

            self.assertEqual(status["state"], "FAULT")
            self.assertEqual(
                status["permanent_fault"],
                "POWER_SUPERVISION_TIMEOUT",
            )

            self.assertFalse(self.executor.reset())

        finally:
            blocked.set()

    def test_power_sample_age_available(self):
        self.prepare_robot()

        status = self.executor.status()
        age = status["power_monitor"]["sample_age_ms"]

        self.assertIsNotNone(age)
        self.assertGreaterEqual(age, 0)
        self.assertLess(age, 250)


if __name__ == "__main__":
    unittest.main()

"""V404.6 - Integrated watchdog experiments.

Real executor, state machine, motor controller,
threads and monotonic clock.

GPIO and PWM are simulated.
No physical motor operations.
"""

import threading
import time
import unittest
from unittest.mock import MagicMock, patch

from src.control.executor import LocalExecutor
from src.control.states import State
from src.control.watchdog import Watchdog
from src.hardware.motors import MotorController


class ObservedGPIO:
    """Simulated GPIO with observable PWM activity."""

    def __init__(self):
        self.gpio = MagicMock()

        self.gpio.LOW = 0
        self.gpio.HIGH = 1

        self.gpio.input.return_value = 0

        self.gpio.PWM.side_effect = self.create_pwm

        self.lock = threading.Lock()

        self.active_pins = set()

        self.started = threading.Event()
        self.stopped = threading.Event()

        self.started_ns = None
        self.stopped_ns = None

    def create_pwm(self, pin, frequency):
        pwm = MagicMock()

        pwm.ChangeDutyCycle.side_effect = lambda duty: self.record_pwm(pin, duty)

        return pwm

    def record_pwm(self, pin, duty):
        with self.lock:
            was_active = bool(self.active_pins)

            if duty > 0:
                self.active_pins.add(pin)

                if len(self.active_pins) == 4:
                    self.started_ns = time.monotonic_ns()
                    self.started.set()

            else:
                self.active_pins.discard(pin)

                if was_active and not self.active_pins:
                    self.stopped_ns = time.monotonic_ns()
                    self.stopped.set()

    def is_active(self):
        with self.lock:
            return bool(self.active_pins)


class WatchdogIntegrationTests(unittest.TestCase):
    """Integrated temporal and concurrency tests."""

    WATCHDOG_TIMEOUT = 0.5
    SUPERVISION_INTERVAL = 0.01

    def setUp(self):
        self.observed = ObservedGPIO()

        self.executor = LocalExecutor(
            motor_factory=self.motor_factory,
            watchdog_timeout=self.WATCHDOG_TIMEOUT,
        )

        self.executor.start()

        self.watchdog = Watchdog(
            executor=self.executor,
            interval_s=self.SUPERVISION_INTERVAL,
        )

        self.watchdog.start()

    def motor_factory(self):
        return MotorController(gpio=self.observed.gpio)

    def tearDown(self):
        try:
            self.watchdog.stop()
        finally:
            self.executor.close()

    def passive_snapshot(self):
        """Read state without triggering supervision."""

        with self.executor._condition:
            machine = self.executor._machine

            return {
                "state": machine.state,
                "stop_pending": machine.stop_pending,
                "stop_requested": machine.stop_requested,
                "fault_reason": machine.fault_reason,
                "last_heartbeat": machine.last_heartbeat,
                "move_deadline": machine.move_deadline,
            }

    def wait_for(self, predicate, timeout=2):
        deadline = time.monotonic() + timeout

        while time.monotonic() < deadline:
            if predicate():
                return

            time.sleep(0.001)

        self.fail("Timeout waiting for condition")

    def prepare_robot(self):
        self.assertTrue(self.executor.heartbeat())
        self.assertTrue(self.executor.arm())

    def wait_until_stopped(self):
        self.wait_for(lambda: not self.passive_snapshot()["stop_pending"])

        self.assertFalse(self.observed.is_active())

    def wait_for_fault(self):
        self.wait_for(lambda: self.passive_snapshot()["state"] == State.FAULT)

        self.wait_until_stopped()

    # ==================================================
    # EXP-WD-01 - REGULAR HEARTBEATS
    # ==================================================

    def test_01_regular_heartbeats(self):
        self.prepare_robot()

        for _ in range(5):
            time.sleep(0.2)

            self.assertTrue(self.executor.heartbeat())

            self.assertEqual(
                self.passive_snapshot()["state"],
                State.READY,
            )

        self.assertFalse(self.observed.is_active())

        print("\nEXP-WD-01: No false timeout during regular heartbeats")

    # ==================================================
    # EXP-WD-02 - AUTOMATIC TIMEOUT
    # ==================================================

    def test_02_automatic_timeout(self):
        self.prepare_robot()

        # No heartbeat, status or supervise calls
        # while waiting for the watchdog.

        self.wait_for_fault()

        snapshot = self.passive_snapshot()

        self.assertEqual(
            snapshot["fault_reason"],
            "WATCHDOG_TIMEOUT",
        )

        self.assertFalse(self.executor.arm())

        self.assertFalse(self.executor.move(30, 30))

        print("\nEXP-WD-02: Automatic watchdog timeout")

    # ==================================================
    # EXP-WD-03 - TIMEOUT DURING MOVEMENT
    # ==================================================

    def test_03_timeout_during_movement(self):
        self.prepare_robot()

        # Start movement shortly before heartbeat expiry.
        time.sleep(0.38)

        self.assertTrue(self.executor.move(30, 30, 200))

        self.assertTrue(self.observed.started.wait(1))

        self.wait_for_fault()

        self.assertTrue(self.observed.stopped.is_set())

        self.assertEqual(
            self.passive_snapshot()["fault_reason"],
            "WATCHDOG_TIMEOUT",
        )

        active_ms = (self.observed.stopped_ns - self.observed.started_ns) / 1_000_000

        self.assertLess(active_ms, 200)

        print(f"\nEXP-WD-03: PWM active for {active_ms:.3f} ms before timeout stop")

    # ==================================================
    # EXP-WD-04 - MOVEMENT DEADLINE
    # ==================================================

    def test_04_movement_deadline(self):
        self.prepare_robot()

        self.assertTrue(self.executor.move(30, 30, 100))

        self.assertTrue(self.observed.started.wait(1))

        self.assertTrue(self.observed.stopped.wait(1))

        self.wait_until_stopped()

        self.assertEqual(
            self.passive_snapshot()["state"],
            State.READY,
        )

        active_ms = (self.observed.stopped_ns - self.observed.started_ns) / 1_000_000

        self.assertLessEqual(active_ms, 130)

        print(f"\nEXP-WD-04: Requested 100 ms; simulated PWM active {active_ms:.3f} ms")

    # ==================================================
    # EXP-WD-05 - WATCHDOG FAILURE
    # ==================================================

    def test_05_watchdog_failure(self):
        self.prepare_robot()

        with patch.object(
            self.executor,
            "supervise",
            side_effect=RuntimeError("Injected watchdog failure"),
        ):
            self.wait_for(lambda: not self.watchdog.status()["running"])

            self.wait_for_fault()

        self.assertIsNotNone(self.watchdog.status()["last_error"])

        self.assertFalse(self.executor.move(30, 30))

        self.assertFalse(self.executor.arm())

        print("\nEXP-WD-05: Watchdog failure latched")

    # ==================================================
    # EXP-WD-06 - TIMEOUT DETECTION LATENCY
    # ==================================================

    def test_06_timeout_detection_latency(self):
        self.prepare_robot()

        observed_fault = threading.Event()
        timestamps = {}

        machine = self.executor._machine
        original_fault = machine.fault

        def record_fault(reason):
            if reason == "WATCHDOG_TIMEOUT":
                timestamps.setdefault(
                    "fault",
                    time.monotonic(),
                )

            original_fault(reason)

            if reason == "WATCHDOG_TIMEOUT":
                observed_fault.set()

        with self.executor._condition:
            expected_deadline = machine.last_heartbeat + self.WATCHDOG_TIMEOUT

            fault_patch = patch.object(
                machine,
                "fault",
                side_effect=record_fault,
            )

            fault_patch.start()

        try:
            self.assertTrue(observed_fault.wait(2))

            self.wait_for_fault()

        finally:
            with self.executor._condition:
                fault_patch.stop()

        latency_ms = (timestamps["fault"] - expected_deadline) * 1000

        self.assertGreaterEqual(
            latency_ms,
            0,
        )

        self.assertLessEqual(
            latency_ms,
            50,
        )

        print(f"\nEXP-WD-06: Timeout detection latency {latency_ms:.6f} ms")

    # ==================================================
    # EXP-WD-07 - INTEGRATED CANCELLATION LATENCY
    # ==================================================

    def test_07_integrated_stop_latency(self):
        self.prepare_robot()

        self.assertTrue(self.executor.move(30, 30, 200))

        self.assertTrue(self.observed.started.wait(1))

        time.sleep(0.03)

        requested_ns = time.monotonic_ns()

        self.assertTrue(self.executor.stop())

        self.assertTrue(self.observed.stopped.wait(1))

        self.wait_until_stopped()

        latency_ms = (self.observed.stopped_ns - requested_ns) / 1_000_000

        self.assertGreaterEqual(
            latency_ms,
            0,
        )

        self.assertLessEqual(
            latency_ms,
            20,
        )

        print(f"\nEXP-WD-07: Integrated STOP latency {latency_ms:.6f} ms")

    # ==================================================
    # EXP-WD-08 - CONCURRENT COMMANDS
    # ==================================================

    def test_08_concurrent_commands(self):
        self.prepare_robot()

        self.assertTrue(self.executor.move(30, 30, 200))

        self.assertTrue(self.observed.started.wait(1))

        barrier = threading.Barrier(3)

        results = {}
        errors = []

        def heartbeat_worker():
            try:
                barrier.wait(timeout=1)

                results["heartbeat"] = self.executor.heartbeat()

            except Exception as exc:
                errors.append(str(exc))

        def move_worker():
            try:
                barrier.wait(timeout=1)

                results["move"] = self.executor.move(-30, 30, 200)

            except Exception as exc:
                errors.append(str(exc))

        workers = [
            threading.Thread(target=heartbeat_worker),
            threading.Thread(target=move_worker),
        ]

        for worker in workers:
            worker.start()

        barrier.wait(timeout=1)

        for worker in workers:
            worker.join(timeout=1)

            self.assertFalse(worker.is_alive())

        self.assertFalse(errors)

        self.assertTrue(results["heartbeat"])
        self.assertFalse(results["move"])

        self.assertTrue(self.executor.stop())

        self.wait_until_stopped()

        self.assertEqual(
            self.passive_snapshot()["state"],
            State.READY,
        )

        print(
            "\nEXP-WD-08: Concurrent heartbeat accepted; "
            "second MOVE rejected; STOP completed"
        )

    # ==================================================
    # EXP-WD-09 - INTEGRATED SHUTDOWN
    # ==================================================

    def test_09_integrated_shutdown(self):
        self.prepare_robot()

        self.assertTrue(self.executor.move(30, 30, 200))

        self.assertTrue(self.observed.started.wait(1))

        self.watchdog.stop()

        self.executor.close()

        self.assertFalse(self.watchdog.status()["running"])

        self.assertFalse(self.executor._worker.is_alive())

        self.assertFalse(self.observed.is_active())

        self.assertFalse(self.executor.move(30, 30))

        print("\nEXP-WD-09: All worker threads terminated")


if __name__ == "__main__":
    unittest.main()

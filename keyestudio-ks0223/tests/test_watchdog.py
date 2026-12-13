"""V404.5 - Periodic watchdog tests.

Real supervision threads.
Simulated executor.
No GPIO operations.
"""

import threading
import time
import unittest
from unittest.mock import MagicMock

from src.control.watchdog import Watchdog


class WatchdogTests(unittest.TestCase):
    def setUp(self):
        self.executor = MagicMock()

        self.watchdog = Watchdog(
            executor=self.executor,
            interval_s=0.01,
        )

    def tearDown(self):
        self.watchdog.stop()

    def wait_for(self, predicate, timeout=2):
        deadline = time.monotonic() + timeout

        while time.monotonic() < deadline:
            if predicate():
                return

            time.sleep(0.005)

        self.fail("Timeout waiting for condition")

    def test_initial_state(self):
        status = self.watchdog.status()

        self.assertFalse(status["running"])
        self.assertEqual(status["cycles"], 0)
        self.assertIsNone(status["last_error"])

    def test_default_interval(self):
        watchdog = Watchdog(self.executor)

        self.assertEqual(
            watchdog.status()["interval_ms"],
            10,
        )

    def test_invalid_interval(self):
        for value in (
            0,
            -0.01,
            0.02,
            True,
            float("nan"),
            float("inf"),
            "invalid",
        ):
            with self.subTest(value=value):
                with self.assertRaises(ValueError):
                    Watchdog(
                        self.executor,
                        interval_s=value,
                    )

    def test_start(self):
        self.watchdog.start()

        self.assertTrue(self.watchdog.status()["running"])

    def test_periodic_supervision(self):
        self.watchdog.start()

        self.wait_for(lambda: self.executor.supervise.call_count >= 5)

        self.assertGreaterEqual(
            self.executor.supervise.call_count,
            5,
        )

    def test_supervision_runs_in_separate_thread(self):
        observed_threads = []
        called = threading.Event()

        def supervise():
            observed_threads.append(threading.current_thread())

            called.set()

        self.executor.supervise.side_effect = supervise

        self.watchdog.start()

        self.assertTrue(called.wait(1))

        self.assertIsNot(
            observed_threads[0],
            threading.current_thread(),
        )

    def test_stop_disconnects_executor(self):
        self.watchdog.start()

        self.watchdog.stop()

        self.executor.disconnect.assert_called()

        self.assertFalse(self.watchdog.status()["running"])

    def test_stop_terminates_thread(self):
        self.watchdog.start()

        self.watchdog.stop()

        self.assertFalse(self.watchdog._thread.is_alive())

    def test_no_supervision_after_stop(self):
        self.watchdog.start()

        self.watchdog.stop()

        count = self.executor.supervise.call_count

        time.sleep(0.03)

        self.assertEqual(
            self.executor.supervise.call_count,
            count,
        )

    def test_duplicate_start_rejected(self):
        self.watchdog.start()

        with self.assertRaises(RuntimeError):
            self.watchdog.start()

    def test_restart_rejected(self):
        self.watchdog.start()
        self.watchdog.stop()

        with self.assertRaises(RuntimeError):
            self.watchdog.start()

    def test_supervision_failure_disconnects(self):
        trigger_failure = threading.Event()

        def supervise():
            if trigger_failure.is_set():
                raise RuntimeError("Simulated supervision failure")

        self.executor.supervise.side_effect = supervise

        self.watchdog.start()

        trigger_failure.set()

        self.wait_for(lambda: not self.watchdog.status()["running"])

        self.executor.disconnect.assert_called()

        self.assertIn(
            "Simulated supervision failure",
            self.watchdog.status()["last_error"],
        )

    def test_supervision_overrun(self):
        def slow_supervision():
            time.sleep(0.025)

        self.executor.supervise.side_effect = slow_supervision

        self.watchdog.start()

        self.wait_for(lambda: self.watchdog.status()["overruns"] >= 1)

        self.assertGreaterEqual(
            self.watchdog.status()["max_cycle_ms"],
            10,
        )

    def test_diagnostics(self):
        self.watchdog.start()

        self.wait_for(lambda: self.watchdog.status()["cycles"] >= 3)

        status = self.watchdog.status()

        self.assertTrue(status["running"])
        self.assertEqual(status["interval_ms"], 10)
        self.assertGreaterEqual(status["cycles"], 3)
        self.assertGreaterEqual(
            status["max_cycle_ms"],
            0,
        )
        self.assertIsNone(status["last_error"])

    def test_context_manager(self):
        with self.watchdog:
            self.assertTrue(self.watchdog.status()["running"])

        self.assertFalse(self.watchdog.status()["running"])

        self.executor.disconnect.assert_called()


if __name__ == "__main__":
    unittest.main()

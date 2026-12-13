"""V404.10.1 - Stale supervision during movement."""

import threading
import time
import unittest
from unittest.mock import MagicMock

from src.control.guarded_executor import (
    GuardedExecutor,
)


class ActiveSupervisionTests(unittest.TestCase):
    def test_stale_supervision_cancels_active_move(self):
        started = threading.Event()
        cancelled = threading.Event()

        motor = MagicMock()

        def move(
            left,
            right,
            duration_ms,
            *,
            cancel_event,
        ):
            started.set()

            result = cancel_event.wait(duration_ms / 1000)

            if result:
                cancelled.set()

            return not result

        motor.move.side_effect = move

        executor = GuardedExecutor(
            motor_factory=lambda: motor,
            supervision_timeout=0.05,
        )

        executor.start()

        try:
            executor.watchdog_cycle()

            self.assertTrue(executor.heartbeat())
            self.assertTrue(executor.arm())

            self.assertTrue(executor.move(30, 30, 200))

            self.assertTrue(started.wait(1))

            # No supervision refresh.
            time.sleep(0.06)

            # This call detects stale supervision.
            status = executor.status()

            self.assertTrue(status["watchdog_failed"])

            self.assertEqual(
                status["watchdog_error"],
                "SUPERVISION_TIMEOUT",
            )

            self.assertTrue(cancelled.wait(1))

            deadline = time.monotonic() + 1

            while executor.status()["stop_pending"]:
                if time.monotonic() >= deadline:
                    self.fail("Stop confirmation timeout")

                time.sleep(0.001)

            self.assertEqual(
                executor.status()["state"],
                "FAULT",
            )

            self.assertFalse(executor.reset())
            self.assertFalse(executor.arm())
            self.assertFalse(executor.move(30, 30))

            motor.stop.assert_called()

        finally:
            executor.close()


if __name__ == "__main__":
    unittest.main()

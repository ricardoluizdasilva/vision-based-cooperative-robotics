"""V414.3 - Executor status consistency.

Mock objects only. No physical hardware access.
"""

import unittest

from unittest.mock import patch

from src.control.executor import LocalExecutor


class ExecutorStatusConsistencyTests(
    unittest.TestCase
):

    def setUp(self):

        def forbidden_motor_factory():

            raise RuntimeError(
                "HARDWARE_ACCESS_FORBIDDEN"
            )

        self.executor = LocalExecutor(
            motor_factory=forbidden_motor_factory
        )

    def test_01_refresh_precedes_snapshot(self):

        events = []

        def refresh():
            events.append("REFRESH")

        def snapshot():

            events.append("SNAPSHOT")

            return {"state": "DISARMED"}

        with patch.object(
            self.executor,
            "_refresh_locked",
            side_effect=refresh,
        ), patch.object(
            self.executor._machine,
            "snapshot",
            side_effect=snapshot,
        ):

            result = self.executor.status()

        self.assertEqual(
            events,
            ["REFRESH", "SNAPSHOT"],
        )

        self.assertEqual(
            result["state"],
            "DISARMED",
        )

    def test_02_fault_visible_in_same_snapshot(self):

        state = {
            "state": "READY",
            "stop_pending": False,
        }

        def refresh():

            state["state"] = "FAULT"
            state["stop_pending"] = True

        def snapshot():
            return dict(state)

        with patch.object(
            self.executor,
            "_refresh_locked",
            side_effect=refresh,
        ), patch.object(
            self.executor._machine,
            "snapshot",
            side_effect=snapshot,
        ):

            result = self.executor.status()

        self.assertEqual(
            result["state"],
            "FAULT",
        )

        self.assertTrue(
            result["stop_pending"]
        )

    def test_03_hardware_not_initialized(self):

        state = self.executor.status()

        self.assertFalse(
            state["executor_ready"]
        )


if __name__ == "__main__":
    unittest.main()

"""V415.1 - Physical adapter diagnostic validation.

No GPIO initialization or motor actuation.
"""

import unittest

from unittest.mock import patch

from src.control.safety_executor import (
    SafetyExecutor,
)

from src.communication.physical_bench_adapter import (
    PhysicalBenchAdapter,
)


def forbidden_factory():

    raise RuntimeError(
        "HARDWARE_INITIALIZATION_FORBIDDEN"
    )


class PhysicalDiagnosticTests(unittest.TestCase):

    def setUp(self):

        self.executor = SafetyExecutor(
            motor_factory=forbidden_factory
        )

        self.adapter = PhysicalBenchAdapter(
            self.executor
        )

    def test_01_execution_mode(self):

        state = self.adapter.status()

        self.assertEqual(
            state["mode"],
            "PHYSICAL_BENCH_DIAGNOSTIC",
        )

        self.assertIs(
            state["simulated"], False
        )

        self.assertIs(
            state["physical_motion_enabled"], False
        )

        self.assertIs(
            state["navigation_authorized"], False
        )

    def test_02_arm_blocked(self):

        with patch.object(
            self.executor, "arm"
        ) as arm:

            self.assertFalse(
                self.adapter.arm()
            )

            arm.assert_not_called()

    def test_03_move_blocked(self):

        with patch.object(
            self.executor, "move"
        ) as move:

            for left, right in (
                (30, 30),
                (-30, 30),
                (30, -30),
            ):

                self.assertFalse(
                    self.adapter.move(
                        left, right, 100
                    )
                )

            move.assert_not_called()

    def test_04_reset_blocked(self):

        with patch.object(
            self.executor, "reset"
        ) as reset:

            self.assertFalse(
                self.adapter.reset()
            )

            reset.assert_not_called()

    def test_05_uninitialized_executor(self):

        state = self.adapter.status()

        self.assertFalse(
            state["executor_ready"]
        )

        self.assertFalse(
            state["healthy"]
        )

    def test_06_stop_forwarded(self):

        with patch.object(
            self.executor,
            "stop",
            return_value=True,
        ) as stop:

            self.assertTrue(
                self.adapter.stop()
            )

            stop.assert_called_once()

    def test_07_disconnect_forwarded(self):

        with patch.object(
            self.executor,
            "disconnect",
        ) as disconnect:

            self.adapter.disconnect()

            disconnect.assert_called_once()

    def test_08_invalid_executor(self):

        with self.assertRaises(TypeError):

            PhysicalBenchAdapter(object())


if __name__ == "__main__":
    unittest.main()

"""V404.11.11 - Movement timing telemetry tests."""

import threading
import unittest

from scripts.run_robot_server import SimulatedGPIO
from src.hardware.motors import MotorController
from src.movement_trace import MovementTrace


class MovementTraceTests(unittest.TestCase):
    def setUp(self):
        self.trace = MovementTrace(
            left=30,
            right=30,
            duration_ms=100,
        )

    def test_event_compatibility(self):
        self.assertIsInstance(
            self.trace,
            threading.Event,
        )

    def test_initial_state(self):
        self.assertFalse(self.trace.is_set())

        self.assertIsNone(self.trace.cancel_requested_ns)

        self.assertIsNone(self.trace.pwm_first_on_ns)

    def test_cancel_request(self):
        self.trace.request_cancel("EXPLICIT_STOP")

        self.assertTrue(self.trace.is_set())

        self.assertEqual(
            self.trace.cancel_reason,
            "EXPLICIT_STOP",
        )

        self.assertIsNotNone(self.trace.cancel_requested_ns)

    def test_first_cancel_preserved(self):
        self.trace.request_cancel("EXPLICIT_STOP")

        first = self.trace.cancel_requested_ns

        self.trace.request_cancel("COMMUNICATION_LOST")

        self.assertEqual(
            self.trace.cancel_requested_ns,
            first,
        )

        self.assertEqual(
            self.trace.cancel_reason,
            "EXPLICIT_STOP",
        )

    def test_elapsed_ms(self):
        self.assertEqual(
            MovementTrace.elapsed_ms(
                1_000_000,
                4_000_000,
            ),
            3.0,
        )

    def test_missing_timestamp(self):
        self.assertIsNone(
            MovementTrace.elapsed_ms(
                None,
                4_000_000,
            )
        )

    def test_completed_simulated_movement(self):
        with MotorController(gpio=SimulatedGPIO()) as controller:
            completed = controller.move(
                30,
                30,
                100,
                cancel_event=self.trace,
            )

            self.assertTrue(completed)

        report = self.trace.report()

        self.assertIsNotNone(report["pwm_first_on_ns"])

        self.assertIsNotNone(report["pwm_all_zero_ns"])

        self.assertGreater(
            report["pwm_active_interval_ms"],
            0,
        )

        self.assertGreaterEqual(
            report["pwm_all_zero_ns"],
            report["pwm_first_on_ns"],
        )

        self.assertGreaterEqual(
            report["stop_completed_ns"],
            report["pwm_all_zero_ns"],
        )

    def test_cancel_before_activation(self):
        self.trace.request_cancel("EXPLICIT_STOP")

        with MotorController(gpio=SimulatedGPIO()) as controller:
            completed = controller.move(
                30,
                30,
                100,
                cancel_event=self.trace,
            )

            self.assertFalse(completed)

        report = self.trace.report()

        self.assertIsNone(report["pwm_first_on_ns"])

        self.assertIsNone(report["pwm_all_zero_ns"])

        self.assertIsNotNone(report["stop_completed_ns"])


if __name__ == "__main__":
    unittest.main()

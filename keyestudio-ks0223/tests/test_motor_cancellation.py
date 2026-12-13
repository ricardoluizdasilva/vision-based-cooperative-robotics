"""V404 - Interruptible motor controller tests."""

import threading
import unittest
from unittest.mock import MagicMock, patch

from src.hardware.motors import MotorController


class MotorCancellationTests(unittest.TestCase):
    """Validate motor cancellation and thread ownership."""

    def setUp(self):
        self.gpio = MagicMock()

        self.gpio.LOW = 0
        self.gpio.HIGH = 1

        self.gpio.input.return_value = 0

        self.gpio.PWM.side_effect = lambda *args: MagicMock()

        self.controller = MotorController(gpio=self.gpio)

        self.controller.initialize()

        self.event = threading.Event()

        self.gpio.output.reset_mock()

        for pwm in self.controller.pwm_channels.values():
            pwm.reset_mock()

    def tearDown(self):
        self.controller.close()

    # ==================================================
    # AUXILIARY ASSERTIONS
    # ==================================================

    def assert_no_activation(self):
        """Confirm no positive PWM was requested."""

        for pwm in self.controller.pwm_channels.values():
            for call in pwm.ChangeDutyCycle.call_args_list:
                self.assertEqual(call.args[0], 0)

    def assert_stopped(self):
        """Confirm the final requested stopped state."""

        for pwm in self.controller.pwm_channels.values():
            pwm.ChangeDutyCycle.assert_called_with(0)

        for pin in self.controller.configured_pins:
            calls = [
                call for call in self.gpio.output.call_args_list if call.args[0] == pin
            ]

            self.assertTrue(calls)
            self.assertEqual(calls[-1].args[1], 0)

    # ==================================================
    # MOVEMENT COMPLETION
    # ==================================================

    def test_completed_movement(self):
        result = self.controller.forward(
            speed=30,
            duration_ms=50,
            cancel_event=self.event,
        )

        self.assertTrue(result)

        for pwm in self.controller.pwm_channels.values():
            pwm.ChangeDutyCycle.assert_any_call(30)

        self.assert_stopped()

    # ==================================================
    # CANCELLATION TESTS
    # ==================================================

    def test_cancel_before_move(self):
        self.event.set()

        result = self.controller.forward(
            cancel_event=self.event,
        )

        self.assertFalse(result)
        self.assert_no_activation()
        self.assert_stopped()

    def test_cancel_during_dead_time(self):
        def cancel_wait(timeout=None):
            self.event.set()
            return True

        with patch.object(
            self.event,
            "wait",
            side_effect=cancel_wait,
        ):
            result = self.controller.forward(
                cancel_event=self.event,
            )

        self.assertFalse(result)
        self.assert_no_activation()
        self.assert_stopped()

    def test_cancel_during_direction_setup(self):
        original = self.controller._set_direction

        def cancel_direction(name, speed):
            original(name, speed)
            self.event.set()

        with patch.object(
            self.controller,
            "_set_direction",
            side_effect=cancel_direction,
        ):
            result = self.controller.forward(
                cancel_event=self.event,
            )

        self.assertFalse(result)
        self.assert_no_activation()
        self.assert_stopped()

    def test_cancel_during_pwm_activation(self):
        first_pwm = self.controller.pwm_channels["M1"]

        def cancel_pwm(duty):
            if duty > 0:
                self.event.set()

        first_pwm.ChangeDutyCycle.side_effect = cancel_pwm

        result = self.controller.forward(
            cancel_event=self.event,
        )

        self.assertFalse(result)

        first_pwm.ChangeDutyCycle.assert_any_call(30)

        for name in ("M2", "M3", "M4"):
            pwm = self.controller.pwm_channels[name]

            for call in pwm.ChangeDutyCycle.call_args_list:
                self.assertEqual(call.args[0], 0)

        self.assert_stopped()

    def test_cancel_during_movement_wait(self):
        def complete_dead_time(seconds, event):
            return False

        def cancel_movement(seconds, event):
            self.event.set()
            return True

        with patch.object(
            self.controller,
            "_wait_interruptibly",
            side_effect=[False, True],
        ) as wait_mock:

            def wait_sequence(seconds, event):
                if wait_mock.call_count == 1:
                    return complete_dead_time(
                        seconds,
                        event,
                    )

                return cancel_movement(
                    seconds,
                    event,
                )

            wait_mock.side_effect = wait_sequence

            result = self.controller.forward(
                cancel_event=self.event,
            )

        self.assertFalse(result)

        for pwm in self.controller.pwm_channels.values():
            pwm.ChangeDutyCycle.assert_any_call(30)

        self.assert_stopped()

    def test_cancel_event_is_not_cleared(self):
        self.event.set()

        self.controller.forward(
            cancel_event=self.event,
        )

        self.assertTrue(self.event.is_set())

    def test_invalid_cancel_event(self):
        with self.assertRaises(TypeError):
            self.controller.forward(
                cancel_event="invalid",
            )

        self.assert_no_activation()

    # ==================================================
    # THREAD OWNERSHIP TESTS
    # ==================================================

    def test_foreign_thread_cannot_move(self):
        errors = []

        def foreign_move():
            try:
                self.controller.forward()
            except Exception as exc:
                errors.append(exc)

        worker = threading.Thread(target=foreign_move)

        worker.start()
        worker.join(timeout=1)

        self.assertFalse(worker.is_alive())
        self.assertEqual(len(errors), 1)
        self.assertIsInstance(errors[0], RuntimeError)
        self.assert_no_activation()

    def test_foreign_thread_cannot_stop(self):
        errors = []

        def foreign_stop():
            try:
                self.controller.stop()
            except Exception as exc:
                errors.append(exc)

        worker = threading.Thread(target=foreign_stop)

        worker.start()
        worker.join(timeout=1)

        self.assertFalse(worker.is_alive())
        self.assertEqual(len(errors), 1)
        self.assertIsInstance(errors[0], RuntimeError)

        self.gpio.output.assert_not_called()

    def test_foreign_thread_cannot_close(self):
        errors = []

        def foreign_close():
            try:
                self.controller.close()
            except Exception as exc:
                errors.append(exc)

        worker = threading.Thread(target=foreign_close)

        worker.start()
        worker.join(timeout=1)

        self.assertFalse(worker.is_alive())
        self.assertEqual(len(errors), 1)
        self.assertIsInstance(errors[0], RuntimeError)
        self.assertFalse(self.controller.closed)

    # ==================================================
    # FAILURE HANDLING
    # ==================================================

    def test_pwm_failure_requests_stop(self):
        pwm = self.controller.pwm_channels["M2"]

        def fail_activation(duty):
            if duty > 0:
                raise RuntimeError("Simulated PWM failure")

        pwm.ChangeDutyCycle.side_effect = fail_activation

        with self.assertRaises(RuntimeError):
            self.controller.forward(
                cancel_event=self.event,
            )

        self.assertTrue(self.controller.faulted)
        self.assert_stopped()

        with self.assertRaises(RuntimeError):
            self.controller.forward()


if __name__ == "__main__":
    unittest.main()

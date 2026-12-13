"""V403 - Motor controller unit tests."""

import unittest
from unittest.mock import MagicMock, patch

from src.hardware.motors import MotorController


class MotorControllerTest(unittest.TestCase):
    def setUp(self):
        self.gpio = MagicMock()

        self.gpio.LOW = 0
        self.gpio.HIGH = 1

        self.gpio.input.return_value = 0

        self.gpio.PWM.side_effect = lambda *args: MagicMock()

        self.controller = MotorController(gpio=self.gpio)

        self.controller.initialize()

        self.gpio.output.reset_mock()

        for pwm in self.controller.pwm_channels.values():
            pwm.reset_mock()

        self.sleep_patch = patch("src.hardware.motors.time.sleep")

        self.sleep_patch.start()

    def tearDown(self):
        self.sleep_patch.stop()
        self.controller.close()

    def test_initialization(self):
        self.assertTrue(self.controller.initialized)

        self.assertEqual(
            len(self.controller.pwm_channels),
            4,
        )

        self.assertEqual(
            len(self.controller.configured_pins),
            12,
        )

    def assert_directions(self, expected):
        for pin, value in expected.items():
            self.gpio.output.assert_any_call(
                pin,
                value,
            )

    def test_forward(self):
        self.controller.forward()

        self.assert_directions(
            {
                22: 1,
                23: 0,
                20: 0,
                21: 1,
                24: 1,
                25: 0,
                26: 0,
                27: 1,
            }
        )

    def test_backward(self):
        self.controller.backward()

        self.assert_directions(
            {
                22: 0,
                23: 1,
                20: 1,
                21: 0,
                24: 0,
                25: 1,
                26: 1,
                27: 0,
            }
        )

    def test_turn_left(self):
        self.controller.turn_left()

        self.assert_directions(
            {
                22: 0,
                20: 1,
                24: 1,
                26: 0,
            }
        )

        self.gpio.output.assert_any_call(23, 1)
        self.gpio.output.assert_any_call(27, 1)

    def test_turn_right(self):
        self.controller.turn_right()

        self.assert_directions(
            {
                22: 1,
                21: 1,
                25: 1,
                26: 1,
            }
        )

    def test_pwm_activation(self):
        self.controller.forward(speed=25)

        for pwm in self.controller.pwm_channels.values():
            pwm.ChangeDutyCycle.assert_any_call(25)
            pwm.ChangeDutyCycle.assert_called_with(0)

    def test_stop(self):
        self.controller.stop()

        for pwm in self.controller.pwm_channels.values():
            pwm.ChangeDutyCycle.assert_called_with(0)

        for pin in self.controller.configured_pins:
            self.gpio.output.assert_any_call(pin, 0)

    def test_invalid_speed(self):
        with self.assertRaises(ValueError):
            self.controller.forward(speed=31)

    def test_invalid_negative_speed(self):
        with self.assertRaises(ValueError):
            self.controller.forward(speed=-10)

    def test_invalid_duration(self):
        with self.assertRaises(ValueError):
            self.controller.forward(duration_ms=201)

    def test_zero_duration(self):
        with self.assertRaises(ValueError):
            self.controller.forward(duration_ms=0)

    def test_invalid_nan_speed(self):
        with self.assertRaises(ValueError):
            self.controller.forward(speed=float("nan"))

    def test_stop_after_interruption(self):
        with patch(
            "src.hardware.motors.time.sleep",
            side_effect=[None, KeyboardInterrupt],
        ):
            with self.assertRaises(KeyboardInterrupt):
                self.controller.forward()

        for pwm in self.controller.pwm_channels.values():
            pwm.ChangeDutyCycle.assert_called_with(0)

        self.assertTrue(self.controller.faulted)

    def test_closed_controller(self):
        self.controller.close()

        with self.assertRaises(RuntimeError):
            self.controller.forward()


if __name__ == "__main__":
    unittest.main()

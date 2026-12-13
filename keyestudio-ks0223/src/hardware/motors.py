"""
Keyestudio KS0223 Motor Controller.

V404.2 - Interruptible hardware abstraction layer.

Features:
    - External YAML configuration.
    - BCM GPIO numbering.
    - Motor polarity normalization.
    - Differential drive control.
    - Bounded PWM duty cycle.
    - Bounded movement duration.
    - Interruptible movements.
    - Single-thread GPIO ownership.
    - Cancellation through threading.Event.
    - Motor stop on execution errors.
    - Context manager support.
    - GPIO dependency injection for unit testing.
"""

import math
import threading
import time
from pathlib import Path

import yaml

from src.movement_trace import MovementTrace

PROJECT_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_CONFIG = PROJECT_ROOT / "config" / "gpio.yaml"


class MotorController:
    """Control the four KS0223 motors."""

    LEFT_MOTORS = ("M1", "M2")
    RIGHT_MOTORS = ("M3", "M4")

    MAX_DUTY = 30
    MAX_DURATION_MS = 200
    DEAD_TIME_S = 0.02

    def __init__(
        self,
        config_path=DEFAULT_CONFIG,
        gpio=None,
    ):
        """Create a motor controller instance."""

        if gpio is None:
            import RPi.GPIO as GPIO

            gpio = GPIO

        self.gpio = gpio
        self.config_path = Path(config_path)

        self.pwm_channels = {}
        self._movement_trace = None
        self.configured_pins = []

        self.initialized = False
        self.closed = False
        self.faulted = False

        # Only the thread that creates the controller
        # may perform GPIO operations.
        self._owner_thread = threading.current_thread()

        self.config = self._load_config()
        self.motors = self.config["motors"]
        self.frequency = self.config["pwm"]["frequency_hz"]

        self._validate_config()

    # ==================================================
    # CONFIGURATION
    # ==================================================

    def _load_config(self):
        """Load the external YAML configuration."""

        with self.config_path.open(encoding="utf-8") as file:
            return yaml.safe_load(file)

    def _validate_config(self):
        """Validate the experimentally confirmed pin mapping."""

        expected = {
            "M1": (22, 23, 1, False),
            "M2": (20, 21, 0, True),
            "M3": (24, 25, 12, False),
            "M4": (26, 27, 13, True),
        }

        if set(self.motors) != set(expected):
            raise ValueError("Invalid motor configuration")

        if self.config["gpio"]["numbering"] != "BCM":
            raise ValueError("BCM numbering required")

        if self.frequency != 100:
            raise ValueError("Expected PWM frequency: 100 Hz")

        for name, motor in self.motors.items():
            actual = (
                motor["in1"],
                motor["in2"],
                motor["pwm"],
                motor["inverted"],
            )

            if actual != expected[name]:
                raise ValueError(f"Unexpected configuration for {name}")

    # ==================================================
    # THREAD OWNERSHIP AND CONTROLLER STATE
    # ==================================================

    def _require_owner(self):
        """Reject GPIO operations from other threads."""

        if threading.current_thread() is not self._owner_thread:
            raise RuntimeError("GPIO operations restricted to owner thread")

    def _require_ready(self):
        """Ensure that the controller can accept movement."""

        self._require_owner()

        if not self.initialized or self.closed or self.faulted:
            raise RuntimeError("Controller not ready")

    # ==================================================
    # HARDWARE INITIALIZATION
    # ==================================================

    def initialize(self):
        """Initialize all motor outputs in LOW state."""

        self._require_owner()

        if self.closed or self.faulted:
            raise RuntimeError("Controller unavailable")

        if self.initialized:
            return

        gpio = self.gpio

        pwm_pins = [motor["pwm"] for motor in self.motors.values()]

        direction_pins = [
            pin
            for motor in self.motors.values()
            for pin in (
                motor["in1"],
                motor["in2"],
            )
        ]

        try:
            gpio.setmode(gpio.BCM)

            # Disable PWM pins before configuring
            # motor direction pins.
            for pin in pwm_pins + direction_pins:
                gpio.setup(
                    pin,
                    gpio.OUT,
                    initial=gpio.LOW,
                )

                self.configured_pins.append(pin)

            # Initialize all PWM channels at zero.
            for name, motor in self.motors.items():
                pwm = gpio.PWM(
                    motor["pwm"],
                    self.frequency,
                )

                self.pwm_channels[name] = pwm
                pwm.start(0)

            self.initialized = True

            # Confirm the initial stopped state.
            self.stop()

        except BaseException:
            self.faulted = True
            self.close()
            raise

    # ==================================================
    # PARAMETER VALIDATION
    # ==================================================

    def _validate_speed(self, speed):
        """Validate a signed logical PWM duty cycle."""

        if (
            not isinstance(speed, (int, float))
            or isinstance(speed, bool)
            or not math.isfinite(speed)
        ):
            raise ValueError("Invalid speed")

        if not -self.MAX_DUTY <= speed <= self.MAX_DUTY:
            raise ValueError("Speed outside allowed range")

    def _positive_speed(self, speed):
        """Validate a non-negative PWM duty cycle."""

        self._validate_speed(speed)

        if speed < 0:
            raise ValueError("Expected positive speed")

        return speed

    # ==================================================
    # MOTOR DIRECTION
    # ==================================================

    def _set_direction(self, name, speed):
        """Configure motor direction while PWM is zero."""

        gpio = self.gpio
        motor = self.motors[name]

        # Zero speed means both direction pins LOW.
        if speed == 0:
            gpio.output(
                motor["in1"],
                gpio.LOW,
            )

            gpio.output(
                motor["in2"],
                gpio.LOW,
            )

            return

        # Positive speed represents logical forward.
        forward = speed > 0

        # Compensate experimentally confirmed
        # motor polarity differences.
        if motor["inverted"]:
            forward = not forward

        gpio.output(
            motor["in1"],
            gpio.HIGH if forward else gpio.LOW,
        )

        gpio.output(
            motor["in2"],
            gpio.LOW if forward else gpio.HIGH,
        )

    # ==================================================
    # CANCELLATION SUPPORT
    # ==================================================

    @staticmethod
    def _is_cancelled(cancel_event):
        """Check whether cancellation was requested."""

        return cancel_event is not None and cancel_event.is_set()

    @staticmethod
    def _wait_interruptibly(seconds, cancel_event):
        """Wait for a timeout or cancellation."""

        # Preserve compatibility with V403.
        if cancel_event is None:
            time.sleep(seconds)
            return False

        # Return True when cancellation is signalled.
        # Return False when the timeout expires.
        return cancel_event.wait(timeout=seconds)

    # ==================================================
    # DIFFERENTIAL MOVEMENT
    # ==================================================

    def move(
        self,
        left,
        right,
        duration_ms=200,
        *,
        cancel_event=None,
    ):
        """Execute a bounded and interruptible movement.

        Args:
            left:
                Signed logical PWM for the left motors.

            right:
                Signed logical PWM for the right motors.

            duration_ms:
                Requested movement duration in milliseconds.

            cancel_event:
                Optional threading.Event used to request
                early termination of the movement.

        Returns:
            True:
                Movement completed without observed cancellation.

            False:
                Movement cancelled or activation deadline expired.

        Raises:
            ValueError:
                Invalid speed or duration.

            TypeError:
                Invalid cancellation event.

            RuntimeError:
                Invalid controller state, foreign thread
                or hardware operation failure.
        """

        self._require_ready()

        self._validate_speed(left)
        self._validate_speed(right)

        if type(duration_ms) is not int or not 1 <= duration_ms <= self.MAX_DURATION_MS:
            raise ValueError("Invalid movement duration")

        if cancel_event is not None and not isinstance(
            cancel_event,
            threading.Event,
        ):
            raise TypeError("Expected threading.Event")

        trace = cancel_event if isinstance(cancel_event, MovementTrace) else None

        speeds = {
            "M1": left,
            "M2": left,
            "M3": right,
            "M4": right,
        }

        try:
            # ------------------------------------------
            # PHASE 1 - STOP PREVIOUS MOVEMENT
            # ------------------------------------------

            self.stop()

            self._movement_trace = trace

            # ------------------------------------------
            # PHASE 2 - PRE-ACTIVATION CANCELLATION
            # ------------------------------------------

            if self._is_cancelled(cancel_event):
                return False

            # ------------------------------------------
            # PHASE 3 - INTERRUPTIBLE DEAD TIME
            # ------------------------------------------

            if self._wait_interruptibly(
                self.DEAD_TIME_S,
                cancel_event,
            ):
                return False

            # ------------------------------------------
            # PHASE 4 - CONFIGURE MOTOR DIRECTIONS
            # ------------------------------------------

            for name, speed in speeds.items():
                if self._is_cancelled(cancel_event):
                    return False

                self._set_direction(name, speed)

            # ------------------------------------------
            # PHASE 5 - FINAL CANCELLATION CHECK
            # ------------------------------------------

            if self._is_cancelled(cancel_event):
                return False

            # Calculate the nominal movement deadline.
            deadline = time.monotonic() + duration_ms / 1000

            # ------------------------------------------
            # PHASE 6 - ACTIVATE PWM CHANNELS
            # ------------------------------------------

            for name, speed in speeds.items():
                if self._is_cancelled(cancel_event):
                    return False

                if time.monotonic() >= deadline:
                    return False

                self.pwm_channels[name].ChangeDutyCycle(abs(speed))

                if trace is not None and speed != 0 and trace.pwm_first_on_ns is None:
                    trace.pwm_first_on_ns = time.monotonic_ns()

            if trace is not None:
                trace.pwm_all_on_ns = time.monotonic_ns()

            # ------------------------------------------
            # PHASE 7 - INTERRUPTIBLE MOVEMENT WAIT
            # ------------------------------------------

            remaining = max(
                0,
                deadline - time.monotonic(),
            )

            cancelled = self._wait_interruptibly(
                remaining,
                cancel_event,
            )

            return not (cancelled or self._is_cancelled(cancel_event))

        except BaseException:
            # Prevent subsequent movement after
            # an unexpected execution failure.
            self.faulted = True
            raise

        finally:
            # ------------------------------------------
            # PHASE 8 - REQUEST MOTOR STOP
            # ------------------------------------------

            try:
                self.stop()

                if trace is not None:
                    trace.stop_completed_ns = time.monotonic_ns()

            finally:
                self._movement_trace = None

    # ==================================================
    # HIGH-LEVEL MOVEMENT METHODS
    # ==================================================

    def forward(
        self,
        speed=30,
        duration_ms=200,
        *,
        cancel_event=None,
    ):
        """Move both sides forward."""

        speed = self._positive_speed(speed)

        return self.move(
            speed,
            speed,
            duration_ms,
            cancel_event=cancel_event,
        )

    def backward(
        self,
        speed=30,
        duration_ms=200,
        *,
        cancel_event=None,
    ):
        """Move both sides backward."""

        speed = self._positive_speed(speed)

        return self.move(
            -speed,
            -speed,
            duration_ms,
            cancel_event=cancel_event,
        )

    def turn_left(
        self,
        speed=30,
        duration_ms=200,
        *,
        cancel_event=None,
    ):
        """Rotate left using differential movement."""

        speed = self._positive_speed(speed)

        return self.move(
            -speed,
            speed,
            duration_ms,
            cancel_event=cancel_event,
        )

    def turn_right(
        self,
        speed=30,
        duration_ms=200,
        *,
        cancel_event=None,
    ):
        """Rotate right using differential movement."""

        speed = self._positive_speed(speed)

        return self.move(
            speed,
            -speed,
            duration_ms,
            cancel_event=cancel_event,
        )

    # ==================================================
    # MOTOR STOP
    # ==================================================

    def stop(self):
        """Request zero PWM and LOW motor outputs."""

        self._require_owner()

        if self.closed:
            return

        errors = []

        # Disable all PWM channels.
        for name, pwm in self.pwm_channels.items():
            try:
                pwm.ChangeDutyCycle(0)

            except Exception as exc:
                errors.append(f"{name}: {exc}")

        trace = self._movement_trace

        if (
            not errors
            and trace is not None
            and trace.pwm_first_on_ns is not None
            and trace.pwm_all_zero_ns is None
        ):
            trace.pwm_all_zero_ns = time.monotonic_ns()

        # Request LOW on every configured output.
        for pin in self.configured_pins:
            try:
                self.gpio.output(
                    pin,
                    self.gpio.LOW,
                )

            except Exception as exc:
                errors.append(f"GPIO {pin}: {exc}")

        if errors:
            self.faulted = True

            raise RuntimeError("Motor stop failed: " + "; ".join(errors))

    # ==================================================
    # CONTROLLER SHUTDOWN
    # ==================================================

    def close(self):
        """Stop motors and terminate PWM channels."""

        self._require_owner()

        if self.closed:
            return

        errors = []

        # Request motor stop.
        try:
            self.stop()

        except Exception as exc:
            errors.append(str(exc))

        # Terminate PWM channels.
        for pwm in self.pwm_channels.values():
            try:
                pwm.stop()

            except Exception as exc:
                errors.append(str(exc))

        # Request and verify the final LOW state.
        for pin in self.configured_pins:
            try:
                self.gpio.output(
                    pin,
                    self.gpio.LOW,
                )

                if self.gpio.input(pin) != self.gpio.LOW:
                    errors.append(f"GPIO {pin} not LOW")

            except Exception as exc:
                errors.append(str(exc))

        self.closed = True
        self.initialized = False

        if errors:
            self.faulted = True

            raise RuntimeError("Controller shutdown failed: " + "; ".join(errors))

        # GPIO.cleanup() is intentionally omitted,
        # preserving the behavior tested in V403.
        #
        # This does not guarantee that the electrical
        # state will remain LOW after process termination.

    # ==================================================
    # CONTEXT MANAGER
    # ==================================================

    def __enter__(self):
        """Initialize the controller."""

        self.initialize()
        return self

    def __exit__(
        self,
        exc_type,
        exc_value,
        traceback,
    ):
        """Request controlled shutdown."""

        self.close()

        return False

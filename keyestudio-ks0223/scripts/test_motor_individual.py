"""
V403 - Keyestudio KS0223
Individual motor test.

All wheels must be suspended.
Battery power only.
No other motor controller may be running.
"""

import argparse
import sys
import time

import RPi.GPIO as GPIO

MOTORS = {
    "M1": {"IN1": 22, "IN2": 23, "PWM": 1},
    "M2": {"IN1": 20, "IN2": 21, "PWM": 0},
    "M3": {"IN1": 24, "IN2": 25, "PWM": 12},
    "M4": {"IN1": 26, "IN2": 27, "PWM": 13},
}

PWM_PINS = [0, 1, 12, 13]
DIRECTION_PINS = list(range(20, 28))

PWM_FREQUENCY = 100
MAX_DUTY_CYCLE = 30
MAX_DURATION_MS = 1000


def main():
    parser = argparse.ArgumentParser(description="V403 individual motor test")

    parser.add_argument(
        "--motor",
        choices=MOTORS,
        required=True,
    )

    parser.add_argument(
        "--duty",
        type=int,
        choices=range(1, MAX_DUTY_CYCLE + 1),
        default=20,
    )

    parser.add_argument(
        "--duration",
        type=int,
        choices=range(1, MAX_DURATION_MS + 1),
        default=200,
        help="Movement duration in milliseconds",
    )

    parser.add_argument(
        "--direction",
        choices=["forward", "reverse"],
        default="forward",
    )

    args = parser.parse_args()
    motor = MOTORS[args.motor]

    configured = []
    pwm = None
    failed = False

    print("=" * 60)
    print("V403 - INDIVIDUAL MOTOR TEST")
    print("=" * 60)

    print(f"Motor: {args.motor}")
    print(f"Direction: {args.direction}")
    print(f"PWM frequency: {PWM_FREQUENCY} Hz")
    print(f"Duty cycle: {args.duty}%")
    print(f"Duration: {args.duration} ms")

    confirmation = input("\nAll wheels suspended? Type YES to continue: ")

    if confirmation != "YES":
        print("Test cancelled.")
        return 1

    try:
        GPIO.setmode(GPIO.BCM)

        print("\n--- SAFE INITIALIZATION ---")

        for pin in PWM_PINS + DIRECTION_PINS:
            GPIO.setup(
                pin,
                GPIO.OUT,
                initial=GPIO.LOW,
            )
            configured.append(pin)

        for pin in configured:
            if GPIO.input(pin) != GPIO.LOW:
                raise RuntimeError(f"GPIO {pin} is not LOW")

        print("[OK] All motor outputs LOW")

        pwm = GPIO.PWM(
            motor["PWM"],
            PWM_FREQUENCY,
        )

        pwm.start(0)

        print("\n--- MOTOR TEST ---")
        print("Movement starts in 3 seconds.", flush=True)

        for second in (3, 2, 1):
            print(second, flush=True)
            time.sleep(1)

        if args.direction == "forward":
            GPIO.output(motor["IN1"], GPIO.HIGH)
            GPIO.output(motor["IN2"], GPIO.LOW)
        else:
            GPIO.output(motor["IN1"], GPIO.LOW)
            GPIO.output(motor["IN2"], GPIO.HIGH)

        print(f"Activating {args.motor}", flush=True)

        pwm.ChangeDutyCycle(args.duty)

        start = time.monotonic()
        time.sleep(args.duration / 1000)

        pwm.ChangeDutyCycle(0)

        elapsed = (time.monotonic() - start) * 1000

        print(f"Measured interval: {elapsed:.3f} ms")

    except KeyboardInterrupt:
        print("\n[INTERRUPTED]")
        failed = True

    except Exception as exc:
        print(f"\n[ERROR] {exc}")
        failed = True

    finally:
        print("\n--- FINAL STOP ---")

        if pwm is not None:
            try:
                pwm.ChangeDutyCycle(0)
            except Exception as exc:
                print(f"[ERROR] PWM zero: {exc}")
                failed = True

            try:
                pwm.stop()
            except Exception as exc:
                print(f"[ERROR] PWM stop: {exc}")
                failed = True

        for pin in configured:
            try:
                GPIO.output(pin, GPIO.LOW)
            except Exception as exc:
                print(f"[ERROR] GPIO {pin}: {exc}")
                failed = True

        for pin in configured:
            try:
                if GPIO.input(pin) != GPIO.LOW:
                    print(f"[ERROR] GPIO {pin} not LOW")
                    failed = True
            except Exception as exc:
                print(f"[ERROR] GPIO verification: {exc}")
                failed = True

        print("Final LOW requested.")
        print("GPIO cleanup intentionally omitted.")

    print("\n" + "=" * 60)
    print("RESULT:", "FAIL" if failed else "SOFTWARE PASS")
    print("Physical movement requires visual confirmation.")
    print("=" * 60)

    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())

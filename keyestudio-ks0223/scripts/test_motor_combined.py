"""
V403 - Keyestudio KS0223
Combined motor bench test.

All wheels must be suspended.
Battery power only.
Keep the physical power switch accessible.
"""

import argparse
import signal
import subprocess
import sys
import time
from pathlib import Path

import RPi.GPIO as GPIO
import yaml

PROJECT_ROOT = Path(__file__).resolve().parents[1]
CONFIG_PATH = PROJECT_ROOT / "config" / "gpio.yaml"


def load_config():
    with CONFIG_PATH.open(encoding="utf-8") as file:
        return yaml.safe_load(file)


def power_status():
    return subprocess.check_output(
        ["vcgencmd", "get_throttled"],
        text=True,
    ).strip()


def interrupted(signum, frame):
    raise KeyboardInterrupt


def main():
    config = load_config()

    motors = config["motors"]
    frequency = config["pwm"]["frequency_hz"]

    parser = argparse.ArgumentParser(description="V403 combined motor test")

    parser.add_argument(
        "--duty",
        type=int,
        choices=range(1, 31),
        default=30,
    )

    parser.add_argument(
        "--duration",
        type=int,
        choices=[200, 500, 1000],
        default=200,
    )

    args = parser.parse_args()

    pwm_pins = [motor["pwm"] for motor in motors.values()]

    direction_pins = [
        pin for motor in motors.values() for pin in (motor["in1"], motor["in2"])
    ]

    all_pins = pwm_pins + direction_pins

    if len(all_pins) != 12 or len(set(all_pins)) != 12:
        raise ValueError("Invalid motor pin configuration")

    configured = []
    pwm_channels = {}
    failed = False

    print("=" * 60)
    print("V403 - COMBINED MOTOR TEST")
    print("=" * 60)

    print("Movement: FORWARD")
    print(f"PWM frequency: {frequency} Hz")
    print(f"Duty cycle: {args.duty}%")
    print(f"Duration: {args.duration} ms")

    before = power_status()
    print(f"Power before test: {before}")

    if before != "throttled=0x0":
        print("Test cancelled: power warning detected.")
        return 1

    confirmation = input("\nAll wheels suspended? Type YES to continue: ")

    if confirmation != "YES":
        print("Test cancelled.")
        return 1

    signal.signal(signal.SIGTERM, interrupted)
    signal.signal(signal.SIGHUP, interrupted)

    try:
        GPIO.setmode(GPIO.BCM)

        print("\n--- SAFE INITIALIZATION ---")

        for pin in all_pins:
            GPIO.setup(
                pin,
                GPIO.OUT,
                initial=GPIO.LOW,
            )
            configured.append(pin)

        for pin in all_pins:
            if GPIO.input(pin) != GPIO.LOW:
                raise RuntimeError(f"GPIO {pin} not LOW")

        print("[OK] All motor outputs LOW")

        print("\n--- PWM INITIALIZATION ---")

        for name, motor in motors.items():
            pwm = GPIO.PWM(motor["pwm"], frequency)
            pwm_channels[name] = pwm
            pwm.start(0)

            print(f"[OK] {name}: PWM initialized at 0%")

        print("\n--- DIRECTION NORMALIZATION ---")

        for name, motor in motors.items():
            inverted = motor["inverted"]

            GPIO.output(
                motor["in1"],
                GPIO.LOW if inverted else GPIO.HIGH,
            )

            GPIO.output(
                motor["in2"],
                GPIO.HIGH if inverted else GPIO.LOW,
            )

            print(f"[OK] {name}: inverted={inverted}")

        print("\nMovement starts in 3 seconds.", flush=True)

        for second in (3, 2, 1):
            print(second, flush=True)
            time.sleep(1)

        if power_status() != "throttled=0x0":
            raise RuntimeError("Power warning before movement")

        print("\n--- MOTOR ACTIVATION ---", flush=True)

        start = time.monotonic()

        for pwm in pwm_channels.values():
            pwm.ChangeDutyCycle(args.duty)

        deadline = start + args.duration / 1000

        time.sleep(max(0, deadline - time.monotonic()))

        for pwm in pwm_channels.values():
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

        for name, pwm in pwm_channels.items():
            try:
                pwm.ChangeDutyCycle(0)
            except Exception as exc:
                print(f"[ERROR] {name}: {exc}")
                failed = True

            try:
                pwm.stop()
            except Exception as exc:
                print(f"[ERROR] {name}: {exc}")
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
                    failed = True
                    print(f"[ERROR] GPIO {pin} not LOW")
            except Exception as exc:
                print(f"[ERROR] GPIO {pin}: {exc}")
                failed = True

        print("Final LOW requested.")
        print("GPIO cleanup intentionally omitted.")

    after = power_status()

    print(f"\nPower before: {before}")
    print(f"Power after:  {after}")

    if after != "throttled=0x0":
        failed = True

    print("\n" + "=" * 60)
    print("RESULT:", "FAIL" if failed else "SOFTWARE PASS")
    print("Physical validation requires observation.")
    print("=" * 60)

    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())

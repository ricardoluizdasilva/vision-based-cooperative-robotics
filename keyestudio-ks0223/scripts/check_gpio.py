"""
V402 - Keyestudio KS0223
GPIO Software and Infrastructure Validation

Non-actuating diagnostic.
No GPIO outputs or PWM signals are configured.
"""

import importlib
import os
import sys
from importlib.metadata import version

MODULES = {
    "RPi.GPIO": "rpi-lgpio",
    "lgpio": "lgpio",
    "gpiozero": "gpiozero",
    "gpiod": "gpiod",
    "smbus2": "smbus2",
    "spidev": "spidev",
}

REQUIRED_GPIO_API = [
    "setmode",
    "getmode",
    "setup",
    "output",
    "input",
    "PWM",
    "cleanup",
    "BCM",
    "OUT",
    "IN",
    "LOW",
    "HIGH",
]

REQUIRED_PWM_API = [
    "start",
    "stop",
    "ChangeDutyCycle",
    "ChangeFrequency",
]

MOTOR_PINS = {
    "M1": {"IN1": 22, "IN2": 23, "PWM": 1},
    "M2": {"IN1": 20, "IN2": 21, "PWM": 0},
    "M3": {"IN1": 24, "IN2": 25, "PWM": 12},
    "M4": {"IN1": 26, "IN2": 27, "PWM": 13},
}


def main():
    print("=" * 60)
    print("V402 - GPIO INFRASTRUCTURE CHECK")
    print("=" * 60)

    print(f"\nPython interpreter: {sys.executable}")
    print(f"User ID: {os.getuid()}")

    failures = 0

    print("\n--- PYTHON LIBRARY CHECK ---")

    for module_name, package_name in MODULES.items():
        try:
            module = importlib.import_module(module_name)
            package_version = version(package_name)

            print(f"[OK] {module_name}")
            print(f"     Version: {package_version}")
            print(f"     Path: {module.__file__}")

        except Exception as exc:
            print(f"[ERROR] {module_name}: {exc}")
            failures += 1

    print("\n--- GPIO API CHECK ---")

    try:
        import RPi.GPIO as GPIO

        for attribute in REQUIRED_GPIO_API:
            if hasattr(GPIO, attribute):
                print(f"[OK] GPIO.{attribute}")
            else:
                print(f"[ERROR] GPIO.{attribute}")
                failures += 1

        print("\n--- PWM API CHECK ---")

        for attribute in REQUIRED_PWM_API:
            if hasattr(GPIO.PWM, attribute):
                print(f"[OK] GPIO.PWM.{attribute}")
            else:
                print(f"[ERROR] GPIO.PWM.{attribute}")
                failures += 1

    except Exception as exc:
        print(f"[ERROR] GPIO API: {exc}")
        failures += 1

    print("\n--- DEVICE PERMISSION CHECK ---")

    device = "/dev/gpiochip0"

    if os.access(device, os.R_OK | os.W_OK):
        print(f"[OK] Read/write permissions: {device}")
    else:
        print(f"[ERROR] Cannot access {device}")
        failures += 1

    print("\n--- GPIO CONTROLLER ACCESS ---")

    try:
        import lgpio

        handle = lgpio.gpiochip_open(0)

        try:
            chip_info = lgpio.gpio_get_chip_info(handle)
            print(f"[OK] GPIO controller opened: {chip_info}")
        finally:
            lgpio.gpiochip_close(handle)
            print("[OK] GPIO controller closed")

    except Exception as exc:
        print(f"[ERROR] GPIO controller: {exc}")
        failures += 1

    print("\n--- KEYESTUDIO MOTOR PIN MAPPING ---")

    all_pins = []

    for motor, pins in MOTOR_PINS.items():
        print(f"{motor}: {pins}")
        all_pins.extend(pins.values())

    unique_pins = len(set(all_pins)) == len(all_pins)

    valid_pins = all(0 <= pin <= 27 for pin in all_pins)

    print(f"\nUnique GPIO assignments: {unique_pins}")
    print(f"Valid BCM range: {valid_pins}")

    if not unique_pins or not valid_pins:
        failures += 1

    print("\n" + "=" * 60)

    if failures == 0:
        print("RESULT: PASS")
    else:
        print(f"RESULT: FAIL ({failures} errors)")

    print("No GPIO outputs or PWM signals were configured.")
    print("Physical hardware compatibility not yet validated.")
    print("=" * 60)

    return 0 if failures == 0 else 1


if __name__ == "__main__":
    sys.exit(main())

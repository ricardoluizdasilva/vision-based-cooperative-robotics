"""
V402 - Keyestudio KS0223
Functional GPIO and PWM Test

IMPORTANT:
Run only on a standalone Raspberry Pi 4.
No motor driver, motors or sensors connected.
"""

import sys
import time

import RPi.GPIO as GPIO

DIRECTION_PINS = [20, 21, 22, 23, 24, 25, 26, 27]

PWM_PINS = [0, 1, 12, 13]

ALL_PINS = DIRECTION_PINS + PWM_PINS

PWM_FREQUENCY = 100

DUTY_CYCLES = [0, 25, 50, 75, 100, 0]


def main():
    print("=" * 60)
    print("V402 - FUNCTIONAL GPIO AND PWM TEST")
    print("=" * 60)

    configured_pins = []
    failures = 0

    try:
        GPIO.setmode(GPIO.BCM)

        print("\n--- GPIO INITIALIZATION ---")

        for pin in ALL_PINS:
            GPIO.setup(
                pin,
                GPIO.OUT,
                initial=GPIO.LOW,
            )

            configured_pins.append(pin)

            print(f"[OK] GPIO {pin:02d}: initialized LOW")

        print("\n--- DIGITAL OUTPUT TEST ---")

        for pin in ALL_PINS:
            try:
                GPIO.output(pin, GPIO.HIGH)
                time.sleep(0.1)

                high_ok = GPIO.input(pin) == GPIO.HIGH

                GPIO.output(pin, GPIO.LOW)
                time.sleep(0.1)

                low_ok = GPIO.input(pin) == GPIO.LOW

                if high_ok and low_ok:
                    print(f"[PASS] GPIO {pin:02d}: HIGH / LOW")
                else:
                    print(f"[FAIL] GPIO {pin:02d}")
                    failures += 1

            finally:
                GPIO.output(pin, GPIO.LOW)

        print("\n--- PWM FUNCTIONAL TEST ---")

        for pin in PWM_PINS:
            pwm = GPIO.PWM(pin, PWM_FREQUENCY)

            try:
                pwm.start(0)

                print(f"\nGPIO {pin:02d} - {PWM_FREQUENCY} Hz")

                for duty_cycle in DUTY_CYCLES:
                    pwm.ChangeDutyCycle(duty_cycle)

                    print(f"  Duty cycle: {duty_cycle}%")

                    time.sleep(0.3)

                print(f"[PASS] GPIO {pin:02d}: PWM API")

            finally:
                pwm.stop()
                GPIO.output(pin, GPIO.LOW)

    except Exception as exc:
        print(f"\n[ERROR] {type(exc).__name__}: {exc}")
        failures += 1

    except KeyboardInterrupt:
        print("\n[INTERRUPTED] Test stopped by user")
        failures += 1

    finally:
        print("\n--- GPIO CLEANUP ---")

        for pin in configured_pins:
            try:
                GPIO.output(pin, GPIO.LOW)

            except Exception as exc:
                print(f"[ERROR] GPIO {pin}: {exc}")
                failures += 1

        if configured_pins:
            try:
                GPIO.cleanup(configured_pins)
                print("[OK] GPIO resources released")

            except Exception as exc:
                print(f"[ERROR] Cleanup: {exc}")
                failures += 1

    print("\n" + "=" * 60)

    if failures == 0:
        print("RESULT: PASS")
    else:
        print(f"RESULT: FAIL ({failures} errors)")

    print("Motor driver and motors were not tested.")
    print("PWM waveform was not independently measured.")
    print("=" * 60)

    return 0 if failures == 0 else 1


if __name__ == "__main__":
    sys.exit(main())

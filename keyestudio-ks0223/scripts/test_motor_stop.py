"""
V403 - KS0223 motor stop initialization test.

No intentional motor movement.
Run only with all wheels suspended.
"""

import sys
import time

import RPi.GPIO as GPIO

PWM_PINS = [0, 1, 12, 13]

DIRECTION_PINS = [
    20,
    21,
    22,
    23,
    24,
    25,
    26,
    27,
]

ALL_PINS = PWM_PINS + DIRECTION_PINS

TEST_DURATION = 10


def main():
    configured = []

    print("=" * 60)
    print("V403 - MOTOR STOP INITIALIZATION TEST")
    print("=" * 60)

    try:
        GPIO.setmode(GPIO.BCM)

        print("\n--- PWM INITIALIZATION ---")

        for pin in PWM_PINS:
            GPIO.setup(
                pin,
                GPIO.OUT,
                initial=GPIO.LOW,
            )

            configured.append(pin)

            print(f"[OK] GPIO {pin}: LOW")

        print("\n--- DIRECTION INITIALIZATION ---")

        for pin in DIRECTION_PINS:
            GPIO.setup(
                pin,
                GPIO.OUT,
                initial=GPIO.LOW,
            )

            configured.append(pin)

            print(f"[OK] GPIO {pin}: LOW")

        print("\n--- OUTPUT VERIFICATION ---")

        for pin in ALL_PINS:
            if GPIO.input(pin) != GPIO.LOW:
                raise RuntimeError(f"GPIO {pin} is not LOW")

            print(f"[PASS] GPIO {pin}: LOW")

        print("\n--- STOPPED STATE OBSERVATION ---")

        for second in range(TEST_DURATION):
            print(
                f"Observation: {second + 1}/{TEST_DURATION}s",
                flush=True,
            )

            time.sleep(1)

        print("\nRESULT: SOFTWARE PASS")
        print("Physical motor stop requires observation.")

        return 0

    except KeyboardInterrupt:
        print("\n[INTERRUPTED]")

        return 1

    except Exception as exc:
        print(f"\n[ERROR] {exc}")

        return 1

    finally:
        print("\n--- FINAL STOP ---")

        for pin in configured:
            try:
                GPIO.output(pin, GPIO.LOW)
            except Exception as exc:
                print(f"[ERROR] GPIO {pin}: {exc}")

        print("LOW requested for all configured outputs.")
        print("GPIO cleanup intentionally omitted.")
        print("Observe motors after process termination.")


if __name__ == "__main__":
    sys.exit(main())

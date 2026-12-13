"""
V403 - MotorController physical integration test.

Run only with all wheels suspended.
Battery power only.
Keep the physical power switch accessible.
"""

import argparse
import signal
import subprocess
import sys
import time

from src.hardware.motors import MotorController

MOVEMENTS = (
    "forward",
    "backward",
    "turn_left",
    "turn_right",
    "stop",
)


def power_status():
    return subprocess.check_output(
        ["vcgencmd", "get_throttled"],
        text=True,
    ).strip()


def interrupted(signum, frame):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description="MotorController physical test")

    parser.add_argument(
        "--movement",
        choices=MOVEMENTS,
        required=True,
    )

    parser.add_argument(
        "--speed",
        type=int,
        choices=range(1, 31),
        default=30,
    )

    parser.add_argument(
        "--duration",
        type=int,
        choices=range(1, 201),
        default=200,
    )

    args = parser.parse_args()

    print("=" * 60)
    print("V403 - MOTOR CONTROLLER PHYSICAL TEST")
    print("=" * 60)

    print(f"Movement: {args.movement}")
    print(f"Speed: {args.speed}%")
    print(f"Duration: {args.duration} ms")

    before = power_status()

    print(f"Power before: {before}")

    if before != "throttled=0x0":
        print("Test cancelled: power warning.")
        return 1

    confirmation = input("\nAll wheels suspended? Type YES to continue: ")

    if confirmation != "YES":
        print("Test cancelled.")
        return 1

    signal.signal(signal.SIGTERM, interrupted)
    signal.signal(signal.SIGHUP, interrupted)

    try:
        with MotorController() as controller:
            print("\n[OK] Controller initialized")

            print("Test starts in 3 seconds.", flush=True)

            for second in (3, 2, 1):
                print(second, flush=True)
                time.sleep(1)

            if power_status() != "throttled=0x0":
                raise RuntimeError("Power warning before movement")

            movement = getattr(
                controller,
                args.movement,
            )

            start = time.monotonic()

            if args.movement == "stop":
                movement()
            else:
                movement(
                    speed=args.speed,
                    duration_ms=args.duration,
                )

            elapsed = (time.monotonic() - start) * 1000

            print(f"Method execution time: {elapsed:.3f} ms")

            controller.stop()

            print("[OK] Stop requested")

        print("[OK] Controller closed")

    except KeyboardInterrupt:
        print("\n[INTERRUPTED]")
        return 1

    except Exception as exc:
        print(f"\n[ERROR] {exc}")
        return 1

    after = power_status()

    print(f"Power after: {after}")

    if after != "throttled=0x0":
        print("RESULT: FAIL")
        return 1

    print("\nRESULT: SOFTWARE PASS")
    print("Physical validation requires observation.")

    return 0


if __name__ == "__main__":
    sys.exit(main())

"""V404.11.1 - Supervised physical executor test.

Real GPIO and motors.
No TCP communication.

All wheels must be suspended.
Keep the physical power switch accessible.
"""

import argparse
import logging
import signal
import subprocess
import time

from src.control.guarded_executor import (
    GuardedExecutor,
    WatchdogAdapter,
)
from src.control.watchdog import Watchdog
from src.hardware.motors import MotorController

logger = logging.getLogger("PhysicalExecutor")


def power_status():
    return subprocess.check_output(
        ["vcgencmd", "get_throttled"],
        text=True,
    ).strip()


def require(condition, description):
    if not condition:
        raise RuntimeError(description)

    logger.info("[PASS] %s", description)


def wait_stopped(executor, timeout=1):
    deadline = time.monotonic() + timeout

    while time.monotonic() < deadline:
        status = executor.status()

        if status["hardware_fault"]:
            raise RuntimeError("Motor hardware fault")

        if status["watchdog_failed"]:
            raise RuntimeError("Watchdog failure")

        if not status["stop_pending"]:
            return status

        time.sleep(0.005)

    raise RuntimeError("Stop confirmation timeout")


def interrupted(signum, frame):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--movement",
        choices=["stop", "forward"],
        default="stop",
    )

    args = parser.parse_args()

    logging.basicConfig(
        level=logging.INFO,
        format=("%(asctime)s | %(levelname)s | %(threadName)s | %(message)s"),
    )

    logger.info("=" * 60)
    logger.info("V404.11.1 - PHYSICAL EXECUTOR TEST")
    logger.info("PHYSICAL GPIO ENABLED")
    logger.info("TCP communication disabled")
    logger.info("Movement: %s", args.movement)
    logger.info("=" * 60)

    require(
        power_status() == "throttled=0x0",
        "Initial power status",
    )

    confirmation = input(
        "Wheels suspended, area clear and power switch accessible? Type YES: "
    )

    if confirmation != "YES":
        logger.info("Test cancelled")
        return 1

    signal.signal(signal.SIGTERM, interrupted)
    signal.signal(signal.SIGHUP, interrupted)

    executor = GuardedExecutor(
        motor_factory=MotorController,
        watchdog_timeout=0.5,
        supervision_timeout=0.05,
    )

    watchdog = Watchdog(
        WatchdogAdapter(executor),
        interval_s=0.01,
    )

    exit_status = 1

    try:
        executor.start()
        watchdog.start()

        deadline = time.monotonic() + 1

        while not executor.status()["supervision_valid"]:
            if time.monotonic() >= deadline:
                raise RuntimeError("Supervision startup timeout")

            time.sleep(0.005)

        status = executor.status()

        require(
            status["state"] == "DISARMED",
            "Initial DISARMED state",
        )

        require(
            not executor.move(30, 30, 100),
            "MOVE without ARM rejected",
        )

        logger.info("Test starts in 3 seconds")

        for second in (3, 2, 1):
            logger.info("%s", second)
            time.sleep(1)

        require(
            power_status() == "throttled=0x0",
            "Power status before test",
        )

        if args.movement == "stop":
            require(
                executor.stop(),
                "STOP accepted",
            )

            status = wait_stopped(executor)

            require(
                status["state"] == "DISARMED",
                "Stopped while DISARMED",
            )

        else:
            require(
                executor.heartbeat(),
                "Heartbeat accepted",
            )

            require(
                executor.arm(),
                "ARM accepted",
            )

            require(
                executor.move(30, 30, 100),
                "Forward MOVE accepted",
            )

            status = wait_stopped(executor)

            require(
                status["state"] == "READY",
                "Movement operations completed",
            )

            require(
                executor.stop(),
                "Explicit STOP accepted",
            )

            wait_stopped(executor)

            require(
                executor.disarm(),
                "DISARM accepted",
            )

        require(
            power_status() == "throttled=0x0",
            "Power status after test",
        )

        exit_status = 0

    except KeyboardInterrupt:
        logger.warning("Test interrupted")

    except Exception:
        logger.exception("Physical test failure")

    finally:
        try:
            watchdog.stop()

        except Exception:
            logger.exception("Watchdog shutdown failure")
            exit_status = 1

        try:
            executor.close()

        except Exception:
            logger.exception("Executor shutdown failure")
            exit_status = 1

        logger.info(
            "Final watchdog status: %s",
            watchdog.status(),
        )

    logger.info(
        "RESULT: %s",
        "SOFTWARE PASS" if exit_status == 0 else "FAIL",
    )

    logger.info("Physical validation requires observation")

    return exit_status


if __name__ == "__main__":
    raise SystemExit(main())

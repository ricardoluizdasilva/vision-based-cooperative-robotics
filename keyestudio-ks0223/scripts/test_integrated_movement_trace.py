"""V404.11.12 - Integrated movement trace validation.

Simulated motor GPIO.
Real executor, supervision and power monitoring.
No physical motor operations.
"""

import logging
import time
from contextlib import ExitStack

from scripts.run_robot_server import SimulatedGPIO
from src.control.guarded_executor import WatchdogAdapter
from src.control.power_monitor import PowerMonitor
from src.control.safety_executor import (
    SafetyExecutor,
    SafetySupervisorAdapter,
)
from src.control.watchdog import Watchdog
from src.hardware.motors import MotorController

logger = logging.getLogger("TraceValidation")


def require(condition, description):
    if not condition:
        raise RuntimeError(description)

    logger.info("[PASS] %s", description)


def wait_stopped(executor, timeout=1):
    deadline = time.monotonic() + timeout

    while time.monotonic() < deadline:
        status = executor.status()

        if status["hardware_fault"]:
            raise RuntimeError("Motor controller fault")

        if status["watchdog_failed"]:
            raise RuntimeError("Watchdog failure")

        if status["permanent_fault"] is not None:
            raise RuntimeError(status["permanent_fault"])

        if not status["stop_pending"]:
            return status

        time.sleep(0.002)

    raise RuntimeError("Stop confirmation timeout")


def prepare_robot(executor):
    state = wait_stopped(executor)

    if state["state"] == "FAULT":
        require(
            state["fault_reason"] == "COMMUNICATION_LOST",
            "Recoverable communication fault",
        )

        require(
            executor.reset(),
            "RESET accepted",
        )

    elif state["state"] == "READY":
        require(
            executor.disarm(),
            "Previous movement authorization revoked",
        )

    require(
        executor.status()["state"] == "DISARMED",
        "Initial DISARMED state",
    )

    require(executor.heartbeat(), "Heartbeat accepted")
    require(executor.arm(), "ARM accepted")


def main():
    logging.basicConfig(
        level=logging.INFO,
        format=("%(asctime)s | %(levelname)s | %(threadName)s | %(message)s"),
    )

    logger.info("V404.11.12 - TRACE INTEGRATION")
    logger.info("SIMULATION ONLY")

    executor = SafetyExecutor(
        motor_factory=lambda: MotorController(gpio=SimulatedGPIO()),
        watchdog_timeout=0.5,
        supervision_timeout=0.05,
    )

    primary = Watchdog(
        WatchdogAdapter(executor),
        interval_s=0.01,
    )

    secondary = Watchdog(
        SafetySupervisorAdapter(executor),
        interval_s=0.01,
    )

    power = PowerMonitor(
        on_fault=executor.power_fault,
        interval_s=0.1,
    )

    with ExitStack() as cleanup:
        cleanup.callback(executor.close)
        executor.start()

        cleanup.callback(primary.stop)
        primary.start()

        cleanup.callback(power.stop)
        power.start()

        cleanup.callback(secondary.stop)
        secondary.start()

        deadline = time.monotonic() + 2

        while time.monotonic() < deadline:
            if (
                executor.status()["supervision_valid"]
                and primary.status()["cycles"] > 0
                and secondary.status()["cycles"] > 0
                and power.status()["healthy"]
                and power.status()["running"]
            ):
                break

            time.sleep(0.005)

        else:
            raise RuntimeError("Startup timeout")

        executor.enable_safety(power, secondary)

        # Revoke movement authorization before
        # stopping the supervision components.
        cleanup.callback(executor.supervisor_fault)

        # --------------------------------------------
        # EXP-TRACE-01
        # --------------------------------------------

        logger.info("===== EXP-TRACE-01 =====")

        prepare_robot(executor)

        require(
            executor.move(30, 30, 100),
            "Normal MOVE accepted",
        )

        state = wait_stopped(executor)

        require(
            state["state"] == "READY",
            "Normal movement completed",
        )

        time.sleep(0.1)

        # --------------------------------------------
        # EXP-TRACE-02
        # --------------------------------------------

        logger.info("===== EXP-TRACE-02 =====")

        prepare_robot(executor)

        require(
            executor.move(30, 30, 100),
            "MOVE accepted",
        )

        time.sleep(0.04)

        require(
            executor.stop(),
            "Explicit STOP accepted",
        )

        state = wait_stopped(executor)

        require(
            state["state"] == "READY",
            "STOP operations completed",
        )

        time.sleep(0.1)

        # --------------------------------------------
        # EXP-TRACE-03
        # --------------------------------------------

        logger.info("===== EXP-TRACE-03 =====")

        prepare_robot(executor)

        require(
            executor.move(30, 30, 100),
            "MOVE accepted",
        )

        time.sleep(0.04)

        executor.disconnect()

        state = wait_stopped(executor)

        require(
            state["state"] == "FAULT",
            "Communication fault latched",
        )

        require(
            state["fault_reason"] == "COMMUNICATION_LOST",
            "Correct communication fault",
        )

        require(
            not executor.move(30, 30, 100),
            "MOVE rejected after communication loss",
        )

        time.sleep(0.1)

        # --------------------------------------------
        # EXP-TRACE-04
        # --------------------------------------------

        logger.info("===== EXP-TRACE-04 =====")

        prepare_robot(executor)

        require(
            executor.move(30, 30, 100),
            "MOVE accepted",
        )

        require(
            executor.stop(),
            "Immediate STOP accepted",
        )

        state = wait_stopped(executor)

        require(
            state["state"] == "READY",
            "Immediate stop completed",
        )

        require(
            executor.disarm(),
            "Final DISARM accepted",
        )

        time.sleep(0.1)

    logger.info("RESULT: FUNCTIONAL PASS")
    logger.info("Movement trace analysis required")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())

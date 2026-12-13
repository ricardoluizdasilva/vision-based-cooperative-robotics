"""V411.8 - Locally supervised incremental physical bench.

Three individually authorized pulses.
No TCP server and no autonomous navigation.
"""

import json
import logging
import socket
import time

from pathlib import Path
from datetime import datetime
from contextlib import ExitStack

from scripts.run_robot_server_integrated import wait_until_ready

from src.hardware.motors import MotorController

from src.control.safety_executor import (
    SafetyExecutor,
    SafetySupervisorAdapter,
)

from src.control.guarded_executor import WatchdogAdapter

from src.control.power_monitor import (
    PowerMonitor,
    read_power_status,
)

from src.control.watchdog import Watchdog


ROOT = Path(__file__).resolve().parents[1]

ACTIONS = (
    ("FORWARD", 30, 30),
    ("TURN_LEFT", -30, 30),
    ("TURN_RIGHT", 30, -30),
)


def require(condition, reason):

    if not condition:
        raise RuntimeError(reason)


def validate_health(executor):

    state = executor.status()

    power = state.get("power_monitor", {})
    secondary = state.get("safety_supervisor", {})

    require(
        state["executor_ready"] is True,
        "EXECUTOR_UNAVAILABLE",
    )

    require(
        state["safety_enabled"] is True,
        "SAFETY_DISABLED",
    )

    require(
        state["supervision_valid"] is True,
        "PRIMARY_SUPERVISION_INVALID",
    )

    require(
        state["watchdog_failed"] is False,
        "WATCHDOG_FAILED",
    )

    require(
        state["hardware_fault"] is False,
        "HARDWARE_FAULT",
    )

    require(
        state["permanent_fault"] is None,
        "PERMANENT_SAFETY_FAULT",
    )

    require(
        state["state"] != "FAULT",
        "EXECUTOR_FAULT",
    )

    require(
        secondary.get("running") is True,
        "SECONDARY_SUPERVISION_UNAVAILABLE",
    )

    require(
        power.get("running") is True
        and power.get("healthy") is True
        and power.get("last_flags") == "0x0",
        "POWER_MONITOR_UNHEALTHY",
    )

    require(
        0 <= power["sample_age_ms"] < 250,
        "STALE_POWER_SAMPLE",
    )

    return state


def wait_stopped(executor, timeout=0.4):

    deadline = time.monotonic() + timeout

    while time.monotonic() < deadline:

        state = validate_health(executor)

        if (
            state["state"] == "READY"
            and state["stop_pending"] is False
        ):

            return state

        time.sleep(0.005)

    raise RuntimeError("STOP_CONFIRMATION_TIMEOUT")


def main():

    require(
        socket.gethostname() == "madrlspi4robot",
        "INVALID_PHYSICAL_HOST",
    )

    require(
        read_power_status() == 0,
        "ABNORMAL_POWER_STATUS",
    )

    logging.basicConfig(
        level=logging.INFO,
        format=(
            "%(asctime)s | %(threadName)s | "
            "%(levelname)s | %(message)s"
        ),
    )

    print("=" * 65)
    print("EXP38 - PHYSICAL INCREMENTAL BENCH")
    print("PHYSICAL GPIO: ENABLED")
    print("WHEELS MUST BE SUSPENDED")
    print("MAXIMUM PULSES: 3")
    print("LOCAL AUTHORIZATION PER PULSE")
    print("AUTONOMOUS NAVIGATION: DISABLED")
    print("=" * 65)

    conditions = (
        "Stable support",
        "All four wheels suspended",
        "Immediate motor power cutoff accessible",
        "Battery protection verified",
        "Batteries sufficiently charged",
        "USB-C power disconnected",
        "No concurrent motor controllers",
        "No contact with rotating wheels",
        "Thymio powered off",
        "Operator physically present",
    )

    for condition in conditions:
        print("[REQUIRED]", condition)

    confirmation = input(
        "Type ENABLE THREE BENCH PULSES: "
    )

    if confirmation != "ENABLE THREE BENCH PULSES":

        print("AUTHORIZATION DENIED")
        return 1

    report = {
        "version": "V411.8",
        "experiment": "EXP38",
        "mode": "PHYSICAL_BENCH_ONLY",
        "maximum_pulses": 3,
        "physical_move_attempts": 0,
        "completed_pulses": [],
        "navigation_authorized": False,
        "result": "FAIL",
    }

    executor = SafetyExecutor(
        motor_factory=MotorController,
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

    try:

        with ExitStack() as cleanup:

            cleanup.callback(executor.close)
            executor.start()

            cleanup.callback(primary.stop)
            primary.start()

            cleanup.callback(power.stop)
            power.start()

            cleanup.callback(secondary.stop)
            secondary.start()

            wait_until_ready(
                executor,
                primary,
                secondary,
                power,
            )

            executor.enable_safety(
                power,
                secondary,
            )

            cleanup.callback(executor.disconnect)

            initial = validate_health(executor)

            require(
                initial["state"] == "DISARMED",
                "INVALID_INITIAL_STATE",
            )

            report["initial_status"] = initial

            for index, (action, left, right) in enumerate(
                ACTIONS,
                start=1,
            ):

                print()
                print(f"PULSE {index}/3: {action}")

                expected = f"EXECUTE {index} {action}"

                confirmation = input(
                    f"Type {expected}: "
                )

                require(
                    confirmation == expected,
                    "OPERATOR_CANCELLED",
                )

                state = validate_health(executor)

                require(
                    state["state"] == "DISARMED"
                    and state["stop_pending"] is False,
                    "INITIAL_STOP_UNCONFIRMED",
                )

                require(
                    executor.heartbeat(),
                    "HEARTBEAT_REJECTED",
                )

                require(
                    executor.arm(),
                    "ARM_REJECTED",
                )

                require(
                    validate_health(executor)["state"]
                    == "READY",
                    "EXECUTOR_NOT_READY",
                )

                started = time.monotonic_ns()

                report["physical_move_attempts"] += 1

                require(
                    executor.move(left, right, 100),
                    "MOVE_REJECTED",
                )

                completed = wait_stopped(executor)

                elapsed_ms = (
                    time.monotonic_ns() - started
                ) / 1e6

                require(
                    executor.disarm(),
                    "DISARM_REJECTED",
                )

                final = validate_health(executor)

                require(
                    final["state"] == "DISARMED"
                    and final["stop_pending"] is False,
                    "DISARM_UNCONFIRMED",
                )

                # No movement while waiting for
                # operator confirmation.

                observation = input(
                    "Verify direction and complete "
                    "mechanical stop. Type VERIFIED: "
                )

                require(
                    observation == "VERIFIED",
                    "MECHANICAL_STOP_UNCONFIRMED",
                )

                report["completed_pulses"].append({
                    "index": index,
                    "action": action,
                    "left": left,
                    "right": right,
                    "duration_ms": 100,
                    "elapsed_ms": elapsed_ms,
                    "software_stop_confirmed": True,
                    "operator_confirmed_stop": True,
                    "final_state": final["state"],
                })

                print(
                    f"PULSE {index}/3: PASS",
                    f"{elapsed_ms:.3f} ms",
                )

            report["final_status"] = (
                validate_health(executor)
            )

        report["shutdown_completed"] = True

        report["result"] = "PASS"

    except BaseException as error:

        report["error"] = str(error)

        print("ERROR:", error)
        print("NO AUTOMATIC RETRY")
        print("VERIFY PHYSICAL MOTOR POWER IS OFF")

    finally:

        report["primary_watchdog"] = primary.status()
        report["secondary_supervisor"] = secondary.status()
        report["power_monitor"] = power.status()

        stamp = datetime.now().strftime(
            "%Y%m%d_%H%M%S_%f"
        )

        output = (
            ROOT / "evidencias"
            / f"EXP38_INCREMENTAL_BENCH_{stamp}.json"
        )

        output.write_text(
            json.dumps(report, indent=2, allow_nan=False)
            + "\n"
        )

        print("=" * 65)
        print("RESULT:", report["result"])

        print(
            "COMPLETED PULSES:",
            len(report["completed_pulses"]),
        )

        print(
            "PHYSICAL MOVE ATTEMPTS:",
            report["physical_move_attempts"],
        )

        print("NAVIGATION AUTHORIZED: FALSE")
        print("REPORT:", output)

    return 0 if report["result"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())

"""V421 cooperative executor integration.

Real safety software with simulated motor hardware.
Physical navigation remains disabled.
"""

import json
import time
from contextlib import ExitStack
from datetime import datetime
from pathlib import Path

from scripts.run_robot_server import SimulatedGPIO
from scripts.run_robot_server_integrated import wait_until_ready
from src.communication.cooperative_authorization_v421 import (
    CooperativeAuthorization,
)
from src.control.guarded_executor import WatchdogAdapter
from src.control.power_monitor import PowerMonitor
from src.control.safety_executor import (
    SafetyExecutor,
    SafetySupervisorAdapter,
)
from src.control.watchdog import Watchdog
from src.hardware.motors import MotorController

ACTIONS = {
    "FORWARD": (30, 30, 100),
    "TURN_LEFT": (-30, 30, 100),
    "TURN_RIGHT": (30, -30, 100),
}


def require(condition, reason):

    if not condition:
        raise RuntimeError(reason)


def validate_health(executor):

    state = executor.status()

    power = state.get("power_monitor", {})
    secondary = state.get("safety_supervisor", {})

    require(
        all((
            state["executor_ready"] is True,
            state["safety_enabled"] is True,
            state["supervision_valid"] is True,
            state["watchdog_failed"] is False,
            state["hardware_fault"] is False,
            state["permanent_fault"] is None,
            state["state"] != "FAULT",
            secondary.get("running") is True,
            power.get("running") is True,
            power.get("healthy") is True,
            power.get("last_flags") == "0x0",
        )),
        "EXECUTOR_HEALTH_INVALID",
    )

    require(
        0 <= power["sample_age_ms"] < 250,
        "STALE_POWER_SAMPLE",
    )

    return state


def wait_stopped(executor, policy):

    deadline = time.monotonic() + 0.4

    while time.monotonic() < deadline:

        policy.check_deadlines()

        state = validate_health(executor)

        if (
            state["state"] == "READY"
            and state["stop_pending"] is False
        ):
            return state

        time.sleep(0.005)

    raise RuntimeError("STOP_CONFIRMATION_TIMEOUT")


def main():

    report = {
        "version": "V421.0.3-experimental",
        "experiment": "EXP60G_EXECUTOR_INTEGRATION",
        "mode": "SIMULATED_GPIO_ONLY",
        "physical_commands_sent": 0,
        "navigation_authorized": False,
        "mechanical_stop_verified": False,
        "visual_feedback_simulated": True,
        "completed_actions": [],
        "result": "FAIL",
    }

    policy = CooperativeAuthorization(
        mission_id="V421-executor-integration",
        maximum_pulses=10,
    )

    executor = SafetyExecutor(
        motor_factory=lambda: MotorController(
            gpio=SimulatedGPIO()
        ),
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
        reader=lambda: 0,
        interval_s=0.01,
    )

    try:

        with ExitStack() as stack:

            stack.callback(executor.close)
            executor.start()

            stack.callback(primary.stop)
            primary.start()

            stack.callback(power.stop)
            power.start()

            stack.callback(secondary.stop)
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

            stack.callback(executor.disconnect)

            initial = validate_health(executor)

            require(
                initial["state"] == "DISARMED"
                and initial["stop_pending"] is False,
                "INVALID_INITIAL_STATE",
            )

            policy.start(
                operator_confirmed=True,
                healthy=True,
                disarmed=True,
            )

            print("SAFETY INITIALIZATION: PASS")

            frame_id = 0

            sequence = [
                "FORWARD",
                "TURN_LEFT",
                "FORWARD",
                "TURN_RIGHT",
                "FORWARD",
                "FORWARD",
            ]

            for index, action in enumerate(
                sequence, start=1
            ):

                try:

                    state = validate_health(executor)

                    disarmed = (
                        state["state"] == "DISARMED"
                    )

                    stopped = (
                        state["stop_pending"] is False
                        and disarmed
                    )

                    grant = policy.issue(
                        healthy=True,
                        disarmed=disarmed,
                        stopped=stopped,
                    )

                    frame_id += 1

                    command_id = f"V421-action-{index}"

                    state = validate_health(executor)

                    authorization = policy.consume(
                        nonce=grant["nonce"],
                        command_id=command_id,
                        action=action,
                        visual_session="synthetic-test-session",
                        frame_id=frame_id,
                        perception_valid=True,
                        healthy=True,
                        disarmed=(
                            state["state"] == "DISARMED"
                        ),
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
                        "ARM_UNCONFIRMED",
                    )

                    left, right, duration = ACTIONS[action]

                    require(
                        time.monotonic_ns()
                        < authorization["dispatch_deadline_ns"],
                        "DISPATCH_AUTHORIZATION_EXPIRED",
                    )

                    started = time.monotonic_ns()

                    require(
                        executor.move(left, right, duration),
                        "MOVE_REJECTED",
                    )

                    wait_stopped(executor, policy)

                    require(
                        executor.stop(),
                        "STOP_REJECTED",
                    )

                    wait_stopped(executor, policy)

                    require(
                        executor.disarm(),
                        "DISARM_REJECTED",
                    )

                    final = validate_health(executor)

                    require(
                        final["state"] == "DISARMED"
                        and final["stop_pending"] is False,
                        "FINAL_STOP_UNCONFIRMED",
                    )

                    frame_id += 1

                    # Synthetic visual feedback:
                    # not a physical stop measurement.

                    policy.confirm_stop(
                        command_id=command_id,
                        visual_session="synthetic-test-session",
                        frame_id=frame_id,
                        healthy=True,
                        disarmed=True,
                        software_stopped=True,
                        visual_stop_verified=True,
                    )

                    elapsed_ms = (
                        time.monotonic_ns() - started
                    ) / 1e6

                    report["completed_actions"].append({
                        "index": index,
                        "action": action,
                        "command_id": command_id,
                        "elapsed_ms": elapsed_ms,
                        "software_stop_confirmed": True,
                        "mechanical_stop_verified": False,
                        "visual_feedback_simulated": True,
                        "final_executor_state": final["state"],
                    })

                    print(
                        f"ACTION {index}: {action}",
                        f"| PASS | {elapsed_ms:.3f} ms",
                        flush=True,
                    )

                except BaseException:  # noqa: BLE001

                    executor.supervisor_fault()
                    raise

            final = validate_health(executor)

            policy.complete(
                healthy=True,
                disarmed=(
                    final["state"] == "DISARMED"
                ),
                stopped=(
                    final["stop_pending"] is False
                ),
                goal_verified=True,
            )

            report["authorization"] = policy.status()
            report["final_executor_status"] = final

            require(
                policy.completed_pulses == len(sequence),
                "ACTION_COUNT_MISMATCH",
            )

        report["shutdown_completed"] = True
        report["result"] = "PASS"

    except BaseException as error:  # noqa: BLE001

        report["error"] = str(error)

        print("ERROR:", error)

    finally:

        report["primary_watchdog"] = primary.status()
        report["secondary_supervisor"] = secondary.status()
        report["power_monitor"] = power.status()

        stamp = datetime.now().strftime(
            "%Y%m%d_%H%M%S_%f"
        )

        output = Path("evidencias") / (
            f"V421_EXP60G_EXECUTOR_INTEGRATION_{stamp}.json"
        )

        output.write_text(
            json.dumps(
                report,
                indent=2,
                allow_nan=False,
            ) + "\n"
        )

        print("\n========== FINAL SUMMARY ==========")
        print("RESULT:", report["result"])
        print(
            "COMPLETED ACTIONS:",
            len(report["completed_actions"]),
        )
        print("AUTHORIZATION STATE:", policy.state)
        print("PHYSICAL COMMANDS SENT: 0")
        print("NAVIGATION AUTHORIZED: FALSE")
        print("REPORT:", output)

    return int(report["result"] != "PASS")


if __name__ == "__main__":
    raise SystemExit(main())

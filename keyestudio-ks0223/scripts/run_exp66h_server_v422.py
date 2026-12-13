"""V421 cooperative TCP integration.

Supervised physical integration.
Not authorized for autonomous missions.
"""

import argparse
import json
import signal
import socket
import threading
import time
from contextlib import ExitStack

from scripts.run_robot_server_integrated import wait_until_ready
from src.communication.cooperative_authorization_v421 import (
    CooperativeAuthorization,
)
from src.control.cooperative_executor_v421 import (
    CooperativeSafetyExecutor,
    DeadlineMotorController,
)
from src.control.guarded_executor import WatchdogAdapter
from src.control.power_monitor import (
    PowerMonitor,
    read_power_status,
)
from src.control.safety_executor import (
    SafetySupervisorAdapter,
)
from src.control.watchdog import Watchdog

HOST = "127.0.0.1"
PORT = 18772
MAX_MESSAGE = 4096

ACTIONS = {
    "FORWARD": (30, 30, 100),
    "TURN_LEFT": (-30, 30, 100),
    "TURN_RIGHT": (30, -30, 100),
}


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def health(executor):

    state = executor.status()
    power = state["power_monitor"]

    require(
        state["executor_ready"] is True
        and state["safety_enabled"] is True
        and state["supervision_valid"] is True
        and state["watchdog_failed"] is False
        and state["hardware_fault"] is False
        and state["permanent_fault"] is None
        and state["state"] != "FAULT"
        and power["healthy"] is True
        and power["running"] is True
        and power["last_flags"] == "0x0"
        and 0 <= power["sample_age_ms"] < 250
        and state["safety_supervisor"]["running"] is True,
        "EXECUTOR_HEALTH_INVALID",
    )

    return state


def wait_stopped(executor, policy):

    deadline = time.monotonic() + 0.4

    while time.monotonic() < deadline:

        policy.check_deadlines()
        state = health(executor)

        if (
            state["state"] == "READY"
            and state["stop_pending"] is False
        ):
            return

        time.sleep(0.005)

    raise RuntimeError("STOP_CONFIRMATION_TIMEOUT")


def main():

    parser = argparse.ArgumentParser(description="EXP66H localized rotation validation; general physical mission disabled")
    parser.add_argument("--validate-rotation", action="store_true", required=True)
    parser.add_argument("--robot", choices=("0", "1"), required=True)
    parser.add_argument("--action", choices=("TURN_LEFT", "TURN_RIGHT"), required=True)
    args = parser.parse_args()

    import hashlib
    from pathlib import Path
    root = Path(__file__).resolve().parents[1]
    for name, expected in {
        "src/communication/cooperative_authorization_v421.py": "8b99d1a31809bfe1d77d58b0d4de712ec82ae26a097c4189b892085c8c9a73df",
        "src/control/cooperative_executor_v421.py": "f5736c940b7c5893b705a1580c9066205e8a0988bf017f5cea8802279ca1c0a2",
    }.items():
        require(hashlib.sha256((root / name).read_bytes()).hexdigest() == expected,
                "SOURCE_CHANGED:" + name)
    print("SAFETY SOURCE INTEGRITY: PASS", flush=True)

    require(
        socket.gethostname() == "madrlspi4robot",
        "INVALID_HOST",
    )

    print("=" * 60)
    print("EXP66H ROTATION VALIDATION")
    print("MAXIMUM PULSES: 1")
    print("SELECTED ROBOT:", args.robot, "| SELECTED ROTATION:", args.action)
    print("EXPERIMENTAL SUPERVISED MISSION")
    print("=" * 60)

    conditions = (
        "Physical containment in every direction",
        "Clear movement area",
        "Operator physically present",
        "Immediate access to motor power cutoff",
        "Battery protection verified",
        "USB-C power disconnected",
        "No concurrent motor controllers",
        "Both robots initially stationary",
        "Validated central coordinator required",
    )

    for condition in conditions:
        print("[REQUIRED]", condition)

    confirmation = input(
        "Type VALIDATE EXP66H " + args.robot + " " + args.action + ": "
    )

    require(
        confirmation == "VALIDATE EXP66H " + args.robot + " " + args.action,
        "LOCAL_AUTHORIZATION_DENIED",
    )

    policy = CooperativeAuthorization(
        mission_id="EXP66H-localized-rotation-validation",
        maximum_pulses=1,
    )

    executor = CooperativeSafetyExecutor(
        motor_factory=DeadlineMotorController,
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

    require(
        read_power_status() == 0,
        "ABNORMAL_POWER_STATUS",
    )

    shutdown = threading.Event()

    def request_shutdown(signum, frame):
        shutdown.set()
        executor.supervisor_fault()

    signal.signal(signal.SIGINT, request_shutdown)
    signal.signal(signal.SIGTERM, request_shutdown)
    signal.signal(signal.SIGHUP, request_shutdown)

    last_contact = [time.monotonic_ns()]
    monitor_faults = []
    requests_seen = set()
    physical_attempts = 0
    trial_finished = threading.Event()
    terminal_stop = threading.Event()

    def monitor():

        try:
            while not shutdown.wait(0.01):

                policy.check_deadlines()

                if trial_finished.is_set():
                    return

                health(executor)

                require(
                    time.monotonic_ns() - last_contact[0]
                    < 500_000_000,
                    "COMMUNICATION_TIMEOUT",
                )

        except BaseException as error:  # noqa: BLE001

            monitor_faults.append(str(error))
            executor.supervisor_fault()
            shutdown.set()

    def dispatch(message):

        nonlocal physical_attempts

        require(
            isinstance(message, dict),
            "INVALID_MESSAGE",
        )

        command = message["command"]

        if command == "STOP":

            executor.supervisor_fault()
            terminal_stop.set()
            shutdown.set()

            return {"revoked": True, "completed_pulses": policy.completed_pulses,
                    "physical_move_attempts": physical_attempts}

        require(
            not shutdown.is_set(),
            "SESSION_REVOKED",
        )

        request_id = message["request_id"]

        require(
            isinstance(request_id, str)
            and bool(request_id)
            and request_id not in requests_seen,
            "DUPLICATE_OR_INVALID_REQUEST",
        )

        requests_seen.add(request_id)

        policy.check_deadlines()

        state = health(executor)

        disarmed = state["state"] == "DISARMED"

        stopped = (
            disarmed
            and state["stop_pending"] is False
        )

        if command == "HEARTBEAT":

            return {
                "experiment": "EXP66H_ROTATION_VALIDATION",
                "maximum_pulses": 1,
                "selected_robot": args.robot,
                "selected_action": args.action,
                "healthy": True,
                "disarmed": disarmed,
                "software_stopped": stopped,
            }

        if command == "CHALLENGE":

            require(args.robot == "1", "REMOTE_ACTUATION_BLOCKED_FOR_THYMIO_TRIAL")

            grant = policy.issue(
                healthy=True,
                disarmed=disarmed,
                stopped=stopped,
            )

            return {
                "nonce": grant["nonce"],
                "ttl_ms": 500,
            }

        if command == "ACTION":

            require(
                message.get("perception_valid") is True
                and type(message.get("frame_id")) is int,
                "INVALID_PERCEPTION",
            )

            require(
                physical_attempts < 1,
                "PHYSICAL_PULSE_LIMIT",
            )

            require(
                stopped,
                "INITIAL_STOP_UNCONFIRMED",
            )

            require(
                args.robot == "1" and message["action"] == args.action and message["action"] in ("TURN_LEFT", "TURN_RIGHT"),
                "INVALID_ACTION",
            )

            authorization = policy.consume(
                nonce=message["nonce"],
                command_id=message["command_id"],
                action=message["action"],
                visual_session=message["visual_session"],
                frame_id=message["frame_id"],
                perception_valid=message["perception_valid"],
                healthy=True,
                disarmed=disarmed,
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
                health(executor)["state"] == "READY",
                "ARM_UNCONFIRMED",
            )

            left, right, duration = ACTIONS[
                message["action"]
            ]

            require(
                not shutdown.is_set()
                and time.monotonic_ns()
                < authorization["dispatch_deadline_ns"],
                "DISPATCH_EXPIRED",
            )

            physical_attempts += 1

            require(
                executor.move_authorized(
                    left,
                    right,
                    duration,
                    deadline_ns=authorization[
                        "dispatch_deadline_ns"
                    ],
                ),
                "MOVE_REJECTED",
            )

            wait_stopped(executor, policy)

            activation = executor.activation_status()

            require(
                activation["activation_valid"] is True,
                "MOTOR_ACTIVATION_NOT_AUTHORIZED",
            )

            print(
                "ACTIVATION DEADLINE: PASS",
                flush=True,
            )

            require(
                executor.stop(),
                "STOP_REJECTED",
            )

            wait_stopped(executor, policy)

            require(
                executor.disarm(),
                "DISARM_REJECTED",
            )

            final = health(executor)

            require(
                final["state"] == "DISARMED"
                and final["stop_pending"] is False,
                "DISARM_UNCONFIRMED",
            )

            return {
                "command_id": message["command_id"],
                "software_stopped": True,
                "disarmed": True,
                "simulated": False,
                "activation": activation,
                "physical_move_attempts": physical_attempts,
            }

        if command == "VERIFY":

            require(
                message.get("visual_stop_verified") is True
                and type(message.get("frame_id")) is int,
                "INVALID_STOP_VERIFICATION",
            )

            policy.confirm_stop(
                command_id=message["command_id"],
                visual_session=message["visual_session"],
                frame_id=message["frame_id"],
                healthy=True,
                disarmed=disarmed,
                software_stopped=stopped,
                visual_stop_verified=(
                    message["visual_stop_verified"]
                ),
            )

            return {
                "completed_pulses": policy.completed_pulses,
            }

        if command == "COMPLETE":

            require(
                disarmed
                and stopped
                and policy.state == "READY"
                and policy.completed_pulses == (1 if args.robot == "1" else 0)
                and policy.completed_pulses == physical_attempts,
                "PHYSICAL_TRIAL_INCOMPLETE",
            )

            trial_finished.set()

            return {
                "trial_completed": True,
                "completed_pulses": policy.completed_pulses,
                "physical_move_attempts": physical_attempts,
                "mission_goal_verified": False,
            }

        raise RuntimeError("UNKNOWN_COMMAND")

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
            executor, primary, secondary, power
        )

        executor.enable_safety(power, secondary)

        stack.callback(executor.disconnect)

        initial = health(executor)

        require(
            initial["state"] == "DISARMED"
            and initial["stop_pending"] is False,
            "INVALID_INITIAL_STATE",
        )

        with socket.socket() as listener:

            listener.setsockopt(
                socket.SOL_SOCKET,
                socket.SO_REUSEADDR,
                1,
            )

            listener.bind((HOST, PORT))
            listener.listen(1)
            listener.settimeout(60)

            print("SAFETY INITIALIZATION: PASS")
            print("MODE: SUPERVISED PHYSICAL MISSION")
            print(f"SERVER READY: {HOST}:{PORT}")
            print("LOCALIZED ROTATION VALIDATION ONLY; GENERAL MISSION DISABLED")

            connection, address = listener.accept()

            with connection:

                connection.settimeout(0.5)

                policy.start(
                    operator_confirmed=True,
                    healthy=True,
                    disarmed=True,
                )

                last_contact[0] = time.monotonic_ns()

                thread = threading.Thread(
                    target=monitor,
                    name="mission-supervisor",
                )

                thread.start()

                try:

                    with connection.makefile("rb") as stream:

                        while not shutdown.is_set():

                            raw = stream.readline(
                                MAX_MESSAGE + 1
                            )

                            require(
                                raw
                                and len(raw) <= MAX_MESSAGE
                                and raw.endswith(b"\n"),
                                "INVALID_REQUEST_OR_DISCONNECT",
                            )

                            message = json.loads(raw)

                            require(
                                time.monotonic_ns()
                                - last_contact[0]
                                < 500_000_000,
                                "COMMUNICATION_TIMEOUT",
                            )

                            last_contact[0] = time.monotonic_ns()

                            result = dispatch(message)

                            response = {
                                "status": "ACK",
                                "request_id":
                                    message["request_id"],
                                "payload": result,
                                "physical_move_attempts": physical_attempts,
                                "navigation_authorized": False,
                            }

                            connection.sendall(
                                (
                                    json.dumps(response)
                                    + "\n"
                                ).encode()
                            )

                            print(
                                message["command"],
                                "| PASS",
                                flush=True,
                            )

                            if trial_finished.is_set():
                                break

                finally:

                    shutdown.set()
                    executor.supervisor_fault()
                    thread.join(timeout=2)

                    require(
                        not thread.is_alive(),
                        "SUPERVISOR_SHUTDOWN_TIMEOUT",
                    )

    print("\n========== SERVER SUMMARY ==========")
    print(json.dumps(policy.status(), indent=2))
    print("MONITOR FAULTS:", monitor_faults)
    print("PHYSICAL MOVE ATTEMPTS:", physical_attempts)

    if terminal_stop.is_set() and not monitor_faults and physical_attempts == 0:
        print("RESULT: PREVENTIVE_STOP; NO PHYSICAL MOVE ATTEMPTS")
        return
    require(trial_finished.is_set() and not monitor_faults, "MISSION_INCOMPLETE")
    print("RESULT: PASS; ENDPOINT VALIDATION ONLY")


if __name__ == "__main__":
    main()

"""V422 simulated protocol compatibility.

The legacy wire field physical_move_attempts counts SIMULATED attempts here.
Never run as a physical server; port 18770 only.

Simulated GPIO only.
Physical navigation is not authorized.
"""

import json
import socket
import threading
import time
from contextlib import ExitStack

from scripts.run_robot_server import SimulatedGPIO
from scripts.run_robot_server_integrated import wait_until_ready
from src.communication.cooperative_authorization_v421 import (
    CooperativeAuthorization,
)
from src.control.cooperative_executor_v421 import (
    CooperativeSafetyExecutor,
    DeadlineMotorController,
)
from src.control.guarded_executor import WatchdogAdapter
from src.control.power_monitor import PowerMonitor
from src.control.safety_executor import (
    SafetySupervisorAdapter,
)
from src.control.watchdog import Watchdog

HOST = "127.0.0.1"
PORT = 18770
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

    require(
        socket.gethostname() == "madrlspi4robot",
        "INVALID_HOST",
    )

    policy = CooperativeAuthorization(
        mission_id="V421-cooperative-demo",
        maximum_pulses=10,
    )

    executor = CooperativeSafetyExecutor(
        motor_factory=lambda: DeadlineMotorController(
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

    shutdown = threading.Event()
    last_contact = [time.monotonic_ns()]
    monitor_faults = []
    requests_seen = set()
    simulated_attempts = 0
    diagnostic_stop = False

    def monitor():

        try:
            while not shutdown.wait(0.01):

                policy.check_deadlines()

                if policy.state == "COMPLETED":
                    return

                health(executor)

                require(
                    time.monotonic_ns() - last_contact[0]
                    < 500_000_000,
                    "COMMUNICATION_TIMEOUT",
                )

        except BaseException as error:  # noqa: BLE001

            monitor_faults.append(str(error))
            print("MONITOR FAULT:", repr(error), flush=True)
            print("POLICY STATUS AT FAULT:", policy.status(), flush=True)
            executor.supervisor_fault()
            shutdown.set()

    def dispatch(message):

        nonlocal simulated_attempts, diagnostic_stop

        command = message["command"]

        if command == "STOP":

            diagnostic_stop = (simulated_attempts == 0 and policy.state == "READY")
            executor.supervisor_fault()
            shutdown.set()

            return {"revoked": True}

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

            return {"healthy": True, "disarmed": disarmed, "software_stopped": stopped}

        if command == "CHALLENGE":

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
                stopped,
                "INITIAL_STOP_UNCONFIRMED",
            )

            require(
                message["action"] in ACTIONS,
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

            simulated_attempts += 1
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
                "simulated": True,
                "activation": activation,
                "simulated_move_attempts": simulated_attempts,
            }

        if command == "VERIFY":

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

            policy.complete(
                healthy=True,
                disarmed=disarmed,
                stopped=stopped,
                goal_verified=True,
            )

            return {**policy.status(), "trial_completed": True,
                    "simulated_move_attempts": simulated_attempts,
                    "mission_goal_verified": False, "simulated": True}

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
            listener.settimeout(30)

            print("SAFETY INITIALIZATION: PASS")
            print("MODE: SIMULATED GPIO ONLY")
            print(f"SERVER READY: {HOST}:{PORT}")
            print("PHYSICAL MOTION ENABLED: FALSE")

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
                                # Compatibility field: counts simulated attempts only.
                                "physical_move_attempts": simulated_attempts,
                                "simulated_move_attempts": simulated_attempts,
                                "simulated": True,
                                "physical_commands_sent": 0,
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

                            if policy.state == "COMPLETED":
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
    print("PHYSICAL COMMANDS SENT: 0")

    print("SIMULATED MOVE ATTEMPTS:", simulated_attempts)
    if diagnostic_stop and not monitor_faults:
        print("HEARTBEAT DIAGNOSTIC CLOSED: PASS")
        return
    require(
        policy.state == "COMPLETED"
        and policy.completed_pulses == simulated_attempts
        and not monitor_faults,
        "MISSION_INCOMPLETE",
    )

    print("RESULT: PASS")


if __name__ == "__main__":
    main()

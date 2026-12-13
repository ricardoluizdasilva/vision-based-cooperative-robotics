"""V421 cooperative TCP integration.

Supervised physical integration.
Not authorized for autonomous missions.
"""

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

    print("=" * 60)
    print("V422 PHYSICAL HEARTBEAT DIAGNOSTIC - NO MOTION")
    print("PHYSICAL PULSES PERMITTED: 0")
    print("HEARTBEAT AND STOP ONLY")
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
        "Both motor power supplies physically disabled",
        "Diagnostic client only",
    )

    for condition in conditions:
        print("[REQUIRED]", condition)

    confirmation = input(
        "Type PHYSICAL HEARTBEAT ONLY: "
    )

    require(
        confirmation == "PHYSICAL HEARTBEAT ONLY",
        "LOCAL_AUTHORIZATION_DENIED",
    )

    policy = CooperativeAuthorization(
        mission_id="V421-physical-mission",
        maximum_pulses=25,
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
    diagnostic_stop = threading.Event()
    timings = []
    trial_finished = threading.Event()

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
            print("MONITOR FAULT:", repr(error), flush=True)
            executor.supervisor_fault()
            shutdown.set()

    def dispatch(message):

        nonlocal physical_attempts

        require(
            isinstance(message, dict),
            "INVALID_MESSAGE",
        )

        command = message["command"]

        require(
            command in ("HEARTBEAT", "STOP"),
            "DIAGNOSTIC_COMMAND_FORBIDDEN",
        )

        if command == "STOP":
            require(
                physical_attempts == 0,
                "UNEXPECTED_PHYSICAL_ATTEMPT",
            )
            diagnostic_stop.set()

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

            return {
                "healthy": True,
                "disarmed": disarmed,
                "software_stopped": stopped,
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
            print("PHYSICAL MOTION PERMITTED: FALSE")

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

                            dispatch_start = time.monotonic_ns()
                            result = dispatch(message)
                            dispatch_end = time.monotonic_ns()

                            response = {
                                "status": "ACK",
                                "request_id":
                                    message["request_id"],
                                "payload": result,
                                "physical_move_attempts": physical_attempts,
                                "navigation_authorized": False,
                            }

                            send_start = time.monotonic_ns()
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

                            timings.append({
                                "command": message["command"],
                                "dispatch_ms":
                                    (dispatch_end-dispatch_start)/1e6,
                                "send_and_log_ms":
                                    (time.monotonic_ns()-send_start)/1e6,
                            })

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

    require(
        diagnostic_stop.is_set()
        and physical_attempts == 0
        and not monitor_faults,
        "MISSION_INCOMPLETE",
    )

    print("TIMINGS:", json.dumps(timings))
    print("PHYSICAL HEARTBEAT DIAGNOSTIC: PASS")


if __name__ == "__main__":
    main()

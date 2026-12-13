"""V404.11.13 - Remote physical cancellation tests."""

import argparse
import json
import socket
import time
import uuid
from contextlib import contextmanager


HOST = "127.0.0.1"
PORT = 18765

MOVEMENT = {
    "left": 30,
    "right": 30,
    "duration_ms": 100,
}

CHECKS = []


def require(condition, description):
    CHECKS.append(bool(condition))

    print(
        f"[{'PASS' if condition else 'FAIL'}] "
        f"{description}",
        flush=True,
    )

    if not condition:
        raise RuntimeError(description)


@contextmanager
def session():
    with socket.create_connection(
        (HOST, PORT),
        timeout=1,
    ) as conn:

        conn.setsockopt(
            socket.IPPROTO_TCP,
            socket.TCP_NODELAY,
            1,
        )

        with conn.makefile("rb") as stream:
            yield conn, stream


def send(conn, stream, command, payload=None):
    command_id = uuid.uuid4().hex

    request = {
        "protocol_version": 1,
        "command_id": command_id,
        "robot_id": "keyestudio",
        "command": command,
        "payload": payload or {},
    }

    start = time.monotonic_ns()

    conn.sendall(
        (json.dumps(request) + "\n").encode()
    )

    raw = stream.readline(4097)

    elapsed = (
        time.monotonic_ns() - start
    ) / 1_000_000

    if (
        not raw
        or len(raw) > 4096
        or not raw.endswith(b"\n")
    ):
        raise RuntimeError("Invalid response framing")

    response = json.loads(raw)

    if response["command_id"] != command_id:
        raise RuntimeError("Command ID mismatch")

    if response["robot_id"] != "keyestudio":
        raise RuntimeError("Robot ID mismatch")

    if response["protocol_version"] != 1:
        raise RuntimeError("Protocol version mismatch")

    print(
        f"{command:12s} | "
        f"{response['status']:5s} | "
        f"RTT={elapsed:.3f} ms",
        flush=True,
    )

    return response


def status(conn, stream):
    response = send(conn, stream, "STATUS")

    if response["status"] != "ACK":
        raise RuntimeError("STATUS rejected")

    return response["payload"]


def validate_faults(state):
    if state["hardware_fault"]:
        raise RuntimeError("Hardware fault")

    if state["watchdog_failed"]:
        raise RuntimeError("Watchdog failure")

    if state["permanent_fault"] is not None:
        raise RuntimeError(state["permanent_fault"])


def validate_safety(state):
    validate_faults(state)

    require(
        state["executor_ready"],
        "Executor ready",
    )

    require(
        state["safety_enabled"],
        "Integrated safety enabled",
    )

    require(
        state["supervision_valid"],
        "Primary supervision valid",
    )

    require(
        state["safety_supervisor"]["running"],
        "Secondary supervisor running",
    )

    power = state["power_monitor"]

    require(
        power["running"] and power["healthy"],
        "PowerMonitor available",
    )

    require(
        power["last_flags"] == "0x0",
        "Power flags normal",
    )

    require(
        0 <= power["sample_age_ms"] < 250,
        "Power reading valid",
    )


def wait_stopped(conn, stream, timeout=1):
    deadline = time.monotonic() + timeout

    while time.monotonic() < deadline:
        current = status(conn, stream)

        validate_faults(current)

        if not current["stop_pending"]:
            return current

        time.sleep(0.005)

    raise RuntimeError("Stop confirmation timeout")


def prepare_robot(conn, stream):
    current = wait_stopped(conn, stream)

    validate_safety(current)

    if current["state"] == "FAULT":

        require(
            current["fault_reason"]
            == "COMMUNICATION_LOST",
            "Recoverable communication fault",
        )

        require(
            send(conn, stream, "RESET")["status"]
            == "ACK",
            "Explicit RESET accepted",
        )

    require(
        status(conn, stream)["state"]
        == "DISARMED",
        "Initial DISARMED state",
    )

    print("Experiment starts in 3 seconds")

    for second in (3, 2, 1):
        print(second, flush=True)
        time.sleep(1)

    current = status(conn, stream)

    validate_safety(current)

    require(
        current["state"] == "DISARMED",
        "DISARMED before ARM",
    )

    require(
        send(conn, stream, "HEARTBEAT")["status"]
        == "ACK",
        "Heartbeat accepted",
    )

    require(
        send(conn, stream, "ARM")["status"]
        == "ACK",
        "ARM accepted",
    )


def best_effort_stop(conn, stream):
    try:
        send(conn, stream, "STOP")
    except Exception as exc:
        print(
            f"STOP confirmation unavailable: {exc}",
            flush=True,
        )


def test_stop():

    with session() as (conn, stream):

        try:
            prepare_robot(conn, stream)

            require(
                send(
                    conn,
                    stream,
                    "MOVE",
                    MOVEMENT,
                )["status"] == "ACK",
                "MOVE accepted",
            )

            time.sleep(0.03)

            require(
                send(conn, stream, "STOP")["status"]
                == "ACK",
                "Explicit STOP accepted",
            )

            current = wait_stopped(conn, stream)

            require(
                current["state"] == "READY",
                "Movement operations completed",
            )

            require(
                send(conn, stream, "DISARM")["status"]
                == "ACK",
                "DISARM accepted",
            )

            require(
                status(conn, stream)["state"]
                == "DISARMED",
                "Final DISARMED state",
            )

        finally:
            best_effort_stop(conn, stream)


def test_disconnect():

    with session() as (conn, stream):

        try:
            prepare_robot(conn, stream)

            require(
                send(
                    conn,
                    stream,
                    "MOVE",
                    MOVEMENT,
                )["status"] == "ACK",
                "MOVE accepted",
            )

            time.sleep(0.03)

            print("Closing TCP connection", flush=True)

            conn.shutdown(socket.SHUT_RDWR)

        except BaseException:
            best_effort_stop(conn, stream)
            raise

    time.sleep(0.2)

    with session() as (conn, stream):

        try:
            current = wait_stopped(conn, stream)

            require(
                current["state"] == "FAULT",
                "FAULT after disconnection",
            )

            require(
                current["fault_reason"]
                == "COMMUNICATION_LOST",
                "Correct communication fault",
            )

            require(
                not current["stop_pending"],
                "Stop operations completed",
            )

            require(
                send(conn, stream, "ARM")["status"]
                == "ERROR",
                "Automatic rearm prevented",
            )

            validate_safety(current)

        finally:
            best_effort_stop(conn, stream)


def test_heartbeat_timeout():

    with session() as (conn, stream):

        try:
            prepare_robot(conn, stream)

            print("Waiting without heartbeat")

            time.sleep(0.8)

            current = wait_stopped(conn, stream)

            require(
                current["state"] == "FAULT",
                "Watchdog timeout detected",
            )

            require(
                current["fault_reason"]
                == "WATCHDOG_TIMEOUT",
                "Correct watchdog fault",
            )

            require(
                send(
                    conn,
                    stream,
                    "MOVE",
                    MOVEMENT,
                )["status"] == "ERROR",
                "MOVE rejected after timeout",
            )

            require(
                send(conn, stream, "ARM")["status"]
                == "ERROR",
                "Automatic rearm prevented",
            )

            validate_safety(current)

        finally:
            best_effort_stop(conn, stream)


def main():
    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--experiment",
        required=True,
        choices=[
            "stop",
            "disconnect",
            "heartbeat_timeout",
        ],
    )

    args = parser.parse_args()

    experiments = {
        "stop": ("07", test_stop),
        "disconnect": ("08", test_disconnect),
        "heartbeat_timeout": (
            "09",
            test_heartbeat_timeout,
        ),
    }

    experiment_id, operation = experiments[
        args.experiment
    ]

    print("=" * 60)
    print(f"EXP-PHY-REMOTE-{experiment_id}")
    print("PHYSICAL BENCH VALIDATION")
    print(args.experiment.upper())
    print("=" * 60)

    confirmation = input(
        "Wheels suspended, area clear, batteries "
        "protected and sufficiently charged, "
        "USB-C disconnected, power switch accessible "
        "and operator present? Type YES: "
    )

    if confirmation != "YES":
        print("Test cancelled")
        return 1

    operation()

    observation = input(
        "Are all wheels stopped and was the observed "
        "behavior safe? Type YES: "
    )

    require(
        observation == "YES",
        "Final physical observation confirmed",
    )

    print("=" * 60)
    print(f"EXP-PHY-REMOTE-{experiment_id} - RESULTS")
    print(f"Checks: {len(CHECKS)}")
    print(f"Passed: {sum(CHECKS)}")
    print(f"Failures: {len(CHECKS) - sum(CHECKS)}")
    print("RESULT: FUNCTIONAL PASS")
    print("Timing classification requires server trace")
    print("=" * 60)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())

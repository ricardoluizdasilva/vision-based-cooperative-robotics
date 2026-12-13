"""V404.11.9 - EXP-PHY-REMOTE-03.

Single supervised physical FORWARD movement.

Raspberry Pi 5 -> SSH tunnel -> Raspberry Pi 4.
"""

import argparse
import json
import socket
import time
import uuid


HOST = "127.0.0.1"
PORT = 18765

MAX_MESSAGE_SIZE = 4096

checks = []
latencies = []


def require(condition, description):
    checks.append(bool(condition))

    print(
        f"[{'PASS' if condition else 'FAIL'}] "
        f"{description}",
        flush=True,
    )

    if not condition:
        raise RuntimeError(description)


def validate_safety(state):
    """Validate mandatory safety protections."""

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
        not state["watchdog_failed"],
        "No watchdog failure",
    )

    require(
        not state["hardware_fault"],
        "No hardware fault",
    )

    require(
        state["permanent_fault"] is None,
        "No permanent safety fault",
    )

    require(
        state["safety_supervisor"]["running"],
        "Secondary supervisor running",
    )

    power = state["power_monitor"]

    require(
        power["running"],
        "PowerMonitor running",
    )

    require(
        power["healthy"],
        "PowerMonitor healthy",
    )

    require(
        power["last_flags"] == "0x0",
        "Power flags normal",
    )

    require(
        0 <= power["sample_age_ms"] < 250,
        "Power sample freshness valid",
    )


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--movement",
        required=True,
        choices=[
            "forward",
            "backward",
            "turn_left",
            "turn_right",
        ],
    )

    args = parser.parse_args()

    movements = {
        "forward": ("03", 30, 30),
        "backward": ("04", -30, -30),
        "turn_left": ("05", -30, 30),
        "turn_right": ("06", 30, -30),
    }

    experiment, left, right = movements[
        args.movement
    ]

    movement = args.movement.upper()
    experiment_id = f"EXP-PHY-REMOTE-{experiment}"


    print("=" * 60)
    print(f"V404.11.10 - {experiment_id}")
    print(f"PHYSICAL REMOTE {movement}")
    print(f"Left: {left}% | Right: {right}%")
    print("Duration: 100 ms")
    print("Single movement only")
    print("=" * 60)

    confirmation = input(
        "Wheels suspended, area clear and operator "
        "present? Type YES: "
    )

    if confirmation != "YES":
        print("Test cancelled")
        return 1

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

            def send(command, payload=None):
                command_id = uuid.uuid4().hex

                request = {
                    "protocol_version": 1,
                    "robot_id": "keyestudio",
                    "command_id": command_id,
                    "command": command,
                    "payload": payload or {},
                }

                start = time.monotonic_ns()

                conn.sendall(
                    (json.dumps(request) + "\n").encode()
                )

                raw = stream.readline(
                    MAX_MESSAGE_SIZE + 1
                )

                elapsed = (
                    time.monotonic_ns() - start
                ) / 1_000_000

                latencies.append(elapsed)

                if (
                    not raw
                    or len(raw) > MAX_MESSAGE_SIZE
                    or not raw.endswith(b"\n")
                ):
                    raise RuntimeError(
                        "Invalid response framing"
                    )

                response = json.loads(raw)

                if response["command_id"] != command_id:
                    raise RuntimeError(
                        "Command identifier mismatch"
                    )

                if response["robot_id"] != "keyestudio":
                    raise RuntimeError(
                        "Robot identifier mismatch"
                    )

                if response["protocol_version"] != 1:
                    raise RuntimeError(
                        "Protocol version mismatch"
                    )

                print(
                    f"{command:12s} | "
                    f"{response['status']:5s} | "
                    f"RTT={elapsed:.3f} ms",
                    flush=True,
                )

                return response

            def status():
                response = send("STATUS")

                if response["status"] != "ACK":
                    raise RuntimeError("STATUS rejected")

                return response["payload"]

            def wait_stopped(timeout=0.35):
                deadline = time.monotonic() + timeout

                while time.monotonic() < deadline:
                    current = status()

                    if current["state"] == "FAULT":
                        raise RuntimeError(
                            f"Robot fault: "
                            f"{current['fault_reason']}"
                        )

                    if not current["stop_pending"]:
                        return current

                    time.sleep(0.005)

                raise RuntimeError(
                    "Stop confirmation timeout"
                )

            try:

                ping = send("PING")

                require(
                    ping["status"] == "ACK"
                    and ping["payload"]["response"]
                    == "PONG",
                    "KRCP communication available",
                )

                current = status()

                print("\nInitial status:")
                print(json.dumps(current, indent=2))

                validate_safety(current)

                # Only communication loss is recoverable
                # in this experiment.
                if current["state"] == "FAULT":

                    require(
                        current["fault_reason"]
                        == "COMMUNICATION_LOST",
                        "Expected communication fault",
                    )

                    require(
                        not current["stop_pending"],
                        "Previous stop completed",
                    )

                    require(
                        send("RESET")["status"] == "ACK",
                        "Explicit RESET accepted",
                    )

                    current = status()

                require(
                    current["state"] == "DISARMED",
                    "DISARMED before experiment",
                )

                print("\nMovement starts in 3 seconds")

                for second in (3, 2, 1):
                    print(second, flush=True)
                    time.sleep(1)

                current = status()

                validate_safety(current)

                require(
                    current["state"] == "DISARMED",
                    "DISARMED before ARM",
                )

                require(
                    send("HEARTBEAT")["status"] == "ACK",
                    "Heartbeat accepted",
                )

                require(
                    send("ARM")["status"] == "ACK",
                    "ARM accepted",
                )

                require(
                    send("HEARTBEAT")["status"] == "ACK",
                    "Heartbeat refreshed",
                )

                require(
                    send(
                        "MOVE",
                        {
                            "left": left,
                            "right": right,
                            "duration_ms": 100,
                        },
                    )["status"] == "ACK",
                    f"Physical {movement} accepted",
                )

                current = wait_stopped()

                require(
                    current["state"] == "READY",
                    "Movement operations completed",
                )

                require(
                    send("STOP")["status"] == "ACK",
                    "Explicit STOP accepted",
                )

                current = wait_stopped()

                require(
                    not current["stop_pending"],
                    "Stop operations completed",
                )

                require(
                    send("DISARM")["status"] == "ACK",
                    "DISARM accepted",
                )

                current = status()

                require(
                    current["state"] == "DISARMED",
                    "Final DISARMED state",
                )

                validate_safety(current)

                print("\nFinal status:")
                print(json.dumps(current, indent=2))

            finally:
                # Best-effort stop. Connection closure
                # also revokes movement authorization.
                try:
                    send("STOP")
                except Exception:
                    pass

    # Physical confirmation is requested only after
    # closing the control connection.
    observation = input(
        f"\nWas {movement} physically correct "
        "and stop automatically? Type YES: "
    )

    require(
        observation == "YES",
        "Physical movement visually confirmed",
    )

    print("\n" + "=" * 60)
    print(f"{experiment_id} - FINAL RESULTS")
    print("=" * 60)

    print(f"Checks: {len(checks)}")
    print(f"Passed: {sum(checks)}")
    print(f"Failures: {len(checks) - sum(checks)}")

    print(f"Requests: {len(latencies)}")
    print(f"RTT minimum: {min(latencies):.3f} ms")
    print(f"RTT maximum: {max(latencies):.3f} ms")
    print(
        f"RTT average: "
        f"{sum(latencies) / len(latencies):.3f} ms"
    )

    print("RESULT: PASS")
    print("=" * 60)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())

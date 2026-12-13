"""EXP37 - Incremental KRCP network integration.

Simulation only.
Reject physical server responses before arming.
"""

import json
import socket
import time
import uuid
import statistics

from pathlib import Path
from datetime import datetime


ROOT = Path(__file__).resolve().parents[1]

ACTIONS = [
    ("FORWARD", 30, 30),
    ("FORWARD", 30, 30),
    ("TURN_LEFT", -30, 30),
    ("FORWARD", 30, 30),
    ("TURN_RIGHT", 30, -30),
    ("FORWARD", 30, 30),
    ("TURN_LEFT", -30, 30),
    ("TURN_RIGHT", 30, -30),
    ("FORWARD", 30, 30),
    ("FORWARD", 30, 30),
]


class Client:

    def __init__(self):

        self.connection = None
        self.stream = None
        self.requests = []

    def connect(self):

        self.connection = socket.create_connection(
            ("127.0.0.1", 18770),
            timeout=0.3,
        )

        self.connection.settimeout(0.3)

        self.connection.setsockopt(
            socket.IPPROTO_TCP,
            socket.TCP_NODELAY,
            1,
        )

        self.stream = self.connection.makefile("rb")

    def request(self, command, payload=None):

        command_id = uuid.uuid4().hex

        request = {
            "protocol_version": 1,
            "robot_id": "keyestudio",
            "command_id": command_id,
            "command": command,
            "payload": (
                {} if payload is None else payload
            ),
        }

        started = time.monotonic_ns()

        self.connection.sendall(
            (json.dumps(request) + "\n").encode()
        )

        raw = self.stream.readline(4097)

        if (
            not raw
            or len(raw) > 4096
            or not raw.endswith(b"\n")
        ):
            raise RuntimeError("INVALID_RESPONSE_FRAMING")

        response = json.loads(raw)

        elapsed_ms = (
            time.monotonic_ns() - started
        ) / 1e6

        self.requests.append({
            "command": command,
            "command_id": command_id,
            "rtt_ms": elapsed_ms,
            "response": response,
        })

        if response.get("command_id") != command_id:
            raise RuntimeError("COMMAND_ID_MISMATCH")

        if response.get("robot_id") != "keyestudio":
            raise RuntimeError("ROBOT_ID_MISMATCH")

        if response.get("protocol_version") != 1:
            raise RuntimeError("PROTOCOL_MISMATCH")

        if response.get("status") != "ACK":
            raise RuntimeError(
                f"COMMAND_REJECTED: {response}"
            )

        return command_id, response["payload"]

    def close(self):

        try:

            if self.stream is not None:
                self.stream.close()

        finally:

            if self.connection is not None:
                self.connection.close()


def require(condition, reason):

    if not condition:
        raise RuntimeError(reason)


def validate_simulation(state):

    require(
        state.get("simulated") is True,
        "SIMULATED_EXECUTOR_REQUIRED",
    )

    require(
        state.get("physical_motion_enabled") is False,
        "PHYSICAL_MODE_FORBIDDEN",
    )

    policy = state["incremental_policy"]

    require(
        policy["mode"] == "SIMULATION_ONLY",
        "INVALID_POLICY_MODE",
    )

    require(
        policy["navigation_authorized"] is False,
        "PHYSICAL_NAVIGATION_FORBIDDEN",
    )

    require(
        policy["physical_motion_enabled"] is False,
        "PHYSICAL_MOVEMENT_FORBIDDEN",
    )

    require(
        state.get("safety_enabled") is True,
        "SAFETY_EXECUTOR_REQUIRED",
    )

    require(
        state.get("supervision_valid") is True,
        "INVALID_PRIMARY_SUPERVISION",
    )

    require(
        state.get("watchdog_failed") is False,
        "WATCHDOG_FAULT",
    )

    require(
        state.get("hardware_fault") is False,
        "MOTOR_CONTROLLER_FAULT",
    )

    require(
        state.get("permanent_fault") is None,
        "PERMANENT_SAFETY_FAULT",
    )

    require(
        state["safety_supervisor"]["running"] is True,
        "SECONDARY_SUPERVISION_UNAVAILABLE",
    )

    require(
        state["power_monitor"]["healthy"] is True,
        "POWER_MONITOR_UNHEALTHY",
    )

    return policy


client = Client()

report = {
    "version": "V411.5",
    "experiment": "EXP37",
    "simulation_only": True,
    "physical_commands_sent": 0,
    "navigation_authorized": False,
    "pulses": [],
    "result": "FAIL",
}

simulation_verified = False

try:

    client.connect()

    _, state = client.request("STATUS")

    policy = validate_simulation(state)

    require(
        state["state"] == "DISARMED",
        "INITIAL_STATE_NOT_DISARMED",
    )

    require(
        state["healthy"] is True,
        "EXECUTOR_UNHEALTHY",
    )

    require(
        policy["terminal"] is False,
        "SESSION_TERMINAL",
    )

    require(
        policy["max_pulses"] == 10,
        "UNEXPECTED_PULSE_LIMIT",
    )

    require(
        policy["pulses"] == 0,
        "SESSION_NOT_FRESH",
    )

    simulation_verified = True

    client.request("PING")
    client.request("HEARTBEAT")
    client.request("ARM")

    for index, (action, left, right) in enumerate(
        ACTIONS,
        start=1,
    ):

        client.request("HEARTBEAT")

        _, initial = client.request("STATUS")

        policy = validate_simulation(initial)

        require(
            initial["state"] == "READY",
            "EXECUTOR_NOT_READY",
        )

        require(
            initial["stopped"] is True
            and initial["stop_pending"] is False,
            "STOP_UNCONFIRMED",
        )

        require(
            policy["pending_command"] is None,
            "PREVIOUS_COMMAND_PENDING",
        )

        require(
            policy["completed_commands"] == index - 1,
            "UNEXPECTED_COMPLETION_COUNT",
        )

        started = time.monotonic()

        command_id, _ = client.request(
            "MOVE",
            {
                "left": left,
                "right": right,
                "duration_ms": 100,
            },
        )

        deadline = started + 0.4

        while True:

            require(
                time.monotonic() < deadline,
                "STOP_CONFIRMATION_TIMEOUT",
            )

            _, state = client.request("STATUS")

            policy = validate_simulation(state)

            require(
                state["healthy"] is True,
                "EXECUTOR_UNHEALTHY",
            )

            require(
                policy["terminal"] is False,
                "SESSION_TERMINAL",
            )

            if (
                state["state"] == "READY"
                and state["stopped"] is True
                and state["stop_pending"] is False
                and policy["pending_command"] is None
                and policy["completed_commands"] == index
            ):

                require(
                    policy["pulses"] == index,
                    "PULSE_COUNT_MISMATCH",
                )

                break

            require(
                state["state"] == "MOVING",
                "UNEXPECTED_EXECUTOR_STATE",
            )

            require(
                policy["pending_command"] == command_id,
                "COMMAND_SEQUENCE_MISMATCH",
            )

            client.request("HEARTBEAT")

            time.sleep(0.02)

        elapsed_ms = (
            time.monotonic() - started
        ) * 1000

        report["pulses"].append({
            "index": index,
            "action": action,
            "command_id": command_id,
            "duration_ms": 100,
            "stop_confirmed": True,
            "elapsed_ms": elapsed_ms,
        })

        print(
            f"PULSE {index:02d}/10",
            f"{action:12s}",
            f"STOP CONFIRMED",
            f"{elapsed_ms:.2f} ms",
        )

    client.request("STOP")

    deadline = time.monotonic() + 0.4

    while True:

        require(
            time.monotonic() < deadline,
            "FINAL_STOP_TIMEOUT",
        )

        _, stopped = client.request("STATUS")

        validate_simulation(stopped)

        require(
            stopped["healthy"] is True,
            "EXECUTOR_UNHEALTHY",
        )

        if (
            stopped["stopped"] is True
            and stopped["stop_pending"] is False
        ):
            break

        time.sleep(0.01)

    client.request("DISARM")

    _, final = client.request("STATUS")

    policy = validate_simulation(final)

    require(
        final["state"] == "DISARMED",
        "FINAL_DISARM_UNCONFIRMED",
    )

    require(
        policy["terminal"] is True,
        "SESSION_NOT_TERMINATED",
    )

    require(
        policy["completed_commands"] == 10,
        "INCOMPLETE_SEQUENCE",
    )

    report["final_status"] = final
    report["result"] = "PASS"

except BaseException as error:

    report["error"] = str(error)

    print("ERROR:", error)

    if simulation_verified:

        try:
            client.request("STOP")
        except Exception as stop_error:
            report["stop_error"] = str(stop_error)

finally:

    client.close()

report["requests"] = client.requests

rtts = [
    request["rtt_ms"]
    for request in client.requests
]

report["rtt_mean_ms"] = (
    statistics.mean(rtts) if rtts else None
)

report["rtt_max_ms"] = max(rtts) if rtts else None

stamp = datetime.now().strftime(
    "%Y%m%d_%H%M%S_%f"
)

output = (
    ROOT
    / "evidencias/seguranca/metricas"
    / f"EXP37_KEYESTUDIO_INCREMENTAL_SIM_{stamp}.json"
)

output.write_text(
    json.dumps(report, indent=2, allow_nan=False)
    + "\n"
)

print("\n" + "=" * 65)
print("RESULT:", report["result"])
print("COMPLETED PULSES:", len(report["pulses"]))
print("TCP REQUESTS:", len(client.requests))
print("MEAN RTT MS:", report["rtt_mean_ms"])
print("MAX RTT MS:", report["rtt_max_ms"])
print("PHYSICAL COMMANDS SENT: 0")
print("REPORT:", output)

raise SystemExit(
    0 if report["result"] == "PASS" else 1
)

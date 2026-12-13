"""EXP39C - Remote bench simulation.

Local operator authorization.
Physical movement forbidden.
"""

import json
import socket
import time
import uuid
import statistics

from pathlib import Path
from datetime import datetime


ROOT = Path(__file__).resolve().parents[1]

ACTIONS = (
    ("FORWARD", 30, 30),
    ("TURN_LEFT", -30, 30),
    ("TURN_RIGHT", 30, -30),
)


def require(condition, reason):

    if not condition:
        raise RuntimeError(reason)


class Client:

    def __init__(self):

        self.connection = None
        self.stream = None
        self.requests = []

    def connect(self):

        self.connection = socket.create_connection(
            ("127.0.0.1", 18773),
            timeout=0.3,
        )

        self.connection.settimeout(0.3)

        self.connection.setsockopt(
            socket.IPPROTO_TCP,
            socket.TCP_NODELAY,
            1,
        )

        self.stream = self.connection.makefile("rb")

    def request(self, command, payload=None, cid=None):

        command_id = cid or uuid.uuid4().hex

        data = {
            "protocol_version": 1,
            "robot_id": "keyestudio",
            "command_id": command_id,
            "command": command,
            "payload": payload or {},
        }

        started = time.monotonic_ns()

        self.connection.sendall(
            (json.dumps(data) + "\n").encode()
        )

        raw = self.stream.readline(4097)

        require(
            raw
            and len(raw) <= 4096
            and raw.endswith(b"\n"),
            "INVALID_RESPONSE",
        )

        response = json.loads(raw)

        self.requests.append({
            "command": command,
            "command_id": command_id,
            "rtt_ms": (
                time.monotonic_ns() - started
            ) / 1e6,
            "response": response,
        })

        require(
            response["command_id"] == command_id,
            "COMMAND_ID_MISMATCH",
        )

        require(
            response["robot_id"] == "keyestudio",
            "ROBOT_ID_MISMATCH",
        )

        require(
            response["protocol_version"] == 1,
            "PROTOCOL_MISMATCH",
        )

        require(
            response["status"] == "ACK",
            f"COMMAND_REJECTED: {response}",
        )

        return response["payload"]

    def close(self):

        try:

            if self.stream is not None:
                self.stream.close()

        finally:

            if self.connection is not None:
                self.connection.close()


def validate(state):

    require(
        state.get("simulated") is True
        and state.get("physical_motion_enabled") is False,
        "PHYSICAL_EXECUTOR_FORBIDDEN",
    )

    policy = state["incremental_policy"]
    bench = state["bench_authorization"]

    require(
        policy["mode"] == "SIMULATION_ONLY"
        and policy["navigation_authorized"] is False
        and bench["navigation_authorized"] is False
        and bench["physical_motion_enabled"] is False,
        "INVALID_SIMULATION_POLICY",
    )

    require(
        state["healthy"] is True
        and state["safety_enabled"] is True
        and state["supervision_valid"] is True
        and state["watchdog_failed"] is False
        and state["hardware_fault"] is False
        and state["permanent_fault"] is None,
        "SAFETY_EXECUTOR_UNHEALTHY",
    )

    return policy, bench


def wait_for(client, predicate, timeout_s):

    deadline = time.monotonic() + timeout_s

    while time.monotonic() < deadline:

        client.request("HEARTBEAT")

        state = client.request("STATUS")

        policy, bench = validate(state)

        require(
            policy["terminal"] is False,
            "SESSION_TERMINAL",
        )

        if predicate(state, policy, bench):
            return state

        require(
            bench["terminal"] is False,
            "BENCH_AUTHORIZATION_TERMINATED",
        )

        time.sleep(0.025)

    raise RuntimeError("WAIT_TIMEOUT")


def main():

    client = Client()

    report = {
        "version": "V411.9.6",
        "experiment": "EXP39C",
        "simulation_only": True,
        "physical_commands_sent": 0,
        "navigation_authorized": False,
        "completed_pulses": [],
        "result": "FAIL",
    }

    verified_simulation = False

    try:

        client.connect()

        initial = client.request("STATUS")

        policy, bench = validate(initial)

        require(
            initial["state"] == "DISARMED"
            and policy["pulses"] == 0
            and bench["completed_pulses"] == 0
            and policy["terminal"] is False
            and bench["terminal"] is False,
            "INVALID_INITIAL_STATE",
        )

        verified_simulation = True

        client.request("HEARTBEAT")
        client.request("ARM")

        for index, (action, left, right) in enumerate(
            ACTIONS, start=1
        ):

            cid = f"bench-{index}"

            print(
                f"WAITING FOR LOCAL AUTHORIZATION: "
                f"{index}/3 {action}",
                flush=True,
            )

            wait_for(
                client,
                lambda s, p, b: (
                    s["state"] == "READY"
                    and s["stop_pending"] is False
                    and b["authorization_pending"] is True
                    and b["completed_pulses"] == index - 1
                    and p["completed_commands"] == index - 1
                ),
                timeout_s=120,
            )

            started = time.monotonic_ns()

            client.request(
                "MOVE",
                {
                    "left": left,
                    "right": right,
                    "duration_ms": 100,
                },
                cid=cid,
            )

            wait_for(
                client,
                lambda s, p, b: (
                    s["state"] == "READY"
                    and s["stopped"] is True
                    and s["stop_pending"] is False
                    and p["pending_command"] is None
                    and p["completed_commands"] == index
                ),
                timeout_s=0.4,
            )

            elapsed_ms = (
                time.monotonic_ns() - started
            ) / 1e6

            print(
                f"SOFTWARE STOP CONFIRMED: {cid}",
                f"{elapsed_ms:.3f} ms",
                flush=True,
            )

            print(
                "WAITING FOR LOCAL STOP CONFIRMATION",
                flush=True,
            )

            wait_for(
                client,
                lambda s, p, b: (
                    b["completed_pulses"] == index
                    and b["active_command"] is None
                ),
                timeout_s=120,
            )

            report["completed_pulses"].append({
                "index": index,
                "action": action,
                "command_id": cid,
                "software_stop_confirmed": True,
                "local_confirmation_received": True,
                "elapsed_ms": elapsed_ms,
            })

            print(f"PULSE {index}/3: PASS")

        client.request("STOP")

        deadline = time.monotonic() + 0.4

        while time.monotonic() < deadline:

            state = client.request("STATUS")
            validate(state)

            if (
                state["stopped"] is True
                and state["stop_pending"] is False
            ):
                break

            time.sleep(0.01)

        else:
            raise RuntimeError("FINAL_STOP_TIMEOUT")

        client.request("DISARM")

        final = client.request("STATUS")

        policy, bench = validate(final)

        require(
            final["state"] == "DISARMED"
            and final["stop_pending"] is False
            and policy["terminal"] is True
            and policy["completed_commands"] == 3
            and bench["completed_pulses"] == 3,
            "FINAL_STATE_INVALID",
        )

        report["final_status"] = final
        report["result"] = "PASS"

    except BaseException as error:

        report["error"] = str(error)

        print("ERROR:", error)

        if verified_simulation:

            try:
                client.request("STOP")
            except Exception as stop_error:
                report["stop_error"] = str(stop_error)

    finally:

        client.close()

    report["requests"] = client.requests

    rtts = [
        item["rtt_ms"]
        for item in client.requests
    ]

    report["mean_rtt_ms"] = (
        statistics.mean(rtts) if rtts else None
    )

    report["max_rtt_ms"] = max(rtts) if rtts else None

    stamp = datetime.now().strftime(
        "%Y%m%d_%H%M%S_%f"
    )

    output = (
        ROOT / "evidencias/seguranca/metricas"
        / f"EXP39C_REMOTE_BENCH_SIM_{stamp}.json"
    )

    output.write_text(
        json.dumps(report, indent=2, allow_nan=False)
        + "\n"
    )

    print("=" * 65)
    print("RESULT:", report["result"])
    print("COMPLETED PULSES:", len(report["completed_pulses"]))
    print("TCP REQUESTS:", len(client.requests))
    print("MEAN RTT MS:", report["mean_rtt_ms"])
    print("MAX RTT MS:", report["max_rtt_ms"])
    print("PHYSICAL COMMANDS SENT: 0")
    print("REPORT:", output)

    return 0 if report["result"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())

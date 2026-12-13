"""V407.2 - Single-pulse characterization simulation."""

import argparse
import json
import socket
import time
import uuid

from datetime import datetime
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]

HOST = "127.0.0.1"
PORT = 18766

ACTIONS = {
    "FORWARD": (30, 30, 100),
    "TURN_LEFT": (-30, 30, 100),
    "TURN_RIGHT": (30, -30, 100),
}


def require(condition, reason):

    if not condition:
        raise RuntimeError(reason)


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--action",
        choices=ACTIONS,
        required=True,
    )

    args = parser.parse_args()

    report = {
        "version": "V407.2",
        "experiment": "EXP27D_SIMULATION",
        "action": args.action,
        "mode": "SIMULATION_ONLY",
        "physical_commands_sent": 0,
        "navigation_authorized": False,
        "events": [],
        "result": "FAIL",
    }

    print("=" * 60)
    print("EXP27D - KEYESTUDIO CHARACTERIZATION")
    print("SIMULATION ONLY")
    print("PHYSICAL NAVIGATION AUTHORIZED: FALSE")
    print("=" * 60)

    try:

        with socket.create_connection(
            (HOST, PORT),
            timeout=1,
        ) as conn:

            conn.settimeout(0.25)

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
                        (json.dumps(request) + "\n")
                        .encode()
                    )

                    raw = stream.readline(4097)

                    require(
                        raw
                        and len(raw) <= 4096
                        and raw.endswith(b"\n"),
                        "INVALID_RESPONSE",
                    )

                    response = json.loads(raw)

                    require(
                        response["command_id"] == command_id,
                        "COMMAND_ID_MISMATCH",
                    )

                    require(
                        response["protocol_version"] == 1,
                        "PROTOCOL_MISMATCH",
                    )

                    require(
                        response["robot_id"] == "keyestudio",
                        "ROBOT_ID_MISMATCH",
                    )

                    elapsed = (
                        time.monotonic_ns() - start
                    ) / 1e6

                    report["events"].append({
                        "command": command,
                        "response": response,
                        "rtt_ms": elapsed,
                    })

                    print(
                        f"{command:12s} | "
                        f"{response['status']:5s} | "
                        f"RTT={elapsed:.3f} ms",
                        flush=True,
                    )

                    require(
                        response["status"] == "ACK",
                        f"{command}_REJECTED",
                    )

                    return response["payload"]

                def status():

                    state = send("STATUS")

                    policy = state["arena_policy"]

                    require(
                        policy["mode"] == "SIMULATION_ONLY",
                        "NOT_SIMULATION",
                    )

                    require(
                        policy["physical_motion_enabled"]
                        is False,
                        "PHYSICAL_MODE_FORBIDDEN",
                    )

                    require(
                        policy["action"] == args.action,
                        "ACTION_MISMATCH",
                    )

                    checks = (
                        state["executor_ready"] is True,
                        state["safety_enabled"] is True,
                        state["supervision_valid"] is True,
                        state["permanent_fault"] is None,
                        state["watchdog_failed"] is False,
                        state["hardware_fault"] is False,
                        state["state"] != "FAULT",
                        state["power_monitor"]["healthy"] is True,
                        state["power_monitor"]["running"] is True,
                        state["power_monitor"]["last_flags"] == "0x0",
                        0 <= state["power_monitor"]["sample_age_ms"] < 250,
                        state["safety_supervisor"]["running"] is True,
                    )

                    require(
                        all(checks),
                        "SAFETY_STATUS_INVALID",
                    )

                    return state

                def wait_stopped():

                    deadline = time.monotonic() + 0.4

                    while time.monotonic() < deadline:

                        state = status()

                        if (
                            state["state"] == "READY"
                            and state["stop_pending"] is False
                        ):

                            return state

                        time.sleep(0.01)

                    raise RuntimeError(
                        "STOP_CONFIRMATION_TIMEOUT"
                    )

                simulation_confirmed = False

                try:

                    require(
                        send("PING")["response"] == "PONG",
                        "PING_FAILED",
                    )

                    initial = status()

                    simulation_confirmed = True

                    require(
                        initial["state"] == "DISARMED",
                        "INITIAL_STATE_INVALID",
                    )

                    require(
                        not initial["arena_policy"]["terminal"],
                        "TRIAL_ALREADY_TERMINATED",
                    )

                    require(
                        not initial["arena_policy"]["arm_consumed"],
                        "ARM_ALREADY_CONSUMED",
                    )

                    require(
                        not initial["arena_policy"]["pulse_consumed"],
                        "PULSE_ALREADY_CONSUMED",
                    )

                    report["initial_status"] = initial

                    send("HEARTBEAT")
                    send("ARM")
                    send("HEARTBEAT")

                    left, right, duration = ACTIONS[
                        args.action
                    ]

                    send(
                        "MOVE",
                        {
                            "left": left,
                            "right": right,
                            "duration_ms": duration,
                        },
                    )

                    wait_stopped()

                    send("STOP")

                    wait_stopped()

                    send("DISARM")

                    final = status()

                    require(
                        final["state"] == "DISARMED",
                        "FINAL_STATE_INVALID",
                    )

                    require(
                        final["stop_pending"] is False,
                        "STOP_NOT_CONFIRMED",
                    )

                    require(
                        final["arena_policy"]["pulse_consumed"],
                        "PULSE_NOT_RECORDED",
                    )

                    require(
                        final["arena_policy"]["terminal"],
                        "TRIAL_NOT_TERMINATED",
                    )

                    report["final_status"] = final

                    report["result"] = "PASS_SIMULATION"

                except BaseException:

                    if simulation_confirmed:

                        try:
                            send("STOP")

                        except Exception:
                            pass

                    raise

    except BaseException as error:

        report["error"] = str(error)

        print("ERROR:", error)

    finally:

        stamp = datetime.now().strftime(
            "%Y%m%d_%H%M%S_%f"
        )

        output = (
            ROOT / "evidencias/seguranca/metricas"
            / f"EXP27D_SIM_{args.action}_{stamp}.json"
        )

        output.parent.mkdir(
            parents=True, exist_ok=True
        )

        output.write_text(
            json.dumps(report, indent=2, allow_nan=False)
            + "\n"
        )

        print("\n" + "=" * 60)
        print("RESULT:", report["result"])
        print("PHYSICAL COMMANDS SENT: 0")
        print("NAVIGATION AUTHORIZED: FALSE")
        print("REPORT:", output)

    return int(
        report["result"] != "PASS_SIMULATION"
    )


if __name__ == "__main__":
    raise SystemExit(main())

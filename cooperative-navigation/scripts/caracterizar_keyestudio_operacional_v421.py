"""V407.5 - Supervised physical characterization."""

import argparse
import json
import socket
import sys
import time
import uuid

from datetime import datetime
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]

sys.path.insert(0, str(ROOT))

from src.navigation.characterization_v421 import (
    VisualCharacterizer,
    calculate_motion,
)

from src.safety.validators import SafetyValidator
from src.safety.sensor_freshness import boottime_ns

HOST = "127.0.0.1"
PORT = 18768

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
        choices=tuple(ACTIONS),
        required=True,
    )

    parser.add_argument(
        "--confirm-physical-trial",
        action="store_true",
    )

    args = parser.parse_args()

    if not args.confirm_physical_trial:
        parser.error(
            "Explicit physical trial confirmation required"
        )

    print("MANDATORY CONDITIONS:")
    print("- Physical containment in every direction")
    print("- Clear movement area")
    print("- Thymio powered off")
    print("- Operator present with motor power cutoff")
    print("- No concurrent motor controllers")

    confirmations = {
        "FORWARD": "ONE FORWARD PULSE",
        "TURN_LEFT": "ONE LEFT PULSE",
        "TURN_RIGHT": "ONE RIGHT PULSE",
    }

    expected_confirmation = confirmations[args.action]

    confirmation = input(
        f"Confirm all conditions. "
        f"Type {expected_confirmation}: "
    )

    if confirmation != expected_confirmation:
        raise SystemExit("TRIAL_CANCELLED")

    report = {
        "version": "V407.5",
        "experiment": {
            "FORWARD": "EXP27D4_PHYSICAL_FORWARD",
            "TURN_LEFT": "EXP27D5_PHYSICAL_TURN_LEFT",
            "TURN_RIGHT": "EXP27D6_PHYSICAL_TURN_RIGHT",
        }[args.action],
        "action": args.action,
        "mode": "PHYSICAL_CHARACTERIZATION",
        "physical_commands_sent": 0,
        "physical_move_acknowledged": False,
        "physical_movement_confirmed": False,
        "navigation_authorized": False,
        "events": [],
        "result": "FAIL",
    }

    safety = json.loads(
        (ROOT / "config/safety/safety_v421_simulation.json").read_text()
    )

    planner = json.loads(
        (ROOT / "config/planning/planner_v406.json").read_text()
    )

    characterizer = VisualCharacterizer(
        ROOT / "runtime/robot_poses_operational_v421.json",
        SafetyValidator(safety, planner),
    )

    print("=" * 60)
    print("EXP27D - KEYESTUDIO VISUAL CHARACTERIZATION")
    print("SUPERVISED PHYSICAL CHARACTERIZATION")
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

                    if command == "MOVE":

                        require(
                            report["physical_commands_sent"] == 0,
                            "SECOND_PHYSICAL_MOVE_FORBIDDEN",
                        )

                        report["physical_commands_sent"] += 1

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
                        policy["mode"] == "PHYSICAL_CHARACTERIZATION",
                        "NOT_PHYSICAL_CHARACTERIZATION",
                    )

                    require(
                        policy["physical_motion_enabled"]
                        is True,
                        "PHYSICAL_CHARACTERIZATION_UNAVAILABLE",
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

                def wait_stopped(*, after_stop=False):

                    deadline = time.monotonic() + 0.4

                    while time.monotonic() < deadline:

                        if not after_stop:
                            characterizer.read()

                        state = status()

                        if after_stop:
                            require(
                                state["arena_policy"]["terminal"]
                                is True,
                                "STOP_POLICY_NOT_TERMINAL",
                            )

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

                    print("COLLECTING INITIAL POSES")

                    before = characterizer.collect(
                        samples=10,
                        on_wait=status,
                    )

                    report["before"] = before

                    characterizer.read()

                    send("HEARTBEAT")
                    send("ARM")
                    send("HEARTBEAT")

                    left, right, duration = ACTIONS[
                        args.action
                    ]

                    current = characterizer.read()

                    for robot_id in ("0", "1"):

                        observed = current["robots"][robot_id]
                        reference = before["poses"][robot_id]

                        dx = observed["x_cm"] - reference["x_cm"]
                        dy = observed["y_cm"] - reference["y_cm"]

                        require(
                            (dx * dx + dy * dy) ** 0.5 <= 0.5,
                            "UNEXPECTED_PRE_MOTION_DISPLACEMENT",
                        )

                        angular_change = (
                            observed["robot_heading_deg"]
                            - reference["heading_deg"]
                            + 180
                        ) % 360 - 180

                        require(
                            abs(angular_change) <= 3,
                            "UNEXPECTED_PRE_MOTION_ROTATION",
                        )

                    require(
                        duration == 100
                        and (left, right) == {
                            "FORWARD": (30, 30),
                            "TURN_LEFT": (-30, 30),
                            "TURN_RIGHT": (30, -30),
                        }[args.action],
                        "INVALID_PHYSICAL_COMMAND",
                    )

                    send(
                        "MOVE",
                        {
                            "left": left,
                            "right": right,
                            "duration_ms": duration,
                        },
                    )

                    report["physical_move_acknowledged"] = True

                    report["motion_completion_status"] = (
                        wait_stopped()
                    )

                    send("STOP")

                    report["explicit_stop_status"] = (
                        wait_stopped(after_stop=True)
                    )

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

                    stop_confirmed_ns = boottime_ns()

                    report["final_status"] = final

                    report["stop_confirmed_boottime_ns"] = (
                        stop_confirmed_ns
                    )

                    print("COLLECTING POST-STOP POSES")

                    after = characterizer.collect(
                        samples=10,
                        after_stop_ns=stop_confirmed_ns,
                        on_wait=status,
                    )

                    report["after"] = after

                    report["motion_metrics"] = {
                        robot_id: calculate_motion(
                            before["poses"][robot_id],
                            after["poses"][robot_id],
                            duration,
                        )
                        for robot_id in ("0", "1")
                    }

                    print("MOTION METRICS:")

                    print(json.dumps(
                        report["motion_metrics"],
                        indent=2,
                        allow_nan=False,
                    ))

                    report["result"] = "MEASUREMENT_COMPLETED"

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
            / f"EXP27D{ {'FORWARD': 4, 'TURN_LEFT': 5, 'TURN_RIGHT': 6}[args.action] }_PHYSICAL_{args.action}_{stamp}.json"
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
        print(
            "PHYSICAL MOVE ATTEMPTS:",
            report["physical_commands_sent"]
        )
        print("NAVIGATION AUTHORIZED: FALSE")
        print("REPORT:", output)

    return int(
        report["result"] != "MEASUREMENT_COMPLETED"
    )


if __name__ == "__main__":
    raise SystemExit(main())

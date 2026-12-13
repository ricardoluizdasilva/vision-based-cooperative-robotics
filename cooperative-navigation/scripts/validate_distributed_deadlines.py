"""V420.4.4.7c - Distributed deadline and terminal validation.

Simulation only. Physical commands are forbidden.
"""

import argparse
import json
import time

from src.execution.autonomous_mission_client import (
    AutonomousMissionClient,
)


def read_status(client):

    response = client.request("STATUS")

    payload = response["payload"]

    assert payload["physical_commands_sent"] == 0
    assert payload["physical_motion_enabled"] is False
    assert payload["navigation_authorized"] is False

    return payload


def expect_rejection(client, command, payload=None):

    try:
        client.request(command, payload)

    except RuntimeError as exc:

        assert "COMMAND_REJECTED" in str(exc), str(exc)
        assert client.fault_latched
        assert not client.connected

        print("COMMAND REJECTED:", command, flush=True)

    else:
        raise AssertionError(
            f"Unexpected acceptance: {command}"
        )


def begin_mission(client, mission_id):

    client.connect()

    client.request("HEARTBEAT")

    client.request(
        "MISSION_START",
        {"mission_id": mission_id},
    )

    print("MISSION START: PASS", flush=True)


def validate_exp56c(client):

    mission_id = "exp56c-verification-timeout"

    begin_mission(client, mission_id)

    response = client.request(
        "MISSION_ACTION",
        {
            "mission_id": mission_id,
            "action": "FORWARD",
            "simulated_perception_valid": True,
        },
    )

    command_id = response["command_id"]

    started = time.monotonic()

    print("SIMULATED ACTION ACCEPTED:", command_id)
    print("WITHHOLDING MISSION_VERIFY")

    heartbeats = 0

    # Keep communication alive before the verification deadline.
    for _ in range(10):

        client.request("HEARTBEAT")
        heartbeats += 1

        time.sleep(0.15)

    state = read_status(client)

    assert state["supervisor"]["communication_valid"]
    assert state["coordinator"]["authorization"]["active_command"] == (
        command_id
    )

    print("ACTION STILL ACTIVE BEFORE DEADLINE")

    # STATUS does not refresh the heartbeat.
    # Continue heartbeats while observing the action deadline.
    deadline = started + 3.0
    observed = None

    while time.monotonic() < deadline:

        state = read_status(client)
        model = state["coordinator"]["authorization"]

        if model["terminal"]:

            observed = state
            break

        try:
            client.request("HEARTBEAT")
            heartbeats += 1

        except RuntimeError as exc:

            print("HEARTBEAT REJECTED:", str(exc))
            raise RuntimeError(
                "Revocation occurred before STATUS observation; "
                "inspect server evidence."
            ) from exc

        time.sleep(0.05)

    assert observed is not None

    model = observed["coordinator"]["authorization"]
    supervisor = observed["supervisor"]

    assert model["terminal"] is True
    assert model["completed"] is False
    assert model["completed_pulses"] == 0
    assert model["active_command"] is None
    assert model["active_action"] is None
    assert model["revoked_command"] == command_id
    assert model["fault_reason"] == (
        "ACTION_VERIFICATION_EXPIRED"
    )
    assert model["active_verification_expires_at"] is None

    assert observed["coordinator"]["simulated_action"] is None
    assert supervisor["running"] is False
    assert supervisor["fault_reason"] == (
        "ACTION_VERIFICATION_EXPIRED"
    )

    print(json.dumps(observed, indent=2))
    print("HEARTBEATS ACCEPTED:", heartbeats)

    print(
        "REVOCATION OBSERVED AFTER MS:",
        round((time.monotonic() - started) * 1000, 3),
    )

    expect_rejection(
        client,
        "MISSION_VERIFY",
        {
            "mission_id": mission_id,
            "action_command_id": command_id,
            "simulated_stop_verified": True,
        },
    )

    print("EXP56C: PASS")


def validate_exp56d(client):

    mission_id = "exp56d-terminal-state"

    begin_mission(client, mission_id)

    client.request(
        "MISSION_COMPLETE",
        {
            "mission_id": mission_id,
            "simulated_goal_verified": True,
        },
    )

    state = read_status(client)

    model = state["coordinator"]["authorization"]

    assert model["terminal"] is True
    assert model["completed"] is True
    assert model["fault_reason"] is None

    print("MISSION COMPLETED: PASS")

    expect_rejection(
        client,
        "HEARTBEAT",
    )

    print("LATE HEARTBEAT REJECTED: PASS")
    print("EXP56D CLIENT: PASS")
    print("FINAL SERVER HISTORY VALIDATION REQUIRED")


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--experiment",
        choices=("exp56c", "exp56d"),
        required=True,
    )

    parser.add_argument(
        "--port",
        type=int,
        default=18768,
    )

    args = parser.parse_args()

    client = AutonomousMissionClient(
        host="127.0.0.1",
        port=args.port,
        timeout_s=0.2,
    )

    print("MODE: SIMULATION ONLY")
    print("EXPERIMENT:", args.experiment)

    try:

        if args.experiment == "exp56c":
            validate_exp56c(client)

        else:
            validate_exp56d(client)

    finally:
        client.close()

    print("PHYSICAL COMMANDS SENT: 0")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())

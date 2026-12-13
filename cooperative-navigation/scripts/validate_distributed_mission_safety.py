"""V420.4.4.5 - Distributed simulation safety experiments.

No physical actuator access.
"""

import argparse
import json
import time

from src.execution.autonomous_mission_client import (
    AutonomousMissionClient,
)
from src.execution.autonomous_mission_heartbeat import (
    AutonomousMissionHeartbeat,
)
from src.execution.autonomous_mission_session import (
    AutonomousMissionSession,
)


def validate_heartbeat_loss(client):

    try:
        client.connect()

        client.request("HEARTBEAT")

        client.request(
            "MISSION_START",
            {"mission_id": "exp54a-heartbeat-loss"},
        )

        client.request("HEARTBEAT")

        print("MISSION START: PASS", flush=True)
        print("INTERRUPTING HEARTBEAT", flush=True)

        started = time.monotonic()

        # Deliberately exceed the 500 ms supervisor timeout.
        # Keep the TCP connection open.
        time.sleep(0.75)

        response = client.request("STATUS")

        elapsed_ms = (
            time.monotonic() - started
        ) * 1000

        payload = response["payload"]

        authorization = payload[
            "coordinator"
        ]["authorization"]

        supervisor = payload["supervisor"]

        print("REMOTE AUTHORIZATION STATE:")
        print(json.dumps(authorization, indent=2))

        print("REMOTE SUPERVISOR STATE:")
        print(json.dumps(supervisor, indent=2))

        assert authorization["terminal"] is True
        assert authorization["completed"] is False
        assert authorization["completed_pulses"] == 0

        assert (
            authorization["fault_reason"]
            == "COMMUNICATION_TIMEOUT"
        )

        assert supervisor["running"] is False

        assert (
            supervisor["communication_valid"]
            is False
        )

        assert payload["physical_motion_enabled"] is False
        assert payload["navigation_authorized"] is False

        print("REMOTE REVOCATION: PASS")

        # Attempt a new logical action after revocation.
        try:
            client.request(
                "MISSION_ACTION",
                {
                    "mission_id": "exp54a-heartbeat-loss",
                    "action": "FORWARD",
                    "simulated_perception_valid": True,
                },
            )

        except RuntimeError as exc:

            assert str(exc) == "COMMAND_REJECTED"

            print(
                "POST-FAULT COMMAND REJECTED:",
                str(exc),
            )

        else:
            raise AssertionError(
                "POST_FAULT_ACTION_ACCEPTED"
            )

        assert client.fault_latched
        assert not client.connected

        try:
            client.connect()

        except RuntimeError as exc:

            assert str(exc) == "FAULT_LATCHED"

            print("CLIENT RECONNECTION: BLOCKED")

        else:
            raise AssertionError(
                "CLIENT_RECONNECTION_ACCEPTED"
            )

        print(
            "FAULT OBSERVED AFTER MS:",
            round(elapsed_ms, 3),
        )

        print("EXP54A: PASS")
        print("EXP54D: PASS")
        print("PHYSICAL COMMANDS SENT: 0")

    finally:
        client.close()


def validate_stability(client):

    heartbeat = AutonomousMissionHeartbeat(
        client,
        interval_s=0.2,
    )

    session = AutonomousMissionSession(
        client,
        heartbeat,
    )

    try:
        session.connect()

        session.start_mission(
            "exp54e-heartbeat-stability"
        )

        print("MISSION START: PASS", flush=True)

        started = time.monotonic()

        for index in range(10):

            time.sleep(1.0)

            session.check_communication()

            state = heartbeat.status()

            print(
                f"SECOND {index + 1:02d} | "
                f"CYCLES={state['cycles']} | "
                f"MAX ACK GAP="
                f"{state['maximum_ack_gap_ms']:.3f} ms",
                flush=True,
            )

        for action in (
            "FORWARD",
            "TURN_LEFT",
            "TURN_RIGHT",
        ):

            session.request_action(
                action,
                simulated_perception_valid=True,
            )

            session.verify_action(
                simulated_stop_verified=True,
            )

        session.complete_mission(
            simulated_goal_verified=True,
        )

        elapsed = time.monotonic() - started

        state = heartbeat.status()

        assert session.completed
        assert session.completed_actions == 3

        assert state["cycles"] >= 40
        assert state["fault_reason"] is None
        assert state["running"] is False

        assert state["maximum_ack_gap_ms"] < 500

        assert not client.connected
        assert not client.fault_latched

        print(json.dumps(state, indent=2))

        print("DURATION S:", round(elapsed, 3))
        print("EXP54E: PASS")
        print("PHYSICAL COMMANDS SENT: 0")

    finally:
        session.close()


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--mode",
        required=True,
        choices=[
            "heartbeat-loss",
            "stability",
        ],
    )

    parser.add_argument(
        "--port",
        type=int,
        default=18768,
    )

    args = parser.parse_args()

    client = AutonomousMissionClient(
        port=args.port,
        timeout_s=0.2,
    )

    print("MODE: SIMULATION ONLY")
    print("EXPERIMENT:", args.mode)

    if args.mode == "heartbeat-loss":
        validate_heartbeat_loss(client)
    else:
        validate_stability(client)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())

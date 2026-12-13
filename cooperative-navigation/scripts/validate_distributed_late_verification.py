"""EXP56C.2 - Late verification rejection.

Distributed simulation only.
"""

import json
import time

from src.execution.autonomous_mission_client import (
    AutonomousMissionClient,
)


def main():

    mission_id = "exp56c2-late-verification"

    client = AutonomousMissionClient(
        host="127.0.0.1",
        port=18768,
        timeout_s=0.2,
    )

    try:

        client.connect()
        client.request("HEARTBEAT")

        client.request(
            "MISSION_START",
            {"mission_id": mission_id},
        )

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

        heartbeats = 0

        while time.monotonic() - started < 1.7:

            client.request("HEARTBEAT")
            heartbeats += 1

            time.sleep(0.1)

        client.request("HEARTBEAT")

        before = client.request("STATUS")["payload"]

        assert before["supervisor"]["communication_valid"]

        assert (
            before["coordinator"]["authorization"]["active_command"]
            == command_id
        )

        print("ACTION ACTIVE BEFORE DEADLINE: PASS")
        print("HEARTBEATS ACCEPTED:", heartbeats + 1)

        # Wait across the verification deadline while remaining
        # inside the nominal 500 ms heartbeat window.

        time.sleep(0.35)

        state = client.request("STATUS")["payload"]

        model = state["coordinator"]["authorization"]

        assert model["terminal"] is True
        assert model["completed"] is False
        assert model["active_command"] is None
        assert model["active_action"] is None
        assert model["revoked_command"] == command_id
        assert model["completed_pulses"] == 0

        assert (
            model["fault_reason"]
            == "ACTION_VERIFICATION_EXPIRED"
        )

        assert (
            state["supervisor"]["fault_reason"]
            == "ACTION_VERIFICATION_EXPIRED"
        )

        assert state["physical_commands_sent"] == 0
        assert state["physical_motion_enabled"] is False
        assert state["navigation_authorized"] is False

        print(json.dumps(state, indent=2))

        try:

            client.request(
                "MISSION_VERIFY",
                {
                    "mission_id": mission_id,
                    "action_command_id": command_id,
                    "simulated_stop_verified": True,
                },
            )

        except RuntimeError as exc:

            assert str(exc) == "COMMAND_REJECTED"
            assert client.fault_latched
            assert not client.connected

        else:

            raise AssertionError(
                "Late verification was accepted"
            )

        print("LATE VERIFICATION REJECTED: PASS")
        print("EXP56C.2: PASS")
        print("PHYSICAL COMMANDS SENT: 0")

    finally:
        client.close()


if __name__ == "__main__":
    main()

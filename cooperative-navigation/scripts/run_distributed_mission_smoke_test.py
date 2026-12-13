"""V420.4.4.2 - Distributed KRCP smoke test.

Simulation only. Three logical navigation actions.
"""

import argparse
import json
from datetime import datetime
from pathlib import Path

from src.execution.autonomous_mission_client import (
    AutonomousMissionClient,
)
from src.execution.autonomous_mission_heartbeat import (
    AutonomousMissionHeartbeat,
)
from src.execution.autonomous_mission_session import (
    AutonomousMissionSession,
)


def main():

    parser = argparse.ArgumentParser()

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

    heartbeat = AutonomousMissionHeartbeat(
        client,
        interval_s=0.2,
    )

    session = AutonomousMissionSession(
        client,
        heartbeat,
    )

    result = "FAIL"
    failure = None

    try:

        response = session.connect()

        print("PING AND STATUS: PASS")

        print(json.dumps(
            response["payload"],
            indent=2,
        ))

        response = client.request("HEARTBEAT")

        print("HEARTBEAT:", response["status"])

        session.start_mission(
            "distributed-smoke-1"
        )

        print("MISSION START: PASS")

        for index, action in enumerate(
            ("FORWARD", "TURN_LEFT", "TURN_RIGHT"),
            1,
        ):

            response = session.request_action(
                action,
                simulated_perception_valid=True,
            )

            session.verify_action(
                simulated_stop_verified=True,
            )

            print(
                f"ACTION {index}: {action} | "
                f"ID: {response['command_id']} | "
                "VERIFIED IN MODEL"
            )

        session.complete_mission(
            simulated_goal_verified=True,
        )

        assert session.completed
        assert session.completed_actions == 3
        assert not client.connected
        assert not heartbeat.thread.is_alive()

        result = "PASS"

    except Exception as exc:  # noqa: BLE001

        failure = str(exc)
        session.fail(failure)

        print("ERROR:", failure)

    finally:

        session.close()

        report = {
            "version": "V420.4.4.2",
            "mode": "DISTRIBUTED_SIMULATION_ONLY",
            "result": result,
            "failure": failure,
            "session": session.status(),
            "physical_commands_sent": 0,
            "physical_motion_enabled": False,
            "navigation_authorized": False,
        }

        output = Path(
            "evidencias/missoes/"
            "V420442_DISTRIBUTED_SMOKE_"
            + datetime.now().strftime(
                "%Y%m%d_%H%M%S_%f"
            )
            + ".json"
        )

        output.parent.mkdir(
            parents=True,
            exist_ok=True,
        )

        output.write_text(
            json.dumps(
                report,
                indent=2,
                allow_nan=False,
            ) + "\n"
        )

        print("=" * 65)
        print("DISTRIBUTED SMOKE TEST:", result)
        print("SESSION STATE:", session.state)
        print("SIMULATED ACTIONS:", session.completed_actions)
        print("PHYSICAL COMMANDS SENT: 0")
        print("REPORT:", output)

    return 0 if result == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())

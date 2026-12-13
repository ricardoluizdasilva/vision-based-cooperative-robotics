"""V420.4.4.5b - Distributed disconnection experiments.

Simulation only. No physical actuator access.
"""

import argparse
import json
import os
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


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--experiment",
        required=True,
        choices=["exp54b", "exp54c"],
    )

    parser.add_argument(
        "--port",
        type=int,
        default=18768,
    )

    args = parser.parse_args()

    mission_id = {
        "exp54b": "exp54b-tunnel-loss",
        "exp54c": "exp54c-client-loss",
    }[args.experiment]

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

    try:

        session.connect()
        session.start_mission(mission_id)

        session.request_action(
            "FORWARD",
            simulated_perception_valid=True,
        )

        session.verify_action(
            simulated_stop_verified=True,
        )

        print("MODE: SIMULATION ONLY", flush=True)
        print("EXPERIMENT:", args.experiment, flush=True)
        print("MISSION ID:", mission_id, flush=True)
        print("CLIENT PID:", os.getpid(), flush=True)
        print("SIMULATED ACTIONS: 1", flush=True)

        print(
            "READY FOR DISCONNECTION TEST",
            flush=True,
        )

        if args.experiment == "exp54c":

            print(
                "AUTOMATIC CLIENT TERMINATION IN 3 SECONDS",
                flush=True,
            )

            time.sleep(3.0)

            print(
                "INJECTING SIGKILL INTO EXPERIMENTAL CLIENT",
                flush=True,
            )

            os.kill(os.getpid(), 9)

        started = time.monotonic()

        while time.monotonic() - started < 45.0:

            state = heartbeat.status()

            if (
                state["fault_reason"] is not None
                or client.fault_latched
            ):

                print(
                    "COMMUNICATION FAILURE DETECTED",
                    flush=True,
                )

                print(json.dumps(
                    client.status(),
                    indent=2,
                ))

                print(json.dumps(
                    heartbeat.status(),
                    indent=2,
                ))

                assert client.fault_latched
                assert not client.connected

                session.fail(
                    "DISTRIBUTED_COMMUNICATION_LOST"
                )

                print(
                    "LOCAL FAULT HANDLING: PASS",
                    flush=True,
                )

                print(
                    "PHYSICAL COMMANDS SENT: 0",
                    flush=True,
                )

                return 0

            time.sleep(0.05)

        print("NO DISCONNECTION OBSERVED")

        return 1

    finally:
        session.close()


if __name__ == "__main__":
    raise SystemExit(main())

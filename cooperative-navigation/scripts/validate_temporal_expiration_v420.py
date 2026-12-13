"""EXP58C - Distributed temporal expiration test.

Simulation only. No physical actuator access.
"""

import argparse
import time

from src.execution.autonomous_mission_client import (
    AutonomousMissionClient,
)
from src.execution.autonomous_mission_heartbeat import (
    AutonomousMissionHeartbeat,
)
from src.execution.live_temporal_codec import (
    LiveTemporalCodec,
)
from src.execution.live_temporal_session import (
    LiveTemporalSession,
)


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument("--mission-id", required=True)

    args = parser.parse_args()

    client = AutonomousMissionClient(
        host="127.0.0.1",
        port=18769,
        timeout_s=0.2,
    )

    client.codec = LiveTemporalCodec()

    heartbeat = AutonomousMissionHeartbeat(
        client,
        interval_s=0.2,
    )

    session = LiveTemporalSession(
        client,
        heartbeat,
    )

    print("EXP58C - TEMPORAL EXPIRATION")
    print("MODE: SIMULATION ONLY")

    try:

        session.connect()
        session.start_mission(args.mission_id)

        grant = session.request_challenge()

        print("CHALLENGE RECEIVED")
        print("TTL MS:", grant["ttl_ms"])

        print("WAITING 650 MS")
        time.sleep(0.65)

        # Direct protocol-level negative test.
        # All hardware remains simulated.
        try:

            client.request(
                "MISSION_ACTION_LIVE",
                {
                    "mission_id": args.mission_id,
                    "action": "TURN_RIGHT",
                    "nonce": grant["nonce"],
                    "visual_session": "expiration-test",
                    "frame_id": 1,
                    "simulated_perception_valid": True,
                },
            )

        except (RuntimeError, OSError) as error:

            print("CLIENT REJECTION:", error)
            print("CLIENT NEGATIVE TEST: COMPLETE")
            print("SERVER EVIDENCE REQUIRED")
            print("PHYSICAL COMMANDS SENT: 0")

            return 0

        raise RuntimeError(
            "EXPIRED_ACTION_UNEXPECTEDLY_ACCEPTED"
        )

    finally:

        heartbeat.stop()
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())

"""V420.4.5b - Temporal autonomous mission session.

Simulation only.
Physical movement remains disabled.
"""

from src.execution.autonomous_mission_session import (
    AutonomousMissionSession,
)
from src.execution.live_temporal_codec import (
    LiveTemporalCodec,
)
from src.safety.sensor_freshness import boottime_ns


class LiveTemporalSession(AutonomousMissionSession):

    TTL_NS = 500_000_000

    def __init__(self, client, heartbeat):

        super().__init__(client, heartbeat)

        if type(client.codec) is not LiveTemporalCodec:
            raise TypeError("TEMPORAL_CODEC_REQUIRED")

        self.challenge = None
        self.challenge_requested_ns = None
        self.challenge_received_ns = None
        self.challenge_consumed = False

    def request_challenge(self):

        with self.lock:

            try:

                self.require_state("MISSION_ACTIVE")
                self.check_communication()

                if self.challenge is not None:
                    raise RuntimeError(
                        "SECOND_CHALLENGE_FORBIDDEN"
                    )

                self.challenge_requested_ns = (
                    boottime_ns()
                )

                response = self.client.request(
                    "MISSION_CHALLENGE",
                    {
                        "mission_id": self.mission_id,
                    },
                )

                self.challenge_received_ns = (
                    boottime_ns()
                )

                if (
                    self.challenge_received_ns
                    - self.challenge_requested_ns
                    >= self.TTL_NS
                ):
                    raise RuntimeError(
                        "CHALLENGE_ALREADY_EXPIRED"
                    )

                payload = response["payload"]

                self.challenge = {
                    "nonce": payload["nonce"],
                    "allowed_actions": tuple(
                        payload["allowed_actions"]
                    ),
                    "ttl_ms": payload["ttl_ms"],
                }

                return {
                    **self.challenge,
                    "received_boottime_ns": (
                        self.challenge_received_ns
                    ),
                }

            except BaseException as exc:

                self.fail(f"CHALLENGE_FAILED: {exc}")
                raise

    def request_action(
        self,
        action,
        *,
        simulated_perception_valid,
    ):

        self.fail("TEMPORAL_AUTHORIZATION_REQUIRED")

        raise RuntimeError(
            "TEMPORAL_AUTHORIZATION_REQUIRED"
        )

    def request_live_action(self, observation):

        with self.lock:

            try:

                self.require_state("MISSION_ACTIVE")
                self.check_communication()

                if (
                    self.challenge is None
                    or self.challenge_consumed
                ):
                    raise RuntimeError(
                        "CHALLENGE_NOT_AVAILABLE"
                    )

                if (
                    type(observation["physical_commands_sent"])
                    is not int
                    or observation["physical_commands_sent"] != 0
                    or observation["physical_motion_authorized"]
                    is not False
                    or observation["navigation_authorized"]
                    is not False
                ):
                    raise RuntimeError(
                        "UNEXPECTED_PHYSICAL_AUTHORIZATION"
                    )

                decision = observation["decision"]

                if decision["navigation_authorized"] is not False:
                    raise RuntimeError(
                        "UNEXPECTED_NAVIGATION_AUTHORIZATION"
                    )

                action = decision["action"]

                if action not in self.challenge["allowed_actions"]:
                    raise RuntimeError(
                        "ACTION_OUTSIDE_SCOPE"
                    )

                timestamp = observation[
                    "sensor_timestamp_ns"
                ]

                now = boottime_ns()

                if (
                    type(timestamp) is not int
                    or not (
                        self.challenge_received_ns
                        < timestamp <= now
                    )
                ):
                    raise RuntimeError(
                        "OBSERVATION_NOT_POST_CHALLENGE"
                    )

                if now - timestamp >= self.TTL_NS:
                    raise RuntimeError("STALE_OBSERVATION")

                if (
                    now - self.challenge_requested_ns
                    >= self.TTL_NS
                ):
                    raise RuntimeError(
                        "LOCAL_CHALLENGE_BUDGET_EXPIRED"
                    )

                payload = {
                    "mission_id": self.mission_id,
                    "action": action,
                    "nonce": self.challenge["nonce"],
                    "visual_session": observation["session"],
                    "frame_id": observation["frame_id"],
                    "simulated_perception_valid": True,
                }

                # Single attempt, including communication
                # failure. Automatic retry is forbidden.
                self.challenge_consumed = True

                response = self.client.request(
                    "MISSION_ACTION_LIVE",
                    payload,
                )

                self.pending_action_id = (
                    response["command_id"]
                )

                self.state = "VERIFY_PENDING"

                return response

            except BaseException as exc:

                self.fail(f"LIVE_ACTION_FAILED: {exc}")
                raise

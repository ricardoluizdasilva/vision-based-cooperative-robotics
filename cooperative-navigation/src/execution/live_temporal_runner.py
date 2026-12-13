"""V420.4.5b - Live temporal distributed simulation.

Real visual perception and autonomous planning.
Simulated authorization and action verification only.
No physical actuator access.
"""

from src.execution.live_temporal_session import (
    LiveTemporalSession,
)
from src.safety.sensor_freshness import boottime_ns


class LiveTemporalRunner:

    VERSION = "V420.4.5b"

    TTL_NS = 500_000_000

    def __init__(self, session, feedback):

        if type(session) is not LiveTemporalSession:
            raise TypeError("TEMPORAL_SESSION_REQUIRED")

        self.session = session
        self.feedback = feedback

        self.started = False
        self.failed = False

    def run(self, *, mission_id):

        if self.started:
            raise RuntimeError("RUNNER_REUSE_FORBIDDEN")

        self.started = True

        try:

            self.session.connect()
            self.session.start_mission(mission_id)

            challenge_started_ns = boottime_ns()

            grant = self.session.request_challenge()

            challenge_received_ns = grant[
                "received_boottime_ns"
            ]

            if (
                type(challenge_received_ns) is not int
                or challenge_received_ns < challenge_started_ns
            ):
                raise RuntimeError(
                    "INVALID_CHALLENGE_TIMESTAMP"
                )

            observation_started_ns = boottime_ns()

            # Reuse the existing observation cutoff.
            # No physical stop is being claimed.
            observation = self.feedback.next_decision(
                after_stop_ns=challenge_received_ns
            )

            decision_finished_ns = boottime_ns()

            sensor_timestamp_ns = observation[
                "sensor_timestamp_ns"
            ]

            if (
                type(sensor_timestamp_ns) is not int
                or not (
                    challenge_received_ns
                    < sensor_timestamp_ns
                    <= decision_finished_ns
                )
            ):
                raise RuntimeError(
                    "OBSERVATION_NOT_POST_CHALLENGE"
                )

            if (
                decision_finished_ns - challenge_started_ns
                >= self.TTL_NS
            ):
                raise RuntimeError(
                    "CHALLENGE_BUDGET_EXPIRED_BEFORE_DISPATCH"
                )

            dispatch_started_ns = boottime_ns()

            response = self.session.request_live_action(
                observation
            )

            ack_received_ns = boottime_ns()

            if (
                ack_received_ns - challenge_started_ns
                >= self.TTL_NS
            ):
                raise RuntimeError(
                    "LOCAL_BUDGET_EXPIRED_AFTER_ACK"
                )

            self.session.verify_action(
                simulated_stop_verified=True,
            )

            report = {
                "version": self.VERSION,
                "mode": "LIVE_TEMPORAL_SIMULATION",
                "mission_id": mission_id,
                "visual_session": observation["session"],
                "frame_id": observation["frame_id"],
                "action": observation["decision"]["action"],
                "command_id": response["command_id"],
                "observation_and_decision": observation,
                "challenge_roundtrip_ms": (
                    challenge_received_ns
                    - challenge_started_ns
                ) / 1e6,
                "post_challenge_capture_wait_ms": (
                    sensor_timestamp_ns
                    - challenge_received_ns
                ) / 1e6,
                "observation_and_planning_ms": (
                    decision_finished_ns
                    - observation_started_ns
                ) / 1e6,
                "sensor_age_at_decision_ms": (
                    decision_finished_ns
                    - sensor_timestamp_ns
                ) / 1e6,
                "action_roundtrip_ms": (
                    ack_received_ns
                    - dispatch_started_ns
                ) / 1e6,
                "challenge_to_action_ack_ms": (
                    ack_received_ns
                    - challenge_started_ns
                ) / 1e6,
                "local_remaining_budget_ms": (
                    self.TTL_NS
                    - (
                        ack_received_ns
                        - challenge_started_ns
                    )
                ) / 1e6,
                "post_challenge_observation": True,
                "simulated_action_verified": True,
                "mechanical_stop_verified": False,
                "physical_commands_sent": 0,
                "physical_motion_enabled": False,
                "navigation_authorized": False,
                "goal_completion_claimed": False,
                "result": "PASS",
            }

            return report

        except BaseException:

            self.failed = True
            raise

        finally:

            # End the experimental session without
            # claiming that the destination was reached.
            self.session.close()

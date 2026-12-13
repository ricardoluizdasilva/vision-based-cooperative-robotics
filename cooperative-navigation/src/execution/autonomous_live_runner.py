"""V420.4.5a - Live perception and distributed simulation.

No physical actuation or mechanical stop certification.
"""

import math
import time

from src.execution.autonomous_mission_session import (
    AutonomousMissionSession,
)
from src.safety.sensor_freshness import boottime_ns


class AutonomousLiveRunner:

    ACTIONS = frozenset({
        "FORWARD",
        "TURN_LEFT",
        "TURN_RIGHT",
    })

    MAX_SENSOR_AGE_MS = 500.0

    # Experimental reserve for simulated KRCP authorization.
    MIN_DISPATCH_MARGIN_MS = 25.0

    def __init__(self, session, feedback):

        if type(session) is not AutonomousMissionSession:
            raise TypeError("MISSION_SESSION_REQUIRED")

        self.session = session
        self.feedback = feedback

        self.started = False
        self.failed = False

    def validate_decision(self, result):

        if (
            result["physical_commands_sent"] != 0
            or result["physical_motion_authorized"] is not False
            or result["navigation_authorized"] is not False
        ):
            raise RuntimeError(
                "UNEXPECTED_PHYSICAL_AUTHORIZATION"
            )

        decision = result["decision"]

        if decision["navigation_authorized"] is not False:
            raise RuntimeError(
                "UNEXPECTED_NAVIGATION_AUTHORIZATION"
            )

        if decision["action"] not in self.ACTIONS:
            raise RuntimeError("INVALID_LIVE_ACTION")

        timestamp = result["sensor_timestamp_ns"]

        if type(timestamp) is not int or timestamp <= 0:
            raise RuntimeError("INVALID_SENSOR_TIMESTAMP")

        age_ms = (boottime_ns() - timestamp) / 1e6

        if (
            not math.isfinite(age_ms)
            or age_ms < 0
            or age_ms > self.MAX_SENSOR_AGE_MS
        ):
            raise RuntimeError("STALE_OR_INVALID_LIVE_DECISION")

        return age_ms

    def run(self, *, mission_id):

        if self.started:
            raise RuntimeError("LIVE_RUNNER_REUSE_FORBIDDEN")

        self.started = True

        try:

            self.session.connect()
            self.session.start_mission(mission_id)

            started = time.monotonic_ns()

            observation = self.feedback.next_decision()

            decision_duration_ms = (
                time.monotonic_ns() - started
            ) / 1e6

            self.session.check_communication()

            age_before = self.validate_decision(observation)

            remaining = (
                self.MAX_SENSOR_AGE_MS - age_before
            )

            if remaining < self.MIN_DISPATCH_MARGIN_MS:
                raise RuntimeError(
                    "INSUFFICIENT_FRESHNESS_MARGIN"
                )

            action = observation["decision"]["action"]

            dispatch_started = time.monotonic_ns()

            response = self.session.request_action(
                action,
                simulated_perception_valid=True,
            )

            dispatch_ms = (
                time.monotonic_ns() - dispatch_started
            ) / 1e6

            age_after = self.validate_decision(observation)

            # This verifies the simulated transaction only.
            # It is not evidence of physical stopping.
            self.session.verify_action(
                simulated_stop_verified=True,
            )

            return {
                "version": "V420.4.5a",
                "mode": "LIVE_PERCEPTION_KRCP_SIMULATION",
                "mission_id": mission_id,
                "observation_and_decision": observation,
                "action": action,
                "command_id": response["command_id"],
                "decision_duration_ms": decision_duration_ms,
                "sensor_age_before_dispatch_ms": age_before,
                "dispatch_duration_ms": dispatch_ms,
                "sensor_age_after_ack_ms": age_after,
                "remaining_freshness_after_ack_ms": (
                    self.MAX_SENSOR_AGE_MS - age_after
                ),
                "simulated_action_verified": True,
                "mechanical_stop_verified": False,
                "physical_commands_sent": 0,
                "physical_motion_enabled": False,
                "navigation_authorized": False,
                "goal_completion_claimed": False,
                "result": "PASS",
            }

        except BaseException:

            self.failed = True
            raise

        finally:

            # An unfinished experimental mission must be
            # closed without claiming goal completion.
            self.session.close()

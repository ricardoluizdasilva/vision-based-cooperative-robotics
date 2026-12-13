"""V420 - Live feedback for autonomous object missions.

Read-only integration.
Physical execution is not enabled by this component.
"""

import math
from dataclasses import asdict

from src.safety.sensor_freshness import (
    boottime_ns,
    validate_sensor_freshness,
)


class AutonomousFeedback:

    def __init__(self, manager, feedback):

        self.manager = manager
        self.feedback = feedback

        self.initialized = False
        self.failed = False

        self.previous_observation = None
        self.previous_decision = None

    def next_decision(self, *, after_stop_ns=None):

        if self.failed:
            raise RuntimeError("FEEDBACK_FAULT_LATCHED")

        try:
            return self._next_decision(
                after_stop_ns=after_stop_ns
            )

        except Exception:
            self.failed = True
            raise

    def _next_decision(self, *, after_stop_ns):

        if self.initialized and after_stop_ns is None:
            raise RuntimeError(
                "POST_STOP_TIMESTAMP_REQUIRED"
            )

        observation = self.feedback.observe(
            after_stop_ns=after_stop_ns,
            timeout_s=5.0,
        )

        state = observation["perception"]

        valid, reason = validate_sensor_freshness(
            state,
            max_age_ms=500,
            after_stop_ns=after_stop_ns,
            now_ns=boottime_ns(),
        )

        if not valid:
            raise RuntimeError(reason)

        pose = observation["pose"]

        thymio = state["robots"]["0"]

        if thymio["inside_arena"] is not True:
            raise RuntimeError(
                "THYMIO_OUTSIDE_ARENA"
            )

        thymio_position = (
            float(thymio["x_cm"]),
            float(thymio["y_cm"]),
        )

        if not all(
            math.isfinite(value)
            for value in thymio_position
        ):
            raise RuntimeError(
                "INVALID_THYMIO_POSITION"
            )

        if not self.initialized:

            initial = self.manager.mission["poses"]["1"]

            initial_position = (
                initial["x_cm"],
                initial["y_cm"],
            )

            displacement = math.dist(
                initial_position,
                (pose.x_cm, pose.y_cm),
            )

            if displacement > 2.0:
                raise RuntimeError(
                    "INITIAL_ROBOT_POSITION_CHANGED"
                )

        decision = self.manager.next_step(
            pose,
            thymio_position,
        )

        valid, reason = validate_sensor_freshness(
            state,
            max_age_ms=500,
            after_stop_ns=after_stop_ns,
            now_ns=boottime_ns(),
        )

        if not valid:
            raise RuntimeError(reason)

        result = {
            "version": "V420.3",
            "pose": asdict(pose),
            "thymio_position_cm": thymio_position,
            "session": observation["session"],
            "frame_id": observation["frame_id"],
            "sensor_timestamp_ns": (
                observation["sensor_timestamp_ns"]
            ),
            "after_stop_ns": after_stop_ns,
            "decision": decision,
            "physical_commands_sent": 0,
            "physical_motion_authorized": False,
            "navigation_authorized": False,
        }

        self.initialized = True

        self.previous_observation = observation
        self.previous_decision = result

        return result

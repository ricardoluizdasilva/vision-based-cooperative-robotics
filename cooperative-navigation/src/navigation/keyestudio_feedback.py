"""V417.5.3 - Keyestudio visual navigation feedback.

Read-only perception integration.
No network or physical motor access.
"""

import math
import time

from src.navigation.incremental_controller import Pose
from src.safety.sensor_freshness import (
    boottime_ns,
    validate_sensor_freshness,
)


class KeyestudioVisualFeedback:

    def __init__(self, characterizer):

        self.characterizer = characterizer
        self.session = None
        self.last_frame = None
        self.last_sensor_timestamp = None

    def observe(
        self,
        *,
        after_stop_ns=None,
        timeout_s=5.0,
    ):

        if not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError("INVALID_OBSERVATION_TIMEOUT")

        deadline = time.monotonic() + timeout_s

        while time.monotonic() < deadline:

            try:
                state = self.characterizer.read()

            except (RuntimeError, OSError, ValueError):
                time.sleep(0.02)
                continue

            valid, reason = validate_sensor_freshness(
                state,
                max_age_ms=500,
                after_stop_ns=after_stop_ns,
                now_ns=boottime_ns(),
            )

            if not valid:
                time.sleep(0.02)
                continue

            if state.get("localization_valid") is not True:
                raise RuntimeError("INVALID_LOCALIZATION")

            if state.get("navigation_authorized") is not False:
                raise RuntimeError("UNEXPECTED_AUTHORIZATION")

            session = state["session"]
            frame = state["frame_id"]
            timestamp = state["sensor_timestamp_ns"]

            if self.session is not None:

                if session != self.session:
                    raise RuntimeError("LOCALIZATION_SESSION_CHANGED")

            if self.last_frame is not None:

                if frame <= self.last_frame:
                    time.sleep(0.02)
                    continue

            if self.last_sensor_timestamp is not None:

                if timestamp <= self.last_sensor_timestamp:
                    time.sleep(0.02)
                    continue

            robot = state["robots"]["1"]

            if robot.get("inside_arena") is not True:
                raise RuntimeError("ROBOT_OUTSIDE_ARENA")

            pose = Pose(
                float(robot["x_cm"]),
                float(robot["y_cm"]),
                float(robot["robot_heading_deg"]),
            )

            if not all(
                math.isfinite(value)
                for value in (
                    pose.x_cm,
                    pose.y_cm,
                    pose.heading_deg,
                )
            ):
                raise RuntimeError("INVALID_ROBOT_POSE")

            self.session = session
            self.last_frame = frame
            self.last_sensor_timestamp = timestamp

            return {
                "pose": pose,
                "session": session,
                "frame_id": frame,
                "sensor_timestamp_ns": timestamp,
                "after_stop_ns": after_stop_ns,
                "perception": state,
                "navigation_authorized": False,
            }

        raise RuntimeError("FRESH_OBSERVATION_TIMEOUT")

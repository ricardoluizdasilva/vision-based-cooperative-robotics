"""Visual motion characterization without motor access."""

import json
import math
import statistics
import time
from pathlib import Path

from src.safety.sensor_freshness import (
    validate_sensor_freshness,
)


def angular_difference(final, initial):

    return (final - initial + 180) % 360 - 180


def circular_mean(angles):

    return math.degrees(
        math.atan2(
            sum(math.sin(math.radians(a)) for a in angles),
            sum(math.cos(math.radians(a)) for a in angles),
        )
    ) % 360


def calculate_motion(before, after, duration_ms):

    if duration_ms <= 0:
        raise ValueError("INVALID_DURATION")

    dx = after["x_cm"] - before["x_cm"]
    dy = after["y_cm"] - before["y_cm"]

    heading = math.radians(
        before["heading_deg"]
    )

    longitudinal = (
        dx * math.cos(heading)
        + dy * math.sin(heading)
    )

    lateral = (
        -dx * math.sin(heading)
        + dy * math.cos(heading)
    )

    distance = math.hypot(dx, dy)

    rotation = angular_difference(
        after["heading_deg"],
        before["heading_deg"],
    )

    return {
        "dx_cm": dx,
        "dy_cm": dy,
        "displacement_cm": distance,
        "longitudinal_displacement_cm": longitudinal,
        "lateral_displacement_cm": lateral,
        "rotation_deg": rotation,
        "equivalent_linear_speed_cm_s": (
            longitudinal / (duration_ms / 1000)
        ),
        "equivalent_angular_speed_deg_s": (
            rotation / (duration_ms / 1000)
        ),
    }


class VisualCharacterizer:

    def __init__(
        self,
        state_path,
        validator,
        max_sensor_age_ms=500,
    ):

        self.state_path = Path(state_path)
        self.validator = validator

        self.max_sensor_age_ms = max_sensor_age_ms

        self.session = None
        self.last_frame = -1
        self.last_sensor_timestamp = -1

    def read(self, after_stop_ns=None):

        state = json.loads(
            self.state_path.read_text()
        )

        valid, reason = (
            self.validator.validate_perception(
                state,
                time.monotonic_ns(),
            )
        )

        if not valid:
            raise RuntimeError(reason)

        valid, reason = validate_sensor_freshness(
            state,
            max_age_ms=self.max_sensor_age_ms,
            after_stop_ns=after_stop_ns,
        )

        if not valid:
            raise RuntimeError(reason)

        if state["version"] != "V421.0.2-experimental":
            raise RuntimeError(
                "UNEXPECTED_LOCALIZATION_VERSION"
            )

        if state.get("model") != "GROUND_RAW_DYNAMIC":
            raise RuntimeError("UNEXPECTED_GEOMETRY_MODEL")

        if set(state.get("fixed_references", [])) != {10, 11, 12, 13}:
            raise RuntimeError("FOUR_REFERENCES_REQUIRED")

        if state.get("physical_commands_sent") != 0:
            raise RuntimeError("UNEXPECTED_PRODUCER_ACTUATION")

        if state["navigation_authorized"] is not False:
            raise RuntimeError(
                "UNEXPECTED_PHYSICAL_AUTHORIZATION"
            )

        if self.session is None:
            self.session = state["session"]

        if state["session"] != self.session:
            raise RuntimeError("SESSION_CHANGED")

        return state

    def collect(
        self,
        samples=10,
        after_stop_ns=None,
        timeout_s=10,
        on_wait=None,
    ):

        observations = []

        deadline = time.monotonic() + timeout_s

        while len(observations) < samples:

            if time.monotonic() >= deadline:
                raise RuntimeError(
                    "POSE_COLLECTION_TIMEOUT"
                )

            if on_wait is not None:
                on_wait()

            try:
                state = self.read(
                    after_stop_ns=after_stop_ns
                )

            except RuntimeError as error:

                reason = str(error)

                if reason == "STALE_SENSOR_FRAME":

                    # Collection is performed with motors stopped.
                    # Never accept an expired observation.
                    # Wait for the next publication within
                    # the original collection timeout.

                    time.sleep(0.02)

                    continue

                if (
                    after_stop_ns is not None
                    and reason == "FRAME_ACQUIRED_BEFORE_STOP"
                ):
                    time.sleep(0.02)
                    continue

                raise

            frame = state["frame_id"]
            sensor = state["sensor_timestamp_ns"]

            if frame < self.last_frame:
                raise RuntimeError("FRAME_REGRESSION")

            if sensor < self.last_sensor_timestamp:
                raise RuntimeError("SENSOR_TIME_REGRESSION")

            if frame == self.last_frame:

                time.sleep(0.02)
                continue

            if sensor <= self.last_sensor_timestamp:
                raise RuntimeError(
                    "SENSOR_TIMESTAMP_NOT_NEW"
                )

            if (
                self.last_frame >= 0
                and frame != self.last_frame + 1
            ):
                observations.clear()

            self.last_frame = frame
            self.last_sensor_timestamp = sensor

            observations.append({
                "frame_id": frame,
                "sensor_timestamp_ns": sensor,
                "robots": state["robots"],
            })

            time.sleep(0.02)

        poses = {}

        for robot_id in ("0", "1"):

            robots = [
                item["robots"][robot_id]
                for item in observations
            ]

            x = [r["x_cm"] for r in robots]
            y = [r["y_cm"] for r in robots]

            heading = circular_mean([
                r["robot_heading_deg"]
                for r in robots
            ])

            poses[robot_id] = {
                "x_cm": statistics.mean(x),
                "y_cm": statistics.mean(y),
                "heading_deg": heading,
                "std_x_cm": statistics.pstdev(x),
                "std_y_cm": statistics.pstdev(y),
            }

        return {
            "session": self.session,
            "samples": observations,
            "poses": poses,
        }

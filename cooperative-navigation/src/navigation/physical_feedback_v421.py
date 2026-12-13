"""Experimental physical-trial visual supervision."""

import math
import time

from src.navigation.characterization_v421 import (
    VisualCharacterizer,
)


def require(condition, reason):

    if not condition:
        raise RuntimeError(reason)


def position(robot):

    return robot["x_cm"], robot["y_cm"]


def rotation(a, b):

    return (
        b["robot_heading_deg"]
        - a["robot_heading_deg"]
        + 180
    ) % 360 - 180


def distance(a, b):

    return math.dist(position(a), position(b))


class PhysicalFeedback(VisualCharacterizer):

    def read(self, after_stop_ns=None):

        state = super().read(
            after_stop_ns=after_stop_ns
        )

        for robot in state["robots"].values():

            require(
                robot["inside_arena"] is True,
                "ROBOT_OUTSIDE_ARENA",
            )

            require(
                0 <= robot["marker_size_max_error_percent"]
                <= 5,
                "ROBOT_MARKER_GEOMETRY_INVALID",
            )

            require(
                all(
                    math.isfinite(robot[key])
                    for key in (
                        "x_cm",
                        "y_cm",
                        "robot_heading_deg",
                    )
                ),
                "NONFINITE_POSE",
            )

        return state

    def fresh(self, cutoff_ns, on_wait=None):

        deadline = time.monotonic() + 0.4

        while time.monotonic() < deadline:

            if on_wait is not None:
                on_wait()

            try:

                state = self.read(
                    after_stop_ns=cutoff_ns
                )

            except RuntimeError as error:

                if str(error) == "FRAME_ACQUIRED_BEFORE_STOP":

                    time.sleep(0.005)

                    continue

                raise

            if (
                state["sensor_timestamp_ns"] > cutoff_ns
                and state["frame_id"] > self.last_frame
            ):

                self.last_frame = state["frame_id"]

                return state

            time.sleep(0.005)

        raise RuntimeError("FRESH_FRAME_TIMEOUT")


def verify_stationary(before, after):

    for rid in ("0", "1"):

        a = before["robots"][rid]
        b = after["robots"][rid]

        require(
            distance(a, b) <= 0.5,
            f"ROBOT_NOT_STATIONARY:{rid}",
        )

        require(
            abs(rotation(a, b)) <= 3,
            f"UNEXPECTED_ROTATION:{rid}",
        )


def verify_forward(before, after, moving_robot):

    other = "1" if moving_robot == "0" else "0"

    a = before["robots"][moving_robot]
    b = after["robots"][moving_robot]

    dx = b["x_cm"] - a["x_cm"]
    dy = b["y_cm"] - a["y_cm"]

    heading = math.radians(a["robot_heading_deg"])

    longitudinal = (
        dx * math.cos(heading)
        + dy * math.sin(heading)
    )

    lateral = (
        -dx * math.sin(heading)
        + dy * math.cos(heading)
    )

    require(
        0.3 <= longitudinal <= 2.5,
        "UNEXPECTED_FORWARD_DISPLACEMENT",
    )

    require(
        distance(a, b) <= 2.5,
        "EXCESSIVE_TOTAL_DISPLACEMENT",
    )

    require(
        abs(lateral) <= 0.75,
        "EXCESSIVE_LATERAL_DISPLACEMENT",
    )

    require(
        abs(rotation(a, b)) <= 5,
        "EXCESSIVE_FORWARD_ROTATION",
    )

    other_before = before["robots"][other]
    other_after = after["robots"][other]

    require(
        distance(other_before, other_after) <= 0.5
        and abs(
            rotation(other_before, other_after)
        ) <= 3,
        "UNAUTHORIZED_ROBOT_MOVEMENT",
    )

    return {
        "robot_id": moving_robot,
        "longitudinal_cm": longitudinal,
        "lateral_cm": lateral,
        "rotation_deg": rotation(a, b),
    }

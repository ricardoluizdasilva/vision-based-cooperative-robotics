"""V408 - Incremental navigation decision controller.

Pure decision logic.
No physical motor access.
"""

import math

from dataclasses import dataclass
from enum import Enum


class Action(str, Enum):

    FORWARD = "FORWARD"
    TURN_LEFT = "TURN_LEFT"
    TURN_RIGHT = "TURN_RIGHT"
    GOAL_REACHED = "GOAL_REACHED"
    STOP = "STOP"


@dataclass(frozen=True)
class Pose:

    x_cm: float
    y_cm: float
    heading_deg: float


@dataclass(frozen=True)
class Waypoint:

    x_cm: float
    y_cm: float


@dataclass(frozen=True)
class MotionProfile:

    forward_cm: float
    left_deg: float
    right_deg: float
    duration_ms: int

    def __post_init__(self):

        values = (
            self.forward_cm,
            self.left_deg,
            self.right_deg,
        )

        if not all(math.isfinite(v) for v in values):
            raise ValueError("INVALID_MOTION_PROFILE")

        if not (
            self.forward_cm > 0
            and self.left_deg > 0
            and self.right_deg < 0
            and self.duration_ms > 0
        ):
            raise ValueError("INVALID_MOTION_PROFILE")


@dataclass(frozen=True)
class Decision:

    action: Action
    distance_cm: float
    target_heading_deg: float
    heading_error_deg: float
    reason: str


def normalize_angle(angle):

    return (angle + 180) % 360 - 180


class IncrementalController:

    def __init__(
        self,
        profile,
        goal_tolerance_cm=2.0,
        heading_tolerance_deg=5.0,
    ):

        if not (
            math.isfinite(goal_tolerance_cm)
            and goal_tolerance_cm > 0
            and math.isfinite(heading_tolerance_deg)
            and 0 < heading_tolerance_deg < 180
        ):
            raise ValueError("INVALID_TOLERANCE")

        self.profile = profile

        self.goal_tolerance_cm = goal_tolerance_cm

        self.heading_tolerance_deg = max(
            heading_tolerance_deg,
            abs(profile.left_deg) / 2,
            abs(profile.right_deg) / 2,
        )

    def decide(self, pose, waypoint):

        values = (
            pose.x_cm,
            pose.y_cm,
            pose.heading_deg,
            waypoint.x_cm,
            waypoint.y_cm,
        )

        if not all(math.isfinite(v) for v in values):

            return Decision(
                Action.STOP,
                0.0,
                0.0,
                0.0,
                "INVALID_POSE_OR_WAYPOINT",
            )

        dx = waypoint.x_cm - pose.x_cm
        dy = waypoint.y_cm - pose.y_cm

        distance = math.hypot(dx, dy)

        if distance <= self.goal_tolerance_cm:

            return Decision(
                Action.GOAL_REACHED,
                distance,
                pose.heading_deg % 360,
                0.0,
                "WITHIN_GOAL_TOLERANCE",
            )

        target = math.degrees(
            math.atan2(dy, dx)
        ) % 360

        error = normalize_angle(
            target - pose.heading_deg
        )

        if abs(error) <= self.heading_tolerance_deg:

            action = Action.FORWARD
            reason = "HEADING_ALIGNED"

        elif error > 0:

            action = Action.TURN_LEFT
            reason = "POSITIVE_HEADING_ERROR"

        else:

            action = Action.TURN_RIGHT
            reason = "NEGATIVE_HEADING_ERROR"

        return Decision(
            action,
            distance,
            target,
            error,
            reason,
        )

"""V410.1 - Experimental robot motion model.

Nominal pose prediction using measured motion components.
Simulation and planning only.
"""

import json
import math

from dataclasses import dataclass
from pathlib import Path

from src.navigation.incremental_controller import (
    Action,
    Pose,
    MotionProfile,
)


@dataclass(frozen=True)
class MotionDelta:

    longitudinal_cm: float
    lateral_cm: float
    rotation_deg: float
    duration_ms: int
    sample_count: int
    observed_max_displacement_cm: float


class ExperimentalMotionModel:

    def __init__(self, path):

        self.path = Path(path)

        self.config = json.loads(
            self.path.read_text()
        )

        if self.config.get("navigation_authorized") is not False:

            raise ValueError(
                "PHYSICAL_AUTHORIZATION_FORBIDDEN"
            )

        self.actions = {}

        for action in (
            Action.FORWARD,
            Action.TURN_LEFT,
            Action.TURN_RIGHT,
        ):

            entry = self.config["actions"][action.value]
            metrics = entry["metrics"]

            delta = MotionDelta(
                longitudinal_cm=metrics[
                    "longitudinal_displacement_cm"
                ]["mean"],
                lateral_cm=metrics[
                    "lateral_displacement_cm"
                ]["mean"],
                rotation_deg=metrics[
                    "rotation_deg"
                ]["mean"],
                duration_ms=entry["duration_ms"],
                sample_count=entry["sample_count"],
                observed_max_displacement_cm=metrics[
                    "displacement_cm"
                ]["max"],
            )

            values = (
                delta.longitudinal_cm,
                delta.lateral_cm,
                delta.rotation_deg,
                delta.observed_max_displacement_cm,
            )

            if not all(
                math.isfinite(value)
                for value in values
            ):

                raise ValueError("NONFINITE_MOTION_MODEL")

            if delta.sample_count < 3:

                raise ValueError(
                    "INSUFFICIENT_EXPERIMENTAL_SAMPLES"
                )

            if delta.duration_ms <= 0:

                raise ValueError("INVALID_DURATION")

            self.actions[action] = delta

        if self.actions[Action.FORWARD].longitudinal_cm <= 0:

            raise ValueError("INVALID_FORWARD_MODEL")

        if self.actions[Action.TURN_LEFT].rotation_deg <= 0:

            raise ValueError("INVALID_LEFT_ROTATION")

        if self.actions[Action.TURN_RIGHT].rotation_deg >= 0:

            raise ValueError("INVALID_RIGHT_ROTATION")

        if len({
            delta.duration_ms
            for delta in self.actions.values()
        }) != 1:

            raise ValueError("INCONSISTENT_DURATION")

    def profile(self):

        forward = self.actions[Action.FORWARD]
        left = self.actions[Action.TURN_LEFT]
        right = self.actions[Action.TURN_RIGHT]

        return MotionProfile(
            forward.longitudinal_cm,
            left.rotation_deg,
            right.rotation_deg,
            forward.duration_ms,
        )

    def predict(self, pose, action):

        if action not in self.actions:

            raise ValueError("UNSUPPORTED_MOTION_ACTION")

        if not all(
            math.isfinite(value)
            for value in (
                pose.x_cm,
                pose.y_cm,
                pose.heading_deg,
            )
        ):

            raise ValueError("INVALID_POSE")

        delta = self.actions[action]

        theta = math.radians(
            pose.heading_deg
        )

        dx = (
            delta.longitudinal_cm * math.cos(theta)
            - delta.lateral_cm * math.sin(theta)
        )

        dy = (
            delta.longitudinal_cm * math.sin(theta)
            + delta.lateral_cm * math.cos(theta)
        )

        return Pose(
            pose.x_cm + dx,
            pose.y_cm + dy,
            (
                pose.heading_deg
                + delta.rotation_deg
            ) % 360,
        )

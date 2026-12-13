"""EXP59 - Experimental cooperative uncertainty.

Simulation only. No physical actuator or network access.
"""

import math
import random

from src.navigation.incremental_controller import Pose


class SpatialBiasField:
    """Experimental planar bias derived from EXP58B."""

    X_MIN = 35.0
    X_MAX = 65.0
    Y_MIN = 45.0
    Y_MAX = 85.0

    def __init__(self, report):

        model = next(
            item for item in report["results"]
            if item["model"] == "D_standard"
        )

        self.vectors = {}

        for item in model["holdout_measurements"]:

            x, y = item["physical_cm"]
            ex, ey = item["estimated_cm"]

            self.vectors[item["point"]] = (
                ex - x,
                ey - y,
            )

        if set(self.vectors) != {
            "Q1", "Q2", "Q3", "Q4"
        }:
            raise ValueError("INVALID_BIAS_REFERENCES")

        if not all(
            math.isfinite(value)
            for vector in self.vectors.values()
            for value in vector
        ):
            raise ValueError("NONFINITE_BIAS")

    def inside_calibrated_region(self, x, y):

        return (
            self.X_MIN <= x <= self.X_MAX
            and self.Y_MIN <= y <= self.Y_MAX
        )

    def evaluate(self, x, y):

        if not all(map(math.isfinite, (x, y))):
            raise ValueError("INVALID_POSITION")

        inside = self.inside_calibrated_region(x, y)

        # Synthetic continuation outside sampled region.
        u = min(1.0, max(0.0, (
            x - self.X_MIN
        ) / (self.X_MAX - self.X_MIN)))

        v = min(1.0, max(0.0, (
            y - self.Y_MIN
        ) / (self.Y_MAX - self.Y_MIN)))

        weights = {
            "Q1": (1-u)*(1-v),
            "Q2": u*(1-v),
            "Q3": u*v,
            "Q4": (1-u)*v,
        }

        dx = sum(
            weights[key] * self.vectors[key][0]
            for key in weights
        )

        dy = sum(
            weights[key] * self.vectors[key][1]
            for key in weights
        )

        return dx, dy, inside


class ExperimentalPerception:
    """Produce estimated poses from simulator truth."""

    def __init__(
        self,
        bias_field,
        position_error_cm=0.0,
        heading_error_deg=0.0,
        bias_scale=1.0,
        seed=59,
    ):

        values = (
            position_error_cm,
            heading_error_deg,
            bias_scale,
        )

        if not all(
            math.isfinite(value) and value >= 0
            for value in values
        ):
            raise ValueError("INVALID_UNCERTAINTY")

        self.field = bias_field
        self.position_error_cm = position_error_cm
        self.heading_error_deg = heading_error_deg
        self.bias_scale = bias_scale
        self.random = random.Random(seed)

    def observe(self, truth):

        bx, by, inside = self.field.evaluate(
            truth.x_cm,
            truth.y_cm,
        )

        radius = (
            self.position_error_cm
            * math.sqrt(self.random.random())
        )

        angle = self.random.uniform(
            0.0, 2.0 * math.pi
        )

        nx = radius * math.cos(angle)
        ny = radius * math.sin(angle)

        nh = self.random.uniform(
            -self.heading_error_deg,
            self.heading_error_deg,
        )

        estimate = Pose(
            truth.x_cm + self.bias_scale * bx + nx,
            truth.y_cm + self.bias_scale * by + ny,
            (truth.heading_deg + nh) % 360.0,
        )

        return estimate, {
            "inside_sampled_region": inside,
            "bias_cm": [
                self.bias_scale * bx,
                self.bias_scale * by,
            ],
            "random_position_error_cm": [nx, ny],
            "heading_error_deg": nh,
            "position_error_cm": math.hypot(
                estimate.x_cm - truth.x_cm,
                estimate.y_cm - truth.y_cm,
            ),
            "physical_position_validated": False,
        }


class ExperimentalMotionSampler:
    """Resample measured joint motion components."""

    def __init__(self, model, seed=59):

        self.model = model
        self.random = random.Random(seed)

    def apply(self, truth, action, stochastic=True):

        if not stochastic:
            return self.model.predict(truth, action)

        entry = self.model.config["actions"][action.value]
        samples = entry["samples"]

        if len(samples) < 3:
            raise ValueError("INSUFFICIENT_MOTION_SAMPLES")

        sample = self.random.choice(samples)
        metrics = sample["metrics"]

        longitudinal = metrics[
            "longitudinal_displacement_cm"
        ]

        lateral = metrics[
            "lateral_displacement_cm"
        ]

        rotation = metrics["rotation_deg"]

        if not all(map(
            math.isfinite,
            (longitudinal, lateral, rotation),
        )):
            raise ValueError("NONFINITE_MOTION_SAMPLE")

        theta = math.radians(truth.heading_deg)

        dx = (
            longitudinal * math.cos(theta)
            - lateral * math.sin(theta)
        )

        dy = (
            longitudinal * math.sin(theta)
            + lateral * math.cos(theta)
        )

        return Pose(
            truth.x_cm + dx,
            truth.y_cm + dy,
            (truth.heading_deg + rotation) % 360.0,
        )

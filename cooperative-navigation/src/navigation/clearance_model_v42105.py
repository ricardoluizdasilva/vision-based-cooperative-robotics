"""Experimental layout-specific longitudinal clearance model."""

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class ClearanceModel:

    slope: float
    intercept: float
    minimum_y_cm: float
    maximum_y_cm: float
    validation_error_cm: float

    def __post_init__(self):

        values = (
            self.slope,
            self.intercept,
            self.minimum_y_cm,
            self.maximum_y_cm,
            self.validation_error_cm,
        )

        if not all(map(math.isfinite, values)):
            raise ValueError("NONFINITE_MODEL_PARAMETER")

        if self.slope >= 0:
            raise ValueError("INVALID_CLEARANCE_SLOPE")

        if self.minimum_y_cm >= self.maximum_y_cm:
            raise ValueError("INVALID_MODEL_DOMAIN")

        if self.validation_error_cm < 0:
            raise ValueError("INVALID_VALIDATION_ERROR")

    def contains(self, y_cm):

        return (
            math.isfinite(y_cm)
            and self.minimum_y_cm
            <= y_cm
            <= self.maximum_y_cm
        )

    def estimate(self, y_cm):

        if not self.contains(y_cm):
            raise ValueError("OUTSIDE_CLEARANCE_MODEL_DOMAIN")

        return self.slope * y_cm + self.intercept

    def goal(self, desired_clearance_cm):

        if (
            not math.isfinite(desired_clearance_cm)
            or desired_clearance_cm <= 0
        ):
            raise ValueError("INVALID_DESIRED_CLEARANCE")

        y_cm = (
            desired_clearance_cm - self.intercept
        ) / self.slope

        if not self.contains(y_cm):
            raise ValueError("GOAL_OUTSIDE_MODEL_DOMAIN")

        return y_cm

    def evaluate(
        self,
        y_cm,
        desired_clearance_cm=11.0,
        maximum_step_cm=2.5,
    ):

        if (
            not math.isfinite(maximum_step_cm)
            or maximum_step_cm <= 0
        ):
            raise ValueError("INVALID_MAXIMUM_STEP")

        clearance = self.estimate(y_cm)

        goal_y = self.goal(desired_clearance_cm)

        projected_y = y_cm + maximum_step_cm

        projected_inside = self.contains(projected_y)

        projected_clearance = (
            self.estimate(projected_y)
            if projected_inside
            else None
        )

        return {
            "estimated_y_cm": y_cm,
            "estimated_clearance_cm": clearance,
            "desired_clearance_cm": desired_clearance_cm,
            "candidate_goal_y_cm": goal_y,
            "remaining_longitudinal_cm": max(
                0.0, goal_y - y_cm
            ),
            "maximum_projected_y_cm": projected_y,
            "projected_inside_model_domain":
                projected_inside,
            "projected_clearance_cm":
                projected_clearance,
            "validation_residual_cm":
                self.validation_error_cm,
            "clearance_goal_reached":
                clearance <= desired_clearance_cm,
            "uncertainty_bound_certified": False,
            "physical_motion_authorized": False,
        }

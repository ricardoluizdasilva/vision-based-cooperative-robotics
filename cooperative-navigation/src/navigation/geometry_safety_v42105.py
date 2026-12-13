"""Experimental oriented-footprint safety analysis.

Planning and simulation only.
"""

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Footprint:

    front: float
    rear: float
    left: float
    right: float

    def __post_init__(self):

        if not all(
            math.isfinite(v) and v > 0
            for v in (
                self.front,
                self.rear,
                self.left,
                self.right,
            )
        ):
            raise ValueError("INVALID_FOOTPRINT")

    @property
    def bounding_radius(self):

        return math.hypot(
            max(self.front, self.rear),
            max(self.left, self.right),
        )

    def corners(self, x, y, heading_deg):

        theta = math.radians(heading_deg)

        c = math.cos(theta)
        s = math.sin(theta)

        local = (
            (self.front, self.left),
            (self.front, -self.right),
            (-self.rear, -self.right),
            (-self.rear, self.left),
        )

        return [
            (
                x + forward * c - lateral * s,
                y + forward * s + lateral * c,
            )
            for forward, lateral in local
        ]

    def circle_clearance(
        self,
        x,
        y,
        heading_deg,
        center,
        radius,
    ):

        theta = math.radians(heading_deg)

        c = math.cos(theta)
        s = math.sin(theta)

        dx = center[0] - x
        dy = center[1] - y

        forward = dx * c + dy * s
        lateral = -dx * s + dy * c

        nearest_forward = min(
            self.front,
            max(-self.rear, forward),
        )

        nearest_lateral = min(
            self.left,
            max(-self.right, lateral),
        )

        return (
            math.hypot(
                forward - nearest_forward,
                lateral - nearest_lateral,
            )
            - radius
        )


def analyze_pose(
    robot_id,
    poses,
    footprints,
    targets,
    position_uncertainty=5.0,
    extra_clearance=2.0,
    maximum_step=2.5,
    heading_uncertainty_deg=5.0,
    arena_width=100.0,
    arena_length=130.0,
):

    parameters = (
        position_uncertainty,
        extra_clearance,
        maximum_step,
        heading_uncertainty_deg,
        arena_width,
        arena_length,
    )

    if not all(
        math.isfinite(v) and v > 0
        for v in parameters
    ):
        raise ValueError("INVALID_SAFETY_PARAMETER")

    if heading_uncertainty_deg > 180:
        raise ValueError("INVALID_HEADING_UNCERTAINTY")

    robot = poses[robot_id]

    other_id = "1" if robot_id == "0" else "0"

    other = poses[other_id]

    body = footprints[robot_id]
    other_body = footprints[other_id]

    x = robot["x_cm"]
    y = robot["y_cm"]
    heading = robot["robot_heading_deg"]

    for pose in (robot, other):

        if not all(
            math.isfinite(pose[key])
            for key in (
                "x_cm",
                "y_cm",
                "robot_heading_deg",
            )
        ):
            raise ValueError("NONFINITE_POSE")

    angular_allowance = (
        2 * body.bounding_radius
        * math.sin(
            math.radians(heading_uncertainty_deg) / 2
        )
    )

    corners = body.corners(x, y, heading)

    boundary_clearance = min(
        min(
            px,
            arena_width - px,
            py,
            arena_length - py,
        )
        for px, py in corners
    )

    boundary_required = (
        position_uncertainty
        + extra_clearance
        + maximum_step
        + angular_allowance
    )

    separation = math.hypot(
        x - other["x_cm"],
        y - other["y_cm"],
    )

    separation_required = (
        body.bounding_radius
        + other_body.bounding_radius
        + 2 * position_uncertainty
        + extra_clearance
        + maximum_step
    )

    objects = {}

    for name, target in targets.items():

        center = target["measured_center_cm"]
        radius = target["nominal_radius_cm"]

        if (
            len(center) != 2
            or not all(map(math.isfinite, center))
            or not math.isfinite(radius)
            or radius <= 0
        ):
            raise ValueError("INVALID_TARGET_GEOMETRY")

        clearance = body.circle_clearance(
            x,
            y,
            heading,
            center,
            radius,
        )

        required = (
            2 * position_uncertainty
            + extra_clearance
            + maximum_step
            + angular_allowance
        )

        objects[name] = {
            "nominal_clearance_cm": clearance,
            "required_clearance_cm": required,
            "remaining_margin_cm":
                clearance - required,
            "pass": clearance >= required,
        }

    checks = {
        "boundary":
            boundary_clearance >= boundary_required,
        "robot_separation":
            separation >= separation_required,
        "objects":
            all(v["pass"] for v in objects.values()),
    }

    return {
        "robot_id": robot_id,
        "boundary_clearance_cm":
            boundary_clearance,
        "required_boundary_clearance_cm":
            boundary_required,
        "robot_separation_cm": separation,
        "required_robot_separation_cm":
            separation_required,
        "angular_allowance_cm":
            angular_allowance,
        "objects": objects,
        "checks": checks,
        "experimental_geometry_pass":
            all(checks.values()),
        "uncertainty_bound_certified": False,
        "physical_motion_authorized": False,
    }

"""Experimental geometric target approach model."""

import math


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def calculate_approach(
    robot_position,
    target_position,
    marker_to_front_cm,
    target_radius_cm,
    desired_clearance_cm=10.0,
):

    parameters = (
        marker_to_front_cm,
        target_radius_cm,
        desired_clearance_cm,
    )

    require(
        all(
            math.isfinite(value) and value > 0
            for value in parameters
        ),
        "INVALID_APPROACH_GEOMETRY",
    )

    rx, ry = robot_position
    tx, ty = target_position

    require(
        all(map(math.isfinite, (rx, ry, tx, ty))),
        "INVALID_POSITION",
    )

    dx = tx - rx
    dy = ty - ry

    distance = math.hypot(dx, dy)

    require(
        distance > 0,
        "COINCIDENT_ROBOT_AND_TARGET",
    )

    ux = dx / distance
    uy = dy / distance

    stop_distance = (
        marker_to_front_cm
        + target_radius_cm
        + desired_clearance_cm
    )

    goal = (
        tx - ux * stop_distance,
        ty - uy * stop_distance,
    )

    heading = math.degrees(
        math.atan2(dy, dx)
    ) % 360

    estimated_clearance = (
        distance
        - marker_to_front_cm
        - target_radius_cm
    )

    return {
        "robot_position_cm": robot_position,
        "target_position_cm": target_position,
        "center_distance_cm": distance,
        "nominal_stop_distance_cm": stop_distance,
        "estimated_front_clearance_cm":
            estimated_clearance,
        "desired_front_clearance_cm":
            desired_clearance_cm,
        "goal_cm": goal,
        "target_heading_deg": heading,
        "remaining_approach_cm": max(
            0.0,
            distance - stop_distance,
        ),
        "alignment_required": True,
        "geometry_validated": False,
        "physical_motion_authorized": False,
    }

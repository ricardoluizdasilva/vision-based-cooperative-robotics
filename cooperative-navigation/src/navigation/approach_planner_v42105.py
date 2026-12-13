"""Experimental cooperative approach decisions.

Planning only. No physical actuator access.
"""

import copy
import math

from src.navigation.geometry_safety_v42105 import (
    analyze_pose,
)
from src.navigation.incremental_controller import (
    Action,
    Pose,
)


def angular_difference(final, initial):

    return (final - initial + 180) % 360 - 180


def evaluate_forward(
    robot_id,
    poses,
    motion_model,
    footprints,
    targets,
    clearance_model,
):

    current = poses[robot_id]

    heading = current["robot_heading_deg"]

    result = {
        "robot_id": robot_id,
        "action": "STOP",
        "reason": None,
        "candidate_accepted": False,
        "physical_motion_authorized": False,
        "uncertainty_bound_certified": False,
    }

    if not 80 <= heading <= 100:

        result["reason"] = "HEADING_OUTSIDE_CORRIDOR"

        return result

    current_y = current["y_cm"]

    if current_y > clearance_model.maximum_y_cm:

        result["reason"] = "MODEL_DOMAIN_EXCEEDED"

        return result

    current_clearance = (
        clearance_model.estimate(current_y)
        if clearance_model.contains(current_y)
        else None
    )

    result["current_clearance_cm"] = current_clearance

    if (
        current_clearance is not None
        and current_clearance <= 11.0
    ):

        result["reason"] = (
            "ESTIMATED_CLEARANCE_THRESHOLD_REACHED"
        )

        return result

    before = Pose(
        x_cm=current["x_cm"],
        y_cm=current_y,
        heading_deg=heading,
    )

    predicted = motion_model.predict(
        before, Action.FORWARD
    )

    dx = predicted.x_cm - before.x_cm
    dy = predicted.y_cm - before.y_cm

    displacement = math.hypot(dx, dy)

    rotation = angular_difference(
        predicted.heading_deg,
        before.heading_deg,
    )

    theta = math.radians(heading)

    longitudinal = (
        dx * math.cos(theta)
        + dy * math.sin(theta)
    )

    lateral = (
        -dx * math.sin(theta)
        + dy * math.cos(theta)
    )

    if not (
        0.3 <= longitudinal <= 2.5
        and displacement <= 2.5
        and abs(lateral) <= 0.75
        and abs(rotation) <= 5.0
        and dy > 0
    ):

        result["reason"] = "INVALID_PREDICTED_MOTION"

        return result

    if predicted.y_cm > clearance_model.maximum_y_cm:

        result["reason"] = "MODEL_DOMAIN"

        return result

    predicted_clearance = (
        clearance_model.estimate(predicted.y_cm)
        if clearance_model.contains(predicted.y_cm)
        else None
    )

    if (
        predicted_clearance is not None
        and predicted_clearance < 11.0
    ):

        result["reason"] = "CLEARANCE_THRESHOLD"

        return result

    subdivisions = 20

    minimum_margin = math.inf

    for index in range(subdivisions + 1):

        fraction = index / subdivisions

        candidate = copy.deepcopy(poses)

        candidate[robot_id].update({
            "x_cm": before.x_cm + fraction * dx,
            "y_cm": before.y_cm + fraction * dy,
            "robot_heading_deg": (
                heading + fraction * rotation
            ) % 360,
        })

        for rid in ("0", "1"):

            safety = analyze_pose(
                rid,
                candidate,
                footprints,
                targets,
            )

            margins = [
                safety["boundary_clearance_cm"]
                - safety[
                    "required_boundary_clearance_cm"
                ],
                safety["robot_separation_cm"]
                - safety[
                    "required_robot_separation_cm"
                ],
                *[
                    obj["remaining_margin_cm"]
                    for obj in safety["objects"].values()
                ],
            ]

            minimum_margin = min(
                minimum_margin,
                *margins,
            )

    interpolation_allowance = (
        displacement
        + footprints[robot_id].bounding_radius
        * abs(math.radians(rotation))
    ) / subdivisions

    continuous_margin = (
        minimum_margin - interpolation_allowance
    )

    result.update({
        "predicted_pose": {
            "x_cm": predicted.x_cm,
            "y_cm": predicted.y_cm,
            "robot_heading_deg":
                predicted.heading_deg,
        },
        "predicted_displacement_cm": displacement,
        "predicted_rotation_deg": rotation,
        "predicted_clearance_cm": predicted_clearance,
        "minimum_sampled_margin_cm": minimum_margin,
        "interpolation_allowance_cm":
            interpolation_allowance,
        "candidate_continuous_margin_cm":
            continuous_margin,
        "interpolated_states": subdivisions + 1,
    })

    if continuous_margin < 0.5:

        result["reason"] = "GEOMETRIC_MARGIN"

        return result

    result.update({
        "action": "FORWARD",
        "reason": "EXPERIMENTAL_CANDIDATE_ACCEPTED",
        "candidate_accepted": True,
        "phase": (
            "GEOMETRIC_TRANSIT"
            if predicted_clearance is None
            else "FINAL_APPROACH"
        ),
    })

    return result

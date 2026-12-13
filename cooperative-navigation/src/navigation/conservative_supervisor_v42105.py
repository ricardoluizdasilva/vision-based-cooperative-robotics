"""Conservative experimental motion supervisor.

No motor or network access.
"""

import copy
import math

from src.navigation.geometry_safety_v42105 import (
    analyze_pose,
)

ADDITIONAL_MARGIN_CM = 3.0
MINIMUM_RESIDUAL_CM = 0.5
SUBDIVISIONS = 20


def evaluate_static(poses, footprints, targets):

    if set(poses) != {"0", "1"}:
        raise RuntimeError("INVALID_ROBOT_SET")

    constraints = {}

    for rid in ("0", "1"):

        robot = poses[rid]

        if not all(
            math.isfinite(robot[key])
            for key in (
                "x_cm",
                "y_cm",
                "robot_heading_deg",
            )
        ):
            raise RuntimeError("NONFINITE_POSE")

        result = analyze_pose(
            rid,
            poses,
            footprints,
            targets,
        )

        constraints[f"{rid}:BOUNDARY"] = (
            result["boundary_clearance_cm"]
            - result["required_boundary_clearance_cm"]
            - ADDITIONAL_MARGIN_CM
        )

        constraints[f"{rid}:ROBOT_SEPARATION"] = (
            result["robot_separation_cm"]
            - result["required_robot_separation_cm"]
            - 2 * ADDITIONAL_MARGIN_CM
        )

        for name, obj in result["objects"].items():

            constraints[f"{rid}:OBJECT:{name}"] = (
                obj["remaining_margin_cm"]
                - ADDITIONAL_MARGIN_CM
            )

    if not all(
        math.isfinite(value)
        for value in constraints.values()
    ):
        raise RuntimeError("NONFINITE_GEOMETRY")

    dominant = min(
        constraints,
        key=constraints.get,
    )

    residual = constraints[dominant]

    return {
        "constraints_cm": constraints,
        "dominant_constraint": dominant,
        "minimum_margin_cm": residual,
        "conservative_pass": (
            residual >= MINIMUM_RESIDUAL_CM
        ),
        "physical_motion_authorized": False,
    }


def evaluate_candidate(
    robot_id,
    poses,
    decision,
    footprints,
    targets,
):

    result = copy.deepcopy(decision)

    result["physical_motion_authorized"] = False

    if not result["candidate_accepted"]:
        return result

    if (
        robot_id not in ("0", "1")
        or result["robot_id"] != robot_id
        or result["action"] != "FORWARD"
    ):
        raise RuntimeError("INVALID_CANDIDATE")

    before = poses[robot_id]
    after = result["predicted_pose"]

    if not all(
        math.isfinite(after[key])
        for key in (
            "x_cm",
            "y_cm",
            "robot_heading_deg",
        )
    ):
        raise RuntimeError("NONFINITE_CANDIDATE")

    dx = after["x_cm"] - before["x_cm"]
    dy = after["y_cm"] - before["y_cm"]

    rotation = (
        after["robot_heading_deg"]
        - before["robot_heading_deg"]
        + 180
    ) % 360 - 180

    displacement = math.hypot(dx, dy)

    heading = math.radians(
        before["robot_heading_deg"]
    )

    longitudinal = (
        dx * math.cos(heading)
        + dy * math.sin(heading)
    )

    lateral = (
        -dx * math.sin(heading)
        + dy * math.cos(heading)
    )

    if not (
        0.3 <= longitudinal <= 2.5
        and displacement <= 2.5
        and abs(lateral) <= 0.75
        and abs(rotation) <= 5.0
        and dy > 0
        and 80 <= before["robot_heading_deg"] <= 100
        and 80 <= after["robot_heading_deg"] <= 100
    ):
        raise RuntimeError("INVALID_CANDIDATE_MOTION")

    minimum_margin = math.inf
    dominant = None

    for index in range(SUBDIVISIONS + 1):

        ratio = index / SUBDIVISIONS

        candidate = copy.deepcopy(poses)

        candidate[robot_id].update({
            "x_cm": before["x_cm"] + ratio * dx,
            "y_cm": before["y_cm"] + ratio * dy,
            "robot_heading_deg": (
                before["robot_heading_deg"]
                + ratio * rotation
            ) % 360,
        })

        safety = evaluate_static(
            candidate,
            footprints,
            targets,
        )

        margin = safety["minimum_margin_cm"]

        if margin < minimum_margin:

            minimum_margin = margin

            dominant = safety[
                "dominant_constraint"
            ]

    allowance = (
        displacement
        + footprints[robot_id].bounding_radius
        * abs(math.radians(rotation))
    ) / SUBDIVISIONS

    residual = minimum_margin - allowance

    result.update({
        "additional_margin_per_robot_cm":
            ADDITIONAL_MARGIN_CM,
        "conservative_margin_cm": residual,
        "dominant_constraint": dominant,
        "conservative_pass": (
            residual >= MINIMUM_RESIDUAL_CM
        ),
    })

    if residual < MINIMUM_RESIDUAL_CM:

        result.update({
            "action": "STOP",
            "reason": "GEOMETRIC_MARGIN",
            "candidate_accepted": False,
        })

    return result

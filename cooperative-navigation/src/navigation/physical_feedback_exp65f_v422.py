"""EXP65F experimental action-specific visual feedback.

Post-motion acceptance only.
Does not authorize physical movement.
Does not certify mechanical stopping or swept geometry.
"""

import math

from src.navigation.physical_feedback_v421 import (
    require,
    rotation,
    distance,
    verify_forward,
)

ROTATION_LIMITS = {
    "0": {
        "TURN_LEFT": (12.0, 22.0, 1.0),
        "TURN_RIGHT": (-22.0, -12.0, 1.0),
    },
    "1": {
        "TURN_LEFT": (1.0, 5.0, 0.5),
        "TURN_RIGHT": (-3.0, -0.5, 0.5),
    },
}

STATIONARY_POSITION_CM = 0.15
STATIONARY_ROTATION_DEG = 0.25


def validate_poses(state):
    require(
        set(state["robots"]) == {"0", "1"},
        "INVALID_ROBOT_SET",
    )

    for rid, robot in state["robots"].items():
        require(
            all(
                math.isfinite(robot[key])
                for key in (
                    "x_cm",
                    "y_cm",
                    "robot_heading_deg",
                )
            ),
            "NONFINITE_POSE:" + rid,
        )


def verify_rotation(before, after, moving_robot, action):
    require(
        moving_robot in ROTATION_LIMITS,
        "INVALID_ROBOT",
    )

    require(
        action in ROTATION_LIMITS[moving_robot],
        "INVALID_ROTATION_ACTION",
    )

    validate_poses(before)
    validate_poses(after)

    other = "1" if moving_robot == "0" else "0"

    a = before["robots"][moving_robot]
    b = after["robots"][moving_robot]

    angle = rotation(a, b)
    displacement = distance(a, b)

    minimum, maximum, max_displacement = (
        ROTATION_LIMITS[moving_robot][action]
    )

    require(
        minimum <= angle <= maximum,
        "UNEXPECTED_ROTATION_ANGLE",
    )

    require(
        displacement <= max_displacement,
        "EXCESSIVE_ROTATION_TRANSLATION",
    )

    other_before = before["robots"][other]
    other_after = after["robots"][other]

    require(
        distance(other_before, other_after)
        <= STATIONARY_POSITION_CM
        and abs(rotation(other_before, other_after))
        <= STATIONARY_ROTATION_DEG,
        "UNAUTHORIZED_ROBOT_MOVEMENT",
    )

    return {
        "robot_id": moving_robot,
        "action": action,
        "rotation_deg": angle,
        "displacement_cm": displacement,
        "angle_limits_deg": [minimum, maximum],
        "maximum_displacement_cm": max_displacement,
        "physical_motion_authorized": False,
    }


def verify_post_stop_stability(first, second):
    validate_poses(first)
    validate_poses(second)

    metrics = {}

    for rid in ("0", "1"):
        a = first["robots"][rid]
        b = second["robots"][rid]

        displacement = distance(a, b)
        angle = abs(rotation(a, b))

        require(
            displacement <= STATIONARY_POSITION_CM,
            "POST_STOP_TRANSLATION:" + rid,
        )

        require(
            angle <= STATIONARY_ROTATION_DEG,
            "POST_STOP_ROTATION:" + rid,
        )

        metrics[rid] = {
            "displacement_cm": displacement,
            "rotation_deg": angle,
        }

    return metrics


def verify_action(before, after, moving_robot, action):
    require(
        moving_robot in ("0", "1"),
        "INVALID_ROBOT",
    )

    validate_poses(before)
    validate_poses(after)

    if action == "FORWARD":
        result = verify_forward(
            before, after, moving_robot
        )

        return {
            **result,
            "action": action,
            "physical_motion_authorized": False,
        }

    return verify_rotation(
        before, after, moving_robot, action
    )


def verify_action_pair(
    before, after1, after2, moving_robot, action
):
    session = before["session"]

    require(
        after1["session"] == session
        and after2["session"] == session,
        "SESSION_MISMATCH",
    )

    require(
        before["frame_id"]
        < after1["frame_id"]
        < after2["frame_id"],
        "FRAME_ORDER_INVALID",
    )

    require(
        before["sensor_timestamp_ns"]
        < after1["sensor_timestamp_ns"]
        < after2["sensor_timestamp_ns"],
        "TIMESTAMP_ORDER_INVALID",
    )

    first = verify_action(
        before, after1, moving_robot, action
    )

    second = verify_action(
        before, after2, moving_robot, action
    )

    stability = verify_post_stop_stability(
        after1, after2
    )

    return {
        "robot_id": moving_robot,
        "action": action,
        "after1": first,
        "after2": second,
        "post_stop_stability": stability,
        "physical_motion_authorized": False,
        "navigation_authorized": False,
    }

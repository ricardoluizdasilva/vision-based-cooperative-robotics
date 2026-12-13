"""Conservative supervisor for a bounded physical integration trial."""

import math

RADII = {
    "0": 10.707788269017254,
    "1": 17.2148689758295,
}

ARENA_WIDTH = 100.0
ARENA_LENGTH = 130.0

UNCERTAINTY = 5.0
EXTRA_CLEARANCE = 2.0
MAX_STEP = 2.5

SEQUENCE = ("0", "1", "0", "1", "0", "1")


def require(condition, reason):

    if not condition:
        raise RuntimeError(reason)


def validate_forward(state, robot_id, targets):

    require(
        robot_id in RADII,
        "INVALID_ROBOT",
    )

    robot = state["robots"][robot_id]

    other_id = "1" if robot_id == "0" else "0"

    other = state["robots"][other_id]

    x = robot["x_cm"]
    y = robot["y_cm"]

    heading = robot["robot_heading_deg"]

    require(
        80 <= heading <= 100,
        "HEADING_OUTSIDE_TRIAL_CORRIDOR",
    )

    require(
        20 <= y <= 40,
        "OUTSIDE_INITIAL_TRIAL_AREA",
    )

    if robot_id == "0":

        require(
            20 <= x <= 30,
            "THYMIO_OUTSIDE_CORRIDOR",
        )

    else:

        require(
            70 <= x <= 80,
            "KEYESTUDIO_OUTSIDE_CORRIDOR",
        )

    radius = RADII[robot_id]

    envelope = (
        radius
        + UNCERTAINTY
        + EXTRA_CLEARANCE
        + MAX_STEP
    )

    boundary_distance = min(
        x,
        ARENA_WIDTH - x,
        y,
        ARENA_LENGTH - y,
    )

    require(
        boundary_distance >= envelope,
        "INSUFFICIENT_BOUNDARY_CLEARANCE",
    )

    separation = math.hypot(
        x - other["x_cm"],
        y - other["y_cm"],
    )

    required_separation = (
        radius
        + RADII[other_id]
        + 2 * UNCERTAINTY
        + EXTRA_CLEARANCE
        + MAX_STEP
    )

    require(
        separation >= required_separation,
        "INSUFFICIENT_ROBOT_SEPARATION",
    )

    for target in targets.values():

        target_distance = math.dist(
            (x, y),
            target["center_cm"],
        )

        require(
            target_distance >= (
                envelope
                + target["radius_cm"]
                + UNCERTAINTY
            ),
            "INSUFFICIENT_OBJECT_CLEARANCE",
        )

    angle = math.radians(heading)

    predicted = (
        x + MAX_STEP * math.cos(angle),
        y + MAX_STEP * math.sin(angle),
    )

    return {
        "robot_id": robot_id,
        "action": "FORWARD",
        "start_cm": [x, y],
        "maximum_nominal_endpoint_cm": predicted,
        "boundary_distance_cm": boundary_distance,
        "required_boundary_distance_cm": envelope,
        "robot_separation_cm": separation,
        "required_robot_separation_cm": (
            required_separation
        ),
        "safety_envelope_cm": envelope,
        "physical_motion_authorized": False,
    }

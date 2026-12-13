"""Experimental goal-directed physical mission planning."""

import math
from pathlib import Path

from src.navigation.cooperative_planner_v421 import (
    CooperativePlanner,
)
from src.navigation.experimental_motion_model import (
    ExperimentalMotionModel,
)
from src.navigation.incremental_controller import (
    Action,
    IncrementalController,
    Pose,
)
from src.navigation.physical_trial_supervisor_v421 import (
    EXTRA_CLEARANCE,
    MAX_STEP,
    RADII,
    UNCERTAINTY,
)

ROOT = Path(__file__).resolve().parents[2]

GOALS = {
    "0": (25.0, 63.0),
    "1": (72.0, 59.0),
}

GOAL_TOLERANCE_CM = 2.0

MAXIMUM_PULSES = {
    "0": 25,
    "1": 25,
}


def require(condition, reason):

    if not condition:
        raise RuntimeError(reason)


def observed_poses(state):

    return {
        rid: Pose(
            x_cm=robot["x_cm"],
            y_cm=robot["y_cm"],
            heading_deg=robot["robot_heading_deg"],
        )
        for rid, robot in state["robots"].items()
    }


def create_planner(targets):

    models = {
        "0": ExperimentalMotionModel(
            str(ROOT / (
                "config/robots/"
                "motion_model_thymio_v409.json"
            ))
        ),
        "1": ExperimentalMotionModel(
            str(ROOT / (
                "config/robots/"
                "motion_model_keyestudio_v407.json"
            ))
        ),
    }

    controllers = {
        rid: IncrementalController(
            model.profile(),
            goal_tolerance_cm=GOAL_TOLERANCE_CM,
            heading_tolerance_deg=5.0,
        )
        for rid, model in models.items()
    }

    return CooperativePlanner(
        objects=list(targets.values()),
        targets=targets,
        models=models,
        controllers=controllers,
        goals=dict(GOALS),
        radii=dict(RADII),
        uncertainty=UNCERTAINTY,
        goal_changes=[],
        dynamic=False,
    )


def remaining_distance(state, rid):

    robot = state["robots"][rid]

    return math.dist(
        (robot["x_cm"], robot["y_cm"]),
        GOALS[rid],
    )


def validate_envelope(state, rid, targets):

    robot = state["robots"][rid]

    other_id = "1" if rid == "0" else "0"

    other = state["robots"][other_id]

    x = robot["x_cm"]
    y = robot["y_cm"]

    require(
        all(math.isfinite(value) for value in (
            x, y, robot["robot_heading_deg"]
        )),
        "NONFINITE_POSE",
    )

    envelope = (
        RADII[rid]
        + UNCERTAINTY
        + EXTRA_CLEARANCE
        + MAX_STEP
    )

    boundary = min(
        x,
        100 - x,
        y,
        130 - y,
    )

    require(
        boundary >= envelope,
        "INSUFFICIENT_BOUNDARY_CLEARANCE",
    )

    separation = math.hypot(
        x - other["x_cm"],
        y - other["y_cm"],
    )

    minimum_separation = (
        RADII[rid]
        + RADII[other_id]
        + 2 * UNCERTAINTY
        + EXTRA_CLEARANCE
        + MAX_STEP
    )

    require(
        separation >= minimum_separation,
        "INSUFFICIENT_ROBOT_SEPARATION",
    )

    for target in targets.values():

        require(
            math.dist(
                (x, y),
                target["center_cm"],
            ) >= (
                envelope
                + target["radius_cm"]
                + UNCERTAINTY
            ),
            "INSUFFICIENT_OBJECT_CLEARANCE",
        )

    return {
        "boundary_cm": boundary,
        "required_boundary_cm": envelope,
        "separation_cm": separation,
        "required_separation_cm":
            minimum_separation,
    }


def decide_next(planner, state, rid):

    observed = observed_poses(state)

    distance = remaining_distance(state, rid)

    action, path, predicted = planner.decide(
        rid,
        observed,
        state["frame_id"],
    )

    safety = validate_envelope(
        state,
        rid,
        planner.targets,
    )

    if action == Action.GOAL_REACHED:

        require(
            distance <= GOAL_TOLERANCE_CM,
            "GOAL_NOT_VERIFIED",
        )

        return {
            "robot_id": rid,
            "action": action.value,
            "remaining_distance_cm": distance,
            "goal_reached": True,
            "safety": safety,
        }

    # Initial physical mission uses only the
    # experimentally integrated forward action.

    require(
        action == Action.FORWARD,
        "TURN_REQUIRED_OUTSIDE_FORWARD_ONLY_MISSION",
    )

    require(
        80 <= observed[rid].heading_deg <= 100,
        "HEADING_OUTSIDE_VALIDATED_CORRIDOR",
    )

    predicted_distance = math.dist(
        (predicted.x_cm, predicted.y_cm),
        GOALS[rid],
    )

    require(
        predicted_distance < distance,
        "PREDICTED_PROGRESS_INVALID",
    )

    return {
        "robot_id": rid,
        "action": action.value,
        "remaining_distance_cm": distance,
        "goal_reached": False,
        "goal_cm": GOALS[rid],
        "path_cm": path,
        "predicted_pose": {
            "x_cm": predicted.x_cm,
            "y_cm": predicted.y_cm,
            "heading_deg": predicted.heading_deg,
        },
        "predicted_remaining_distance_cm":
            predicted_distance,
        "safety": safety,
        "physical_motion_authorized": False,
    }

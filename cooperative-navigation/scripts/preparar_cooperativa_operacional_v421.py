"""V421 cooperative demonstration preparation.

Planning only. No physical actuator access.
"""

import json
import math
from datetime import datetime
from pathlib import Path

from src.navigation.cooperative_planner_v421 import (
    CooperativePlanner,
)
from src.navigation.experimental_motion_model import (
    ExperimentalMotionModel,
)
from src.navigation.incremental_controller import (
    IncrementalController,
    Pose,
)
from src.planning.object_approach import (
    plan_object_approach,
)

ROOT = Path(__file__).resolve().parents[1]

SOURCE = ROOT / (
    "evidencias/objetos/"
    "V421_OPERATIONAL_SCENE_20261209_153416_504265.json"
)


def load(path):
    return json.loads(path.read_text())


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def main():

    scene = load(SOURCE)

    require(
        scene["geometry_model"] == "GROUND_RAW_DYNAMIC",
        "INVALID_GEOMETRY_MODEL",
    )

    planner_config = load(
        ROOT / "config/planning/planner_v406.json"
    )

    radii = {
        rid: (
            math.hypot(
                robot["width_cm"],
                robot["length_cm"],
            ) / 2
            + robot["safety_margin_cm"]
        )
        for rid, robot
        in planner_config["robots"].items()
    }

    observed = {
        rid: Pose(
            x_cm=robot["x_cm"],
            y_cm=robot["y_cm"],
            heading_deg=robot["robot_heading_deg"],
        )
        for rid, robot
        in scene["robots"].items()
    }

    require(
        set(observed) == {"0", "1"},
        "TWO_ROBOTS_REQUIRED",
    )

    detections = {
        obj["object_id"]: obj
        for obj in scene["objects"]
    }

    require(
        detections[0]["class_name"] == "cup",
        "CUP_MISMATCH",
    )

    require(
        detections[2]["class_name"] == "bottle",
        "CAN_DETECTION_MISMATCH",
    )

    targets = {
        "0": {
            "name": "cup",
            "center_cm": detections[0]["position_cm"],
            "radius_cm": scene[
                "target_dimensions_cm"
            ]["cup"]["physical_radius_cm"],
        },
        "1": {
            "name": "coca_cola",
            "center_cm": detections[2]["position_cm"],
            "radius_cm": scene[
                "target_dimensions_cm"
            ]["coca_cola"]["physical_radius_cm"],
        },
    }

    objects = list(targets.values())

    # Conservative experimental planning allowance.
    # This is not a certified physical error bound.

    uncertainty = 5.0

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
            goal_tolerance_cm=2.0,
            heading_tolerance_deg=5.0,
        )
        for rid, model in models.items()
    }

    goals = {}

    planner = CooperativePlanner(
        objects=objects,
        targets=targets,
        models=models,
        controllers=controllers,
        goals=goals,
        radii=radii,
        uncertainty=uncertainty,
        goal_changes=[],
        dynamic=True,
    )

    plans = {}

    print("=" * 65)
    print("V421 COOPERATIVE MISSION PREPARATION")
    print("MODE: PLANNING ONLY")
    print("UNCERTAINTY ALLOWANCE CM:", uncertainty)
    print("=" * 65)

    for rid in ("0", "1"):

        pose = observed[rid]

        start = (pose.x_cm, pose.y_cm)

        target = targets[rid]

        grid = planner.build_grid(
            rid,
            observed,
            uncertainty + 2.0,
        )

        require(
            grid.point_free(start),
            f"UNSAFE_INITIAL_POSITION:{rid}",
        )

        approach = plan_object_approach(
            grid=grid,
            start=start,
            target_position=target["center_cm"],
            target_radius=target["radius_cm"],
            approach_margin_cm=7.0,
        )

        goals[rid] = tuple(
            approach["goal_cm"]
        )

        action, path, predicted = (
            planner.decide(
                rid,
                observed,
                frame=1,
            )
        )

        goal_distance = math.dist(
            start,
            goals[rid],
        )

        require(
            goal_distance > 2.0,
            "DEMONSTRATION_PATH_TOO_SHORT",
        )

        plans[rid] = {
            "target": target,
            "start_cm": start,
            "initial_heading_deg": pose.heading_deg,
            "goal_cm": goals[rid],
            "approach": approach,
            "first_action": action.value,
            "first_path_cm": path,
            "predicted_pose": {
                "x_cm": predicted.x_cm,
                "y_cm": predicted.y_cm,
                "heading_deg": predicted.heading_deg,
            },
            "initial_goal_distance_cm": goal_distance,
        }

        print("\nROBOT:", rid)
        print("TARGET:", target["name"])
        print("START:", start)
        print("GOAL:", goals[rid])
        print("PATH:", path)
        print("FIRST ACTION:", action.value)
        print(
            "GOAL DISTANCE CM:",
            round(goal_distance, 3),
        )

    stamp = datetime.now().strftime(
        "%Y%m%d_%H%M%S_%f"
    )

    output = ROOT / (
        "evidencias/missoes/"
        f"V421_COOPERATIVE_OPERATIONAL_{stamp}.json"
    )

    report = {
        "version": "V421.0.2-experimental",
        "source_scene": str(SOURCE),
        "mode": "COOPERATIVE_PLANNING_ONLY",
        "targets": targets,
        "radii_cm": radii,
        "uncertainty_allowance_cm": uncertainty,
        "uncertainty_certified": False,
        "plans": plans,
        "goal_changes": planner.goal_changes,
        "static_scene_required": True,
        "physical_position_validated": False,
        "physical_commands_sent": 0,
        "navigation_authorized": False,
        "result": "PASS",
    }

    with output.open("x") as stream:

        json.dump(
            report,
            stream,
            indent=2,
            allow_nan=False,
        )

        stream.write("\n")

    print("\n========== MISSION SUMMARY ==========")
    print("ROBOTS:", len(plans))
    print("TARGETS:", len(targets))
    print("PHYSICAL COMMANDS SENT: 0")
    print("NAVIGATION AUTHORIZED: FALSE")
    print("REPORT:", output)
    print("STEP 328.1: PASS")


if __name__ == "__main__":
    main()

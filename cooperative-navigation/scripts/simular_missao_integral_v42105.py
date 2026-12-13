"""Experimental cooperative approach simulation.

No physical actuator access.
"""

import copy
import json
from pathlib import Path

from src.navigation.clearance_model_v42105 import (
    ClearanceModel,
)
from src.navigation.experimental_motion_model import (
    ExperimentalMotionModel,
)
from src.navigation.geometry_safety_v42105 import (
    Footprint,
    analyze_pose,
)
from src.navigation.incremental_controller import (
    Action,
    Pose,
)

ROOT = Path(__file__).resolve().parents[1]

FOLDER = (
    ROOT
    / "evidencias/validacao/aproximacao_v42105"
)


def load(path):
    return json.loads(path.read_text())


def main():

    config = load(
        ROOT / "config/robots/physical_geometry_v42105.json"
    )

    scene = load(
        ROOT / "evidencias/objetos/"
        "V42105_MISSION_20261209_224727_082541433_RAW_SCENE.json"
    )

    corridor = load(
        FOLDER / "NEW_LAYOUT_CORRIDOR_VALIDATION.json"
    )

    validation = load(
        FOLDER / "NEW_LAYOUT_INDEPENDENT_P4_VALIDATION.json"
    )

    assert validation["independent_static_validation_pass"]

    footprints = {
        rid: Footprint(
            front=robot["front_cm"],
            rear=robot["rear_cm"],
            left=robot["left_cm"],
            right=robot["right_cm"],
        )
        for rid, robot in config["robots"].items()
    }

    targets = {
        target["name"]: target
        for target in config["targets"].values()
    }

    motion = {
        "0": ExperimentalMotionModel(
            str(
                ROOT / "config/robots/"
                "motion_model_thymio_v409.json"
            )
        ),
        "1": ExperimentalMotionModel(
            str(
                ROOT / "config/robots/"
                "motion_model_keyestudio_v407.json"
            )
        ),
    }

    models = {}

    for rid in ("0", "1"):

        robot = corridor["robots"][rid]

        calibration = robot["clearance_model"]

        models[rid] = ClearanceModel(
            slope=calibration["slope"],
            intercept=calibration["intercept"],
            minimum_y_cm=robot["P2"]["estimated"][1],
            maximum_y_cm=robot["P3"]["estimated"][1],
            validation_error_cm=validation["robots"][rid][
                "clearance_error_cm"
            ],
        )

    poses = copy.deepcopy(scene["robots"])

    # Synthetic initial poses for simulation only.
    poses["0"].update({
        "x_cm": 25.0,
        "y_cm": 30.0,
        "robot_heading_deg": 90.0,
    })

    poses["1"].update({
        "x_cm": 70.0,
        "y_cm": 30.0,
        "robot_heading_deg": 90.0,
    })

    initial_poses = copy.deepcopy(poses)

    def estimate_clearance(rid, y_cm):
        if not models[rid].contains(y_cm):
            return None

        return models[rid].estimate(y_cm)

    actions = []
    blocked = {}

    desired_clearance = 11.0

    # Simulation policy: avoid endpoints
    # immediately adjacent to the geometric limit.
    residual_margin = 0.5

    def check_geometry(candidate):

        checks = {
            rid: analyze_pose(
                rid,
                candidate,
                footprints,
                targets,
            )
            for rid in ("0", "1")
        }

        minimum_margin = min(
            obj["remaining_margin_cm"]
            for result in checks.values()
            for obj in result["objects"].values()
        )

        passed = (
            all(
                result["experimental_geometry_pass"]
                for result in checks.values()
            )
            and minimum_margin >= residual_margin
        )

        return passed, minimum_margin, checks

    initial_pass, _, _ = check_geometry(poses)

    if not initial_pass:
        raise RuntimeError("INITIAL_GEOMETRY_INVALID")

    for _ in range(25):

        progress = False

        for rid in ("0", "1"):

            if rid in blocked:
                continue

            current = poses[rid]

            current_clearance = estimate_clearance(
                rid, current["y_cm"]
            )

            if current["y_cm"] > models[rid].maximum_y_cm:
                blocked[rid] = "MODEL_DOMAIN"
                continue

            if (
                current_clearance is not None
                and current_clearance <= desired_clearance
            ):
                blocked[rid] = "DESIRED_CLEARANCE"
                continue

            pose = Pose(
                x_cm=current["x_cm"],
                y_cm=current["y_cm"],
                heading_deg=current["robot_heading_deg"],
            )

            predicted = motion[rid].predict(
                pose, Action.FORWARD
            )

            candidate = copy.deepcopy(poses)

            candidate[rid].update({
                "x_cm": predicted.x_cm,
                "y_cm": predicted.y_cm,
                "robot_heading_deg":
                    predicted.heading_deg,
            })

            if predicted.y_cm > models[rid].maximum_y_cm:
                blocked[rid] = "MODEL_DOMAIN"
                continue

            passed, margin, geometry = check_geometry(
                candidate
            )

            if not passed:
                blocked[rid] = "GEOMETRIC_MARGIN"
                continue

            clearance = estimate_clearance(
                rid, predicted.y_cm
            )

            phase = (
                "GEOMETRIC_TRANSIT"
                if clearance is None
                else "FINAL_APPROACH"
            )

            if (
                clearance is not None
                and clearance < desired_clearance
            ):
                blocked[rid] = "DESIRED_CLEARANCE"
                continue

            actions.append({
                "index": len(actions) + 1,
                "robot_id": rid,
                "action": "FORWARD",
                "before": copy.deepcopy(poses[rid]),
                "after": copy.deepcopy(candidate[rid]),
                "predicted_clearance_cm": clearance,
                "minimum_residual_margin_cm": margin,
                "geometry": geometry,
                "phase": phase,
                "simulated": True,
            })

            poses = candidate

            progress = True

            print(
                "ACTION:", len(actions),
                "| ROBOT:", rid,
                "| Y:", round(predicted.y_cm, 3),
                "| PHASE:", phase,
                "| CLEARANCE:",
                round(clearance, 3)
                if clearance is not None
                else "NOT_APPLICABLE",
                "| MARGIN:", round(margin, 3),
            )

        if not progress:
            break

    results = {}

    for rid in ("0", "1"):

        results[rid] = {
            "initial_position_cm": [
                initial_poses[rid]["x_cm"],
                initial_poses[rid]["y_cm"],
            ],
            "final_position_cm": [
                poses[rid]["x_cm"],
                poses[rid]["y_cm"],
            ],
            "initial_clearance_cm": estimate_clearance(
                rid, initial_poses[rid]["y_cm"]
            ),
            "final_predicted_clearance_cm":
                estimate_clearance(
                    rid, poses[rid]["y_cm"]
                ),
            "simulated_actions": sum(
                action["robot_id"] == rid
                for action in actions
            ),
            "stop_reason": blocked.get(
                rid, "ITERATION_LIMIT"
            ),
        }

    final_pass, final_margin, _ = check_geometry(poses)

    report = {
        "version": "V421.0.5-experimental",
        "experiment": "FULL_COOPERATIVE_MISSION_SIMULATION",
        "results": results,
        "actions": actions,
        "final_geometry_pass": final_pass,
        "final_residual_margin_cm": final_margin,
        "additional_simulation_margin_cm": residual_margin,
        "synthetic_initial_poses": True,
        "physical_commands_sent": 0,
        "physical_motion_authorized": False,
        "navigation_authorized": False,
        "uncertainty_bound_certified": False,
    }

    output = (
        FOLDER
        / "FULL_COOPERATIVE_MISSION_SIMULATION.json"
    )

    output.write_text(
        json.dumps(
            report,
            indent=2,
            allow_nan=False,
        ) + "\n"
    )

    print("\n========== SIMULATION SUMMARY ==========")
    print(json.dumps(results, indent=2))
    print("SIMULATED ACTIONS:", len(actions))
    print("FINAL GEOMETRY PASS:", final_pass)
    print("REPORT:", output)
    print("PHYSICAL COMMANDS SENT: 0")
    print("NAVIGATION AUTHORIZED: False")
    print("STEP 353.1: COMPLETE")


if __name__ == "__main__":
    main()

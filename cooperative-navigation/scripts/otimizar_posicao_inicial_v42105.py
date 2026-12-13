"""Experimental initial-position optimization.

Simulation only. No physical actuator access.
"""

import copy
import json
import math
from pathlib import Path

from src.navigation.approach_planner_v42105 import (
    evaluate_forward,
)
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

ROOT = Path(__file__).resolve().parents[1]

FOLDER = (
    ROOT / "evidencias/validacao/aproximacao_v42105"
)

ADDITIONAL_MARGIN = 3.0
MINIMUM_RESIDUAL = 0.5
SUBDIVISIONS = 20

SCENARIOS = {
    "A": (25.0, 70.0),
    "B": (25.0, 73.0),
    "C": (22.0, 70.0),
    "D": (22.0, 73.0),
}


def load(path):
    return json.loads(path.read_text())


def angular_difference(final, initial):

    return (final - initial + 180) % 360 - 180


def main():

    config = load(
        ROOT / "config/robots/physical_geometry_v42105.json"
    )

    corridor = load(
        FOLDER / "NEW_LAYOUT_CORRIDOR_VALIDATION.json"
    )

    validation = load(
        FOLDER / "NEW_LAYOUT_INDEPENDENT_P4_VALIDATION.json"
    )

    footprints = {
        rid: Footprint(
            robot["front_cm"],
            robot["rear_cm"],
            robot["left_cm"],
            robot["right_cm"],
        )
        for rid, robot in config["robots"].items()
    }

    targets = {
        target["name"]: target
        for target in config["targets"].values()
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

    motion = {
        "0": ExperimentalMotionModel(
            str(ROOT / "config/robots/motion_model_thymio_v409.json")
        ),
        "1": ExperimentalMotionModel(
            str(ROOT / "config/robots/motion_model_keyestudio_v407.json")
        ),
    }

    def constraints(poses):

        margins = {}

        for rid in ("0", "1"):

            result = analyze_pose(
                rid,
                poses,
                footprints,
                targets,
            )

            margins[f"{rid}:BOUNDARY"] = (
                result["boundary_clearance_cm"]
                - result["required_boundary_clearance_cm"]
                - ADDITIONAL_MARGIN
            )

            margins[f"{rid}:ROBOT_SEPARATION"] = (
                result["robot_separation_cm"]
                - result["required_robot_separation_cm"]
                - 2 * ADDITIONAL_MARGIN
            )

            for name, obj in result["objects"].items():

                margins[f"{rid}:OBJECT:{name}"] = (
                    obj["remaining_margin_cm"]
                    - ADDITIONAL_MARGIN
                )

        return margins

    def evaluate_conservative(rid, poses):

        decision = evaluate_forward(
            robot_id=rid,
            poses=poses,
            motion_model=motion[rid],
            footprints=footprints,
            targets=targets,
            clearance_model=models[rid],
        )

        if not decision["candidate_accepted"]:

            return False, decision["reason"], None

        before = poses[rid]
        after = decision["predicted_pose"]

        dx = after["x_cm"] - before["x_cm"]
        dy = after["y_cm"] - before["y_cm"]

        rotation = angular_difference(
            after["robot_heading_deg"],
            before["robot_heading_deg"],
        )

        minimum_margin = math.inf
        dominant = None

        for index in range(SUBDIVISIONS + 1):

            ratio = index / SUBDIVISIONS

            candidate = copy.deepcopy(poses)

            candidate[rid].update({
                "x_cm": before["x_cm"] + ratio * dx,
                "y_cm": before["y_cm"] + ratio * dy,
                "robot_heading_deg": (
                    before["robot_heading_deg"]
                    + ratio * rotation
                ) % 360,
            })

            margins = constraints(candidate)

            name = min(margins, key=margins.get)

            if margins[name] < minimum_margin:

                minimum_margin = margins[name]
                dominant = name

        allowance = (
            math.hypot(dx, dy)
            + footprints[rid].bounding_radius
            * abs(math.radians(rotation))
        ) / SUBDIVISIONS

        residual = minimum_margin - allowance

        decision["conservative_margin_cm"] = residual
        decision["dominant_constraint"] = dominant

        if residual < MINIMUM_RESIDUAL:

            return False, dominant, decision

        return True, "ACCEPTED", decision

    results = {}

    for name, (x0, x1) in SCENARIOS.items():

        poses = {
            "0": {
                "x_cm": x0,
                "y_cm": 30.0,
                "robot_heading_deg": 90.0,
            },
            "1": {
                "x_cm": x1,
                "y_cm": 30.0,
                "robot_heading_deg": 90.0,
            },
        }

        initial = copy.deepcopy(poses)

        counts = {"0": 0, "1": 0}
        stop_reasons = {}
        actions = []

        initial_margin = min(
            constraints(poses).values()
        )

        print("\n========== SCENARIO", name, "==========")

        if initial_margin < MINIMUM_RESIDUAL:

            results[name] = {
                "initial_poses": initial,
                "initial_margin_cm": initial_margin,
                "valid": False,
            }

            print("INITIAL GEOMETRY: FAIL")

            continue

        for _ in range(26):

            progress = False

            for rid in ("0", "1"):

                if counts[rid] >= 25:

                    stop_reasons[rid] = "ACTION_LIMIT"

                    continue

                accepted, reason, decision = (
                    evaluate_conservative(rid, poses)
                )

                if not accepted:

                    stop_reasons[rid] = reason

                    continue

                before = copy.deepcopy(poses[rid])

                poses[rid].update(
                    decision["predicted_pose"]
                )

                counts[rid] += 1

                actions.append({
                    "index": len(actions) + 1,
                    "robot_id": rid,
                    "before": before,
                    "after": copy.deepcopy(poses[rid]),
                    "decision": decision,
                })

                stop_reasons.pop(rid, None)

                progress = True

            if not progress:
                break

        estimated_clearances = {}

        for rid in ("0", "1"):

            y_cm = poses[rid]["y_cm"]

            estimated_clearances[rid] = (
                models[rid].estimate(y_cm)
                if models[rid].contains(y_cm)
                else None
            )

        final_constraints = constraints(poses)

        result = {
            "initial_poses": initial,
            "initial_margin_cm": initial_margin,
            "final_poses": poses,
            "counts": counts,
            "total_actions": sum(counts.values()),
            "estimated_clearances_cm":
                estimated_clearances,
            "stop_reasons": stop_reasons,
            "minimum_final_margin_cm": min(
                final_constraints.values()
            ),
            "final_constraints_cm": final_constraints,
            "actions": actions,
            "valid": True,
        }

        results[name] = result

        print("INITIAL SEPARATION:", x1 - x0)
        print("COUNTS:", counts)
        print("TOTAL ACTIONS:", result["total_actions"])
        print("ESTIMATED CLEARANCES:", estimated_clearances)
        print("STOP REASONS:", stop_reasons)
        print(
            "FINAL MARGIN:",
            round(result["minimum_final_margin_cm"], 3),
        )

    report = {
        "version": "V421.0.5-experimental",
        "experiment": "INITIAL_POSITION_OPTIMIZATION",
        "additional_margin_per_robot_cm":
            ADDITIONAL_MARGIN,
        "minimum_residual_cm": MINIMUM_RESIDUAL,
        "scenarios": results,
        "lateral_clearance_model_validated": False,
        "physical_motion_bound_validated": False,
        "physical_commands_sent": 0,
        "navigation_authorized": False,
    }

    output = (
        FOLDER / "INITIAL_POSITION_OPTIMIZATION.json"
    )

    output.write_text(
        json.dumps(
            report,
            indent=2,
            allow_nan=False,
        ) + "\n"
    )

    print("\n========== COMPARATIVE SUMMARY ==========")

    for name, result in results.items():

        if not result["valid"]:

            print(name, "| INVALID INITIAL GEOMETRY")

            continue

        print(
            name,
            "| ACTIONS:", result["total_actions"],
            "| CLEARANCES:",
            result["estimated_clearances_cm"],
            "| STOP:", result["stop_reasons"],
        )

    print("REPORT:", output)
    print("PHYSICAL COMMANDS SENT: 0")
    print("NAVIGATION AUTHORIZED: False")
    print("STEP 353.13.4: COMPLETE")


if __name__ == "__main__":
    main()

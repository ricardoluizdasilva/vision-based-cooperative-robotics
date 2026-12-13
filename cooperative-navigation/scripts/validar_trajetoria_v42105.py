"""Experimental cooperative trajectory validation.

Offline analysis only. No motor access.
"""

import copy
import json
import math
from pathlib import Path

from src.navigation.geometry_safety_v42105 import (
    Footprint,
    analyze_pose,
)

ROOT = Path(__file__).resolve().parents[1]

FOLDER = (
    ROOT / "evidencias/validacao/aproximacao_v42105"
)


def load(path):
    return json.loads(path.read_text())


def angular_difference(final, initial):
    return (final - initial + 180) % 360 - 180


def main():

    config = load(
        ROOT / "config/robots/physical_geometry_v42105.json"
    )

    simulation = load(
        FOLDER / "FULL_COOPERATIVE_MISSION_SIMULATION.json"
    )

    actions = simulation["actions"]

    if not actions:
        raise RuntimeError("EMPTY_SIMULATION")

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

    poses = {}

    for action in actions:

        rid = action["robot_id"]

        if rid not in poses:
            poses[rid] = copy.deepcopy(
                action["before"]
            )

    if set(poses) != {"0", "1"}:
        raise RuntimeError("TWO_ROBOTS_REQUIRED")

    records = []

    subdivisions = 20

    for action in actions:

        rid = action["robot_id"]

        before = action["before"]
        after = action["after"]

        current = poses[rid]

        continuity_error = math.hypot(
            current["x_cm"] - before["x_cm"],
            current["y_cm"] - before["y_cm"],
        )

        if continuity_error > 1e-6:
            raise RuntimeError(
                "SIMULATION_POSITION_DISCONTINUITY"
            )

        rotation = angular_difference(
            after["robot_heading_deg"],
            before["robot_heading_deg"],
        )

        heading_discontinuity = angular_difference(
            current["robot_heading_deg"],
            before["robot_heading_deg"],
        )

        if abs(heading_discontinuity) > 1e-6:
            raise RuntimeError(
                "SIMULATION_HEADING_DISCONTINUITY"
            )

        displacement = math.hypot(
            after["x_cm"] - before["x_cm"],
            after["y_cm"] - before["y_cm"],
        )

        minimum_margin = math.inf

        passed = True

        for index in range(subdivisions + 1):

            ratio = index / subdivisions

            candidate = copy.deepcopy(poses)

            candidate[rid].update({
                "x_cm": (
                    before["x_cm"]
                    + ratio * (
                        after["x_cm"] - before["x_cm"]
                    )
                ),
                "y_cm": (
                    before["y_cm"]
                    + ratio * (
                        after["y_cm"] - before["y_cm"]
                    )
                ),
                "robot_heading_deg": (
                    before["robot_heading_deg"]
                    + ratio * rotation
                ) % 360,
            })

            for robot_id in ("0", "1"):

                result = analyze_pose(
                    robot_id,
                    candidate,
                    footprints,
                    targets,
                )

                margins = [
                    result["boundary_clearance_cm"]
                    - result[
                        "required_boundary_clearance_cm"
                    ],
                    result["robot_separation_cm"]
                    - result[
                        "required_robot_separation_cm"
                    ],
                    *[
                        obj["remaining_margin_cm"]
                        for obj in result["objects"].values()
                    ],
                ]

                minimum_margin = min(
                    minimum_margin,
                    *margins,
                )

                passed = (
                    passed
                    and result["experimental_geometry_pass"]
                )

        # Bound the movement of any footprint point
        # between adjacent interpolation samples.
        interpolation_allowance = (
            displacement
            + footprints[rid].bounding_radius
            * abs(math.radians(rotation))
        ) / subdivisions

        continuous_candidate_margin = (
            minimum_margin - interpolation_allowance
        )

        passed = (
            passed
            and continuous_candidate_margin >= 0.5
            and displacement <= 2.5
            and abs(rotation) <= 5.0
        )

        record = {
            "action": action["index"],
            "robot_id": rid,
            "displacement_cm": displacement,
            "rotation_deg": rotation,
            "interpolation_samples": subdivisions + 1,
            "minimum_sampled_margin_cm": minimum_margin,
            "interpolation_allowance_cm":
                interpolation_allowance,
            "candidate_continuous_margin_cm":
                continuous_candidate_margin,
            "experimental_pass": passed,
        }

        records.append(record)

        print(
            "ACTION:", action["index"],
            "| ROBOT:", rid,
            "| MARGIN:",
            round(continuous_candidate_margin, 3),
            "| RESULT:",
            "PASS" if passed else "FAIL",
        )

        poses[rid] = copy.deepcopy(after)

    passed = all(
        record["experimental_pass"]
        for record in records
    )

    report = {
        "version": "V421.0.5-experimental",
        "experiment": "SIMULATED_TRAJECTORY_VALIDATION",
        "actions": records,
        "total_actions": len(records),
        "passed_actions": sum(
            record["experimental_pass"]
            for record in records
        ),
        "total_interpolated_states": (
            len(records) * (subdivisions + 1)
        ),
        "minimum_candidate_margin_cm": min(
            record["candidate_continuous_margin_cm"]
            for record in records
        ),
        "experimental_trajectory_pass": passed,
        "nominal_interpolation_only": True,
        "physical_motion_bound_validated": False,
        "uncertainty_bound_certified": False,
        "physical_commands_sent": 0,
        "navigation_authorized": False,
    }

    output = (
        FOLDER / "SIMULATED_TRAJECTORY_VALIDATION.json"
    )

    output.write_text(
        json.dumps(
            report,
            indent=2,
            allow_nan=False,
        ) + "\n"
    )

    print("\n========== TRAJECTORY SUMMARY ==========")

    print(
        "ACTIONS:",
        report["passed_actions"],
        "/",
        report["total_actions"],
    )

    print(
        "INTERPOLATED STATES:",
        report["total_interpolated_states"],
    )

    print(
        "MINIMUM CANDIDATE MARGIN:",
        report["minimum_candidate_margin_cm"],
    )

    print(
        "EXPERIMENTAL TRAJECTORY:",
        "PASS" if passed else "FAIL",
    )

    print("REPORT:", output)
    print("PHYSICAL COMMANDS SENT: 0")
    print("NAVIGATION AUTHORIZED: False")
    print("STEP 353.6: COMPLETE")

    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())

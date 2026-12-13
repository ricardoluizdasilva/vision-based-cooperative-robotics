"""EXP29 - A* and incremental navigation integration.

Simulation only. No physical motor access.
"""

import json
import math
import sys
import time

from pathlib import Path
from datetime import datetime
from dataclasses import asdict


ROOT = Path(__file__).resolve().parents[1]

sys.path.insert(0, str(ROOT))

from src.planning.astar import (
    OccupancyGrid,
    astar,
    simplify_path,
)

from src.navigation.incremental_controller import (
    Pose,
    Waypoint,
    MotionProfile,
    IncrementalController,
)

from src.navigation.incremental_simulator import (
    IncrementalSimulator,
)


model = json.loads(
    (
        ROOT
        / "config/robots/motion_model_keyestudio_v407.json"
    ).read_text()
)

actions = model["actions"]

robots = {
    "Thymio": {
        "profile": MotionProfile(
            1.6,
            22.5,
            -22.5,
            500,
        ),
        "width": 11.0,
        "length": 10.8,
    },
    "Keyestudio": {
        "profile": MotionProfile(
            actions["FORWARD"]["metrics"][
                "longitudinal_displacement_cm"
            ]["mean"],
            actions["TURN_LEFT"]["metrics"][
                "rotation_deg"
            ]["mean"],
            actions["TURN_RIGHT"]["metrics"][
                "rotation_deg"
            ]["mean"],
            100,
        ),
        "width": 16.0,
        "length": 23.5,
    },
}

scenarios = [
    {
        "id": "EXP29A",
        "name": "CLEAR_ARENA",
        "start": (25.0, 25.0),
        "goal": (75.0, 100.0),
        "heading": 0.0,
        "obstacles": [],
        "expected": "PASS",
    },
    {
        "id": "EXP29B",
        "name": "SINGLE_OBSTACLE",
        "start": (25.0, 25.0),
        "goal": (75.0, 100.0),
        "heading": 0.0,
        "obstacles": [
            {
                "name": "Obstacle_1",
                "center_cm": (50.0, 62.5),
                "radius_cm": 8.0,
            },
        ],
        "expected": "PASS",
    },
    {
        "id": "EXP29C",
        "name": "SECOND_ROBOT_AS_OBSTACLE",
        "start": (25.0, 25.0),
        "goal": (75.0, 100.0),
        "heading": 90.0,
        "obstacles": [
            {
                "name": "Stationary_robot",
                "center_cm": (50.0, 62.5),
                "radius_cm": 17.215,
            },
        ],
        "expected": "PASS",
    },
    {
        "id": "EXP29D",
        "name": "UNSAFE_GOAL",
        "start": (25.0, 25.0),
        "goal": (5.0, 5.0),
        "heading": 0.0,
        "obstacles": [],
        "expected": "BLOCKED",
    },
]

scenarios.append({
    "id": "EXP29E",
    "name": "BLOCKED_PASSAGE",
    "start": (25.0, 25.0),
    "goal": (75.0, 100.0),
    "heading": 0.0,
    "obstacles": [
        {
            "name": "Blocking_obstacle",
            "center_cm": (50.0, 62.5),
            "radius_cm": 32.0,
        },
    ],
    "expected": "BLOCKED",
})

report = {
    "version": "V408.3.1",
    "experiment": "EXP29",
    "simulation_only": True,
    "physical_commands_sent": 0,
    "navigation_authorized": False,
    "results": [],
}

for name, robot in robots.items():

    # Circumscribed footprint plus nominal margin.
    radius = (
        math.hypot(
            robot["width"],
            robot["length"],
        ) / 2
        + 3.0
    )

    # Additional planning clearance accounts
    # for the nominal waypoint tolerance.
    planning_radius = radius + 2.0

    controller = IncrementalController(
        robot["profile"],
        goal_tolerance_cm=2.0,
        heading_tolerance_deg=5.0,
    )

    for original in scenarios:

        scenario = dict(original)

        if scenario["id"] == "EXP29C":

            other_robot = (
                "Keyestudio"
                if name == "Thymio"
                else "Thymio"
            )

            other = robots[other_robot]

            other_radius = (
                math.hypot(
                    other["width"],
                    other["length"],
                ) / 2
                + 3.0
            )

            scenario["obstacles"] = [
                {
                    "name": other_robot,
                    "center_cm": (65.0, 62.5),
                    "radius_cm": other_radius,
                },
            ]

        print("\n" + "=" * 65)
        print("ROBOT:", name)
        print("SCENARIO:", scenario["id"])
        print("DESCRIPTION:", scenario["name"])
        print("MODEL RADIUS CM:", radius)

        started = time.perf_counter()

        result = {
            "robot": name,
            "scenario": scenario["id"],
            "scenario_name": scenario["name"],
            "expected": scenario["expected"],
            "robot_radius_cm": radius,
            "planning_radius_cm": planning_radius,
            "obstacles": scenario["obstacles"],
            "status": "FAIL",
        }

        execution_grid = OccupancyGrid(
            100,
            130,
            5,
            radius,
            scenario["obstacles"],
        )

        planning_grid = OccupancyGrid(
            100,
            130,
            5,
            planning_radius,
            scenario["obstacles"],
        )

        try:

            plan = astar(
                planning_grid,
                scenario["start"],
                scenario["goal"],
            )

        except ValueError as error:

            result.update({
                "status": "BLOCKED",
                "reason": str(error),
            })

            plan = None

        if plan is None:

            result["status"] = "BLOCKED"

            result.setdefault(
                "reason",
                "NO_COLLISION_FREE_PATH",
            )

        else:

            path = simplify_path(
                planning_grid,
                plan["path_cm"],
            )

            result["planned_path_cm"] = path
            result["expanded_nodes"] = plan["expanded_nodes"]

            waypoints = [
                Waypoint(*point)
                for point in path
            ]

            initial = Pose(
                *scenario["start"],
                scenario["heading"],
            )

            def validate_segment(before, after):

                return execution_grid.segment_free(
                    (before.x_cm, before.y_cm),
                    (after.x_cm, after.y_cm),
                )

            if not execution_grid.point_free(
                scenario["start"]
            ):

                result.update({
                    "status": "BLOCKED",
                    "reason": "UNSAFE_START",
                })

            else:

                simulator = IncrementalSimulator(
                    controller,
                    max_steps=1000,
                    segment_validator=validate_segment,
                )

                navigation = simulator.navigate(
                    initial,
                    waypoints,
                )

                result["navigation"] = navigation

                result["status"] = navigation["status"]
                result["reason"] = navigation["reason"]

                final = navigation["final_pose"]

                result["goal_error_cm"] = math.hypot(
                    final["x_cm"] - scenario["goal"][0],
                    final["y_cm"] - scenario["goal"][1],
                )

                if (
                    result["status"] == "PASS"
                    and result["goal_error_cm"] > 2.0
                ):
                    result["status"] = "FAIL"
                    result["reason"] = "GOAL_TOLERANCE_EXCEEDED"

                print("PATH POINTS:", len(path))
                print(
                    "IMPULSES:",
                    navigation["total_impulses"],
                )
                print(
                    "GOAL ERROR CM:",
                    result["goal_error_cm"],
                )

        result["elapsed_ms"] = (
            time.perf_counter() - started
        ) * 1000

        result["test_passed"] = (
            result["status"] == result["expected"]
        )

        print("STATUS:", result["status"])
        print("REASON:", result.get("reason"))
        print("EXPECTED:", result["expected"])
        print("TEST PASSED:", result["test_passed"])

        report["results"].append(result)

passed = sum(
    result["test_passed"]
    for result in report["results"]
)

report["passed"] = passed
report["total"] = len(report["results"])

report["result"] = (
    "PASS"
    if passed == report["total"]
    else "FAIL"
)

stamp = datetime.now().strftime(
    "%Y%m%d_%H%M%S_%f"
)

output = (
    ROOT
    / "evidencias/seguranca/metricas"
    / f"V40831_EXP29_ASTAR_INCREMENTAL_{stamp}.json"
)

output.write_text(
    json.dumps(report, indent=2, allow_nan=False)
    + "\n"
)

print("\n" + "=" * 65)
print("FINAL RESULT:", report["result"])
print("PASSED:", passed, "/", report["total"])
print("PHYSICAL COMMANDS SENT: 0")
print("REPORT:", output)

raise SystemExit(
    0 if report["result"] == "PASS" else 1
)

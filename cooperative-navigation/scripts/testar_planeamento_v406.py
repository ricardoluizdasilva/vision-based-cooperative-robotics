"""V406.2 - Obstacle avoidance and rejection tests."""

import json
import math
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.planning.astar import (
    OccupancyGrid,
    astar,
    simplify_path,
)

R_THYMIO = math.hypot(11, 10.8) / 2 + 3
R_KEYESTUDIO = math.hypot(16, 23.5) / 2 + 3

SCENARIOS = [
    {
        "id": "EXP20A",
        "robot": "Thymio",
        "radius": R_THYMIO,
        "start": (25, 30),
        "goal": (75, 100),
        "obstacles": [
            {
                "name": "Simulated obstacle",
                "center_cm": (50, 65),
                "radius_cm": 12,
            }
        ],
        "expected": "DETOUR",
    },
    {
        "id": "EXP20B",
        "robot": "Keyestudio",
        "radius": R_KEYESTUDIO,
        "start": (25, 25),
        "goal": (75, 105),
        "obstacles": [
            {
                "name": "Thymio",
                "center_cm": (50, 65),
                "radius_cm": R_THYMIO,
            }
        ],
        "expected": "DETOUR",
    },
    {
        "id": "EXP20C",
        "robot": "Thymio",
        "radius": R_THYMIO,
        "start": (25, 25),
        "goal": (70, 90),
        "obstacles": [
            {
                "name": "Keyestudio",
                "center_cm": (70, 90),
                "radius_cm": R_KEYESTUDIO,
            }
        ],
        "expected": "REJECTED",
    },
]

results = []

for scenario in SCENARIOS:

    grid = OccupancyGrid(
        width=100,
        length=130,
        cell_size=5,
        robot_radius=scenario["radius"],
        obstacles=scenario["obstacles"],
    )

    start = scenario["start"]
    goal = scenario["goal"]

    direct_free = grid.segment_free(start, goal)

    print("\n" + "=" * 60)
    print(scenario["id"], scenario["robot"])
    print("=" * 60)

    print("Start:", start)
    print("Goal:", goal)
    print("Direct path available:", direct_free)

    started = time.perf_counter()

    plan = None
    rejection = None

    try:
        plan = astar(grid, start, goal)
    except ValueError as error:
        rejection = str(error)

    elapsed_ms = (
        time.perf_counter() - started
    ) * 1000

    result = {
        "scenario": scenario,
        "direct_path_available": direct_free,
        "planning_time_ms": elapsed_ms,
        "rejection": rejection,
    }

    if scenario["expected"] == "REJECTED":

        passed = (
            plan is None
            and not grid.point_free(goal)
        )

        print("Rejection reason:", rejection)

    elif plan is not None:

        waypoints = simplify_path(
            grid, plan["path_cm"]
        )

        collision_free = all(
            grid.segment_free(a, b)
            for a, b in zip(
                waypoints, waypoints[1:]
            )
        )

        length = sum(
            math.dist(a, b)
            for a, b in zip(
                waypoints, waypoints[1:]
            )
        )

        direct_distance = math.dist(start, goal)

        passed = (
            not direct_free
            and collision_free
            and len(waypoints) > 2
            and length > direct_distance
        )

        result.update({
            "waypoints_cm": waypoints,
            "collision_free": collision_free,
            "direct_distance_cm": direct_distance,
            "path_length_cm": length,
            "expanded_nodes": plan["expanded_nodes"],
        })

        print("Expanded nodes:", plan["expanded_nodes"])
        print("Direct distance:", round(direct_distance, 3))
        print("Path length:", round(length, 3))
        print("Collision free:", collision_free)

        print("\nWAYPOINTS")
        for index, point in enumerate(waypoints):
            print(index, point)

    else:
        passed = False
        print("No path found")

    result["passed"] = passed
    results.append(result)

    print("Planning time ms:", round(elapsed_ms, 3))
    print("RESULT:", "PASS" if passed else "FAIL")

passed_count = sum(r["passed"] for r in results)

report = {
    "version": "V406.2",
    "mode": "SIMULATION_ONLY",
    "tests": len(results),
    "passed": passed_count,
    "results": results,
    "navigation_authorized": False,
}

output = (
    ROOT / "evidencias/planeamento/metricas"
    / "V406_EXP20_obstacle_tests.json"
)

output.write_text(
    json.dumps(report, indent=2, allow_nan=False)
)

print("\n" + "=" * 60)
print("FINAL RESULT:", passed_count, "/", len(results))
print("NAVIGATION AUTHORIZED: FALSE")
print("Report:", output)

raise SystemExit(0 if passed_count == len(results) else 1)

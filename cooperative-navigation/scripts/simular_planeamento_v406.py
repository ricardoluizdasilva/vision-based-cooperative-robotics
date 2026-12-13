"""V406.1 - Sequential cooperative planning simulation."""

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


config = json.loads(
    (
        ROOT / "config/planning/planner_v406.json"
    ).read_text()
)

arena = config["arena"]

positions = {
    "0": (78.0, 81.5),
    "1": (37.3, 60.0),
}

goals = {
    "0": (75.0, 35.0),
    "1": (35.0, 105.0),
}

robots = config["robots"]

radii = {
    marker_id: (
        math.hypot(
            robot["width_cm"],
            robot["length_cm"],
        ) / 2
        + robot["safety_margin_cm"]
    )
    for marker_id, robot in robots.items()
}

report = {
    "version": "V406.1",
    "experiment": "EXP19",
    "mode": "SIMULATION_ONLY",
    "arena": arena,
    "initial_positions_cm": positions.copy(),
    "goals_cm": goals,
    "planning_order": ["0", "1"],
    "robots": {},
    "navigation_authorized": False,
}

print("=" * 70)
print("V406.1 - COOPERATIVE A* PLANNING")
print("=" * 70)

for marker_id in ["0", "1"]:

    name = robots[marker_id]["name"]

    other_id = (
        "1" if marker_id == "0" else "0"
    )

    obstacles = [
        {
            "name": robots[other_id]["name"],
            "center_cm": positions[other_id],
            "radius_cm": radii[other_id],
        }
    ]

    grid = OccupancyGrid(
        width=arena["width_cm"],
        length=arena["length_cm"],
        cell_size=arena["cell_size_cm"],
        robot_radius=radii[marker_id],
        obstacles=obstacles,
    )

    start = positions[marker_id]
    goal = goals[marker_id]

    print("\n" + "=" * 70)
    print("ROBOT:", name)
    print("=" * 70)

    print("Start:", start)
    print("Goal:", goal)
    print("Safety radius:", round(radii[marker_id], 3))
    print("Stationary obstacle:", obstacles)

    started = time.perf_counter()

    plan = astar(grid, start, goal)

    elapsed_ms = (
        time.perf_counter() - started
    ) * 1000

    if plan is None:
        raise RuntimeError(
            f"No path available for {name}"
        )

    waypoints = simplify_path(
        grid,
        plan["path_cm"],
    )

    simplified_length = sum(
        math.dist(a, b)
        for a, b in zip(
            waypoints,
            waypoints[1:],
        )
    )

    collision_free = all(
        grid.segment_free(a, b)
        for a, b in zip(
            waypoints,
            waypoints[1:],
        )
    )

    if not collision_free:
        raise RuntimeError("Unsafe path")

    occupied = grid.occupied_cells()

    report["robots"][marker_id] = {
        "name": name,
        "start_cm": start,
        "goal_cm": goal,
        "safety_radius_cm": radii[marker_id],
        "obstacles": obstacles,
        "grid_dimensions": [
            grid.cols,
            grid.rows,
        ],
        "occupied_cells": occupied,
        "path": plan,
        "waypoints_cm": waypoints,
        "simplified_length_cm": simplified_length,
        "planning_time_ms": elapsed_ms,
        "collision_free": collision_free,
    }

    print("Grid:", grid.cols, "x", grid.rows)
    print("Occupied cells:", len(occupied))
    print("Expanded nodes:", plan["expanded_nodes"])
    print("Path length cm:", round(plan["path_length_cm"], 3))
    print("Simplified length cm:", round(simplified_length, 3))
    print("Planning time ms:", round(elapsed_ms, 3))

    print("\nWAYPOINTS")

    for index, point in enumerate(waypoints):

        print(
            index,
            f"({point[0]:.2f}, {point[1]:.2f})"
        )

    print("Collision free:", collision_free)
    print("RESULT: PASS")

    # Simulated arrival, not a physical movement.
    positions[marker_id] = goal

report["simulated_final_positions_cm"] = positions

report["result"] = "PASS_SIMULATION"

output = (
    ROOT
    / "evidencias/planeamento/metricas"
    / "V406_EXP19_planning.json"
)

output.parent.mkdir(
    parents=True,
    exist_ok=True,
)

output.write_text(
    json.dumps(report, indent=2, allow_nan=False),
    encoding="utf-8",
)

print("\n" + "=" * 70)
print("FINAL RESULT: PASS_SIMULATION")
print("NAVIGATION AUTHORIZED: FALSE")
print("Report:", output)

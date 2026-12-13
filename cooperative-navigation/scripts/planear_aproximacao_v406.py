"""V406.5 - Automatic object approach planning."""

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


def load_json(path):
    return json.loads(
        (ROOT / path).read_text()
    )


planner = load_json(
    "config/planning/planner_v406.json"
)

targets = load_json(
    "config/objects/targets_v406.json"
)

scene = load_json(
    "evidencias/objetos/"
    "V406_EXP22_validated_objects.json"
)

arena = planner["arena"]
robots = planner["robots"]

settings = targets["planning"]

object_margin = settings[
    "object_uncertainty_margin_cm"
]

extra_margin = settings[
    "approach_extra_margin_cm"
]

angular_step = settings["angular_step_deg"]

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

positions = {
    marker_id: tuple(
        scene["robots"][marker_id][
            "marker_position_cm"
        ]
    )
    for marker_id in ["0", "1"]
}

objects = {}

for item in scene["objects"]:

    object_id = str(item["object_id"])

    if object_id not in targets["objects"]:
        continue

    if item.get("status") != "CONFIRMED_TARGET":
        raise RuntimeError(
            f"Target {object_id} not confirmed"
        )

    specification = targets["objects"][object_id]

    objects[object_id] = {
        "name": specification["name"],
        "center_cm": tuple(item["position_cm"]),
        "physical_radius_cm": (
            specification["diameter_cm"] / 2
        ),
        "radius_cm": (
            specification["diameter_cm"] / 2
            + object_margin
        ),
        "assigned_robot_id": (
            specification["assigned_robot_id"]
        ),
    }

if set(objects) != {"1", "2"}:
    raise RuntimeError(
        "Both targets are required"
    )


def plan_approach(robot_id, object_id, positions):

    target = objects[object_id]

    other_id = (
        "1" if robot_id == "0" else "0"
    )

    obstacles = [
        {
            "name": item["name"],
            "center_cm": item["center_cm"],
            "radius_cm": item["radius_cm"],
        }
        for item in objects.values()
    ]

    obstacles.append({
        "name": robots[other_id]["name"],
        "center_cm": positions[other_id],
        "radius_cm": radii[other_id],
    })

    grid = OccupancyGrid(
        width=arena["width_cm"],
        length=arena["length_cm"],
        cell_size=arena["cell_size_cm"],
        robot_radius=radii[robot_id],
        obstacles=obstacles,
    )

    start = positions[robot_id]

    if not grid.point_free(start):
        raise RuntimeError(
            f"Unsafe start for robot {robot_id}: "
            f"{start}"
        )

    center = target["center_cm"]

    approach_radius = (
        radii[robot_id]
        + target["radius_cm"]
        + extra_margin
    )

    candidates = []
    rejected = 0

    for angle_deg in range(
        0, 360, angular_step
    ):

        angle = math.radians(angle_deg)

        goal = (
            center[0]
            + approach_radius * math.cos(angle),

            center[1]
            + approach_radius * math.sin(angle),
        )

        if not grid.point_free(goal):
            rejected += 1
            continue

        plan = astar(grid, start, goal)

        if plan is None:
            rejected += 1
            continue

        waypoints = simplify_path(
            grid, plan["path_cm"]
        )

        if not all(
            grid.segment_free(a, b)
            for a, b in zip(
                waypoints, waypoints[1:]
            )
        ):
            rejected += 1
            continue

        length = sum(
            math.dist(a, b)
            for a, b in zip(
                waypoints, waypoints[1:]
            )
        )

        final_heading = math.degrees(
            math.atan2(
                center[1] - goal[1],
                center[0] - goal[0],
            )
        ) % 360

        candidates.append({
            "approach_angle_deg": angle_deg,
            "goal_cm": goal,
            "final_heading_deg": final_heading,
            "waypoints_cm": waypoints,
            "path_length_cm": length,
            "expanded_nodes": plan[
                "expanded_nodes"
            ],
        })

    if not candidates:
        raise RuntimeError(
            f"No safe approach for robot {robot_id}"
        )

    best = min(
        candidates,
        key=lambda c: c["path_length_cm"],
    )

    return {
        "robot_id": robot_id,
        "name": robots[robot_id]["name"],
        "target_id": object_id,
        "target_name": target["name"],
        "target_center_cm": center,
        "start_cm": start,
        "robot_safety_radius_cm": radii[robot_id],
        "approach_distance_cm": approach_radius,
        "candidate_count": (
            len(candidates) + rejected
        ),
        "valid_candidates": len(candidates),
        "rejected_candidates": rejected,
        "obstacles": obstacles,
        "selected_approach": best,
        "collision_free_in_model": True,
    }


report = {
    "version": "V406.5",
    "experiment": "EXP23",
    "mode": "STATIC_SCENE_PLANNING_ONLY",
    "source_image": scene["image"],
    "initial_positions_cm": positions.copy(),
    "objects": objects,
    "planning_order": ["0", "1"],
    "robots": {},
    "navigation_authorized": False,
    "requires_live_replanning": True,
}

print("=" * 70)
print("V406.5 - AUTOMATIC OBJECT APPROACH")
print("=" * 70)

for robot_id, object_id in [
    ("0", "1"),
    ("1", "2"),
]:

    started = time.perf_counter()

    result = plan_approach(
        robot_id,
        object_id,
        positions,
    )

    elapsed = (
        time.perf_counter() - started
    ) * 1000

    result["planning_time_ms"] = elapsed

    best = result["selected_approach"]

    report["robots"][robot_id] = result

    print("\n" + "=" * 70)
    print("Robot:", result["name"])
    print("Target:", result["target_name"])
    print("=" * 70)

    print("Start:", result["start_cm"])
    print("Object:", result["target_center_cm"])

    print(
        "Approach distance:",
        round(result["approach_distance_cm"], 3),
        "cm",
    )

    print("Candidates:", result["candidate_count"])
    print("Valid:", result["valid_candidates"])
    print("Rejected:", result["rejected_candidates"])

    print("Selected goal:", best["goal_cm"])

    print(
        "Final heading:",
        round(best["final_heading_deg"], 2),
        "deg",
    )

    print(
        "Path length:",
        round(best["path_length_cm"], 3),
        "cm",
    )

    print("\nWAYPOINTS")

    for index, point in enumerate(
        best["waypoints_cm"]
    ):
        print(
            index,
            f"({point[0]:.3f}, {point[1]:.3f})"
        )

    print("Planning time ms:", round(elapsed, 3))
    print("Collision free in model: True")
    print("RESULT: PASS")

    # Simulated arrival of the first robot.
    positions[robot_id] = best["goal_cm"]

report["simulated_final_positions_cm"] = positions
report["result"] = "PASS_PLANNING"

output = (
    ROOT / "evidencias/planeamento/metricas"
    / "V406_EXP23_object_approach.json"
)

output.write_text(
    json.dumps(report, indent=2, allow_nan=False)
)

print("\n" + "=" * 70)
print("FINAL RESULT: PASS_PLANNING")
print("NAVIGATION AUTHORIZED: FALSE")
print("Report:", output)

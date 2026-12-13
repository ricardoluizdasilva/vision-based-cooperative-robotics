"""V417.4 - Object approach planning.

Experimental planning only.
No physical motor access.
"""

import math

from src.planning.astar import astar, simplify_path


def plan_object_approach(
    grid,
    start,
    target_position,
    target_radius,
    approach_margin_cm=5.0,
    angular_step_deg=10,
):

    if not grid.point_free(start):
        raise RuntimeError("UNSAFE_INITIAL_POSITION")

    if target_radius <= 0 or approach_margin_cm <= 0:
        raise ValueError("INVALID_APPROACH_PARAMETERS")

    if not 0 < angular_step_deg <= 90:
        raise ValueError("INVALID_ANGULAR_STEP")

    approach_distance = (
        grid.radius
        + target_radius
        + approach_margin_cm
    )

    candidates = []

    for angle in range(0, 360, angular_step_deg):

        theta = math.radians(angle)

        goal = (
            target_position[0]
            + approach_distance * math.cos(theta),
            target_position[1]
            + approach_distance * math.sin(theta),
        )

        if not grid.point_free(goal):
            continue

        plan = astar(grid, start, goal)

        if plan is None:
            continue

        path = simplify_path(
            grid,
            plan["path_cm"],
        )

        if not all(
            grid.segment_free(a, b)
            for a, b in zip(path, path[1:])
        ):
            continue

        length = sum(
            math.dist(a, b)
            for a, b in zip(path, path[1:])
        )

        heading = math.degrees(
            math.atan2(
                target_position[1] - goal[1],
                target_position[0] - goal[0],
            )
        ) % 360

        candidates.append({
            "goal_cm": goal,
            "target_heading_deg": heading,
            "approach_angle_deg": angle,
            "path_cm": path,
            "path_length_cm": length,
            "approach_distance_cm": approach_distance,
        })

    if not candidates:
        raise RuntimeError("NO_FEASIBLE_OBJECT_APPROACH")

    best = min(
        candidates,
        key=lambda item: item["path_length_cm"],
    )

    return {
        **best,
        "feasible_candidates": len(candidates),
        "collision_free_in_model": True,
        "navigation_authorized": False,
    }

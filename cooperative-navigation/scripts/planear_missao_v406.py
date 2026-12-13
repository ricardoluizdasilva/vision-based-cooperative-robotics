"""V406.3 - Live localization and sequential A* planning."""

import argparse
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

parser = argparse.ArgumentParser()

parser.add_argument(
    "--thymio-goal",
    nargs=2,
    type=float,
    required=True,
)

parser.add_argument(
    "--keyestudio-goal",
    nargs=2,
    type=float,
    required=True,
)

args = parser.parse_args()

config = json.loads(
    (ROOT / "config/planning/planner_v406.json")
    .read_text()
)

STATE = ROOT / "runtime/robot_poses.json"
OUTPUT = ROOT / "runtime/mission_plan.json"

# Preliminary freshness limit for planning only.
MAX_STATE_AGE_S = 1.0

robots = config["robots"]
arena = config["arena"]


def publish(report):

    temporary = OUTPUT.with_suffix(".tmp")

    temporary.write_text(
        json.dumps(
            report,
            indent=2,
            allow_nan=False,
        ),
        encoding="utf-8",
    )

    temporary.replace(OUTPUT)


def read_state():

    state = json.loads(STATE.read_text())

    if not state["localization_valid"]:
        raise RuntimeError(
            f"Invalid localization: {state['reason']}"
        )

    age = (
        time.monotonic_ns()
        - state["timestamp_monotonic_ns"]
    ) / 1e9

    if not 0 <= age <= MAX_STATE_AGE_S:
        raise RuntimeError(
            f"Stale localization: {age:.3f} s"
        )

    positions = {}

    for marker_id in ["0", "1"]:

        robot = state["robots"][marker_id]

        position = (
            float(robot["x_cm"]),
            float(robot["y_cm"]),
        )

        if not all(map(math.isfinite, position)):
            raise RuntimeError("Non-finite position")

        if not robot["inside_arena"]:
            raise RuntimeError(
                f"Robot outside arena: {marker_id}"
            )

        positions[marker_id] = position

    return state, positions, age


def main():

    publish({
        "version": "V406.3",
        "status": "PLANNING",
        "navigation_authorized": False,
    })

    state, positions, age = read_state()

    goals = {
        "0": tuple(args.thymio_goal),
        "1": tuple(args.keyestudio_goal),
    }

    if not all(
        math.isfinite(value)
        for goal in goals.values()
        for value in goal
    ):
        raise ValueError("Non-finite goal")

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
        "version": "V406.3",
        "experiment": "EXP21",
        "mode": "LIVE_PERCEPTION_PLANNING_ONLY",
        "source_session": state["session"],
        "source_frame": state["frame_id"],
        "source_timestamp_unix": state["timestamp_unix"],
        "source_state_age_s": age,
        "initial_positions_cm": positions.copy(),
        "goals_cm": goals,
        "planning_order": ["0", "1"],
        "robots": {},
        "position_reference": "marker_center",
        "navigation_authorized": False,
    }

    print("=" * 70)
    print("V406.3 - LIVE MISSION PLANNING")
    print("=" * 70)

    print("Source session:", state["session"])
    print("Source frame:", state["frame_id"])
    print("State age ms:", round(age * 1000, 2))

    for marker_id in ["0", "1"]:

        other_id = (
            "1" if marker_id == "0" else "0"
        )

        start = positions[marker_id]
        goal = goals[marker_id]

        obstacles = [{
            "name": robots[other_id]["name"],
            "center_cm": positions[other_id],
            "radius_cm": radii[other_id],
        }]

        grid = OccupancyGrid(
            width=arena["width_cm"],
            length=arena["length_cm"],
            cell_size=arena["cell_size_cm"],
            robot_radius=radii[marker_id],
            obstacles=obstacles,
        )

        started = time.perf_counter()

        plan = astar(grid, start, goal)

        if plan is None:
            raise RuntimeError(
                f"No path for robot {marker_id}"
            )

        waypoints = simplify_path(
            grid, plan["path_cm"]
        )

        elapsed_ms = (
            time.perf_counter() - started
        ) * 1000

        safe = all(
            grid.segment_free(a, b)
            for a, b in zip(
                waypoints, waypoints[1:]
            )
        )

        if not safe:
            raise RuntimeError("Unsafe path")

        length = sum(
            math.dist(a, b)
            for a, b in zip(
                waypoints, waypoints[1:]
            )
        )

        report["robots"][marker_id] = {
            "name": robots[marker_id]["name"],
            "start_cm": start,
            "goal_cm": goal,
            "heading_deg": state["robots"][
                marker_id
            ]["robot_heading_deg"],
            "obstacles": obstacles,
            "waypoints_cm": waypoints,
            "path_length_cm": length,
            "planning_time_ms": elapsed_ms,
            "collision_free_in_model": True,
        }

        print("\nRobot:", robots[marker_id]["name"])
        print("Live start:", start)
        print("Goal:", goal)
        print("Waypoints:", waypoints)
        print("Path length cm:", round(length, 3))
        print("Planning time ms:", round(elapsed_ms, 3))
        print("RESULT: PASS")

        # Hypothetical arrival for sequential planning.
        positions[marker_id] = goal

    report["status"] = "PLAN_AVAILABLE"

    report["simulated_final_positions_cm"] = positions

    report["requires_replanning_before_execution"] = True

    publish(report)

    evidence = (
        ROOT / "evidencias/planeamento/metricas"
        / "V406_EXP21_live_planning.json"
    )

    evidence.write_text(
        json.dumps(report, indent=2, allow_nan=False)
    )

    print("\nFINAL RESULT: PASS_PLANNING")
    print("Report:", evidence)
    print("NAVIGATION AUTHORIZED: FALSE")


if __name__ == "__main__":

    try:
        main()

    except (
        RuntimeError,
        ValueError,
        OSError,
        KeyError,
    ) as error:

        publish({
            "version": "V406.3",
            "status": "PLAN_REJECTED",
            "reason": str(error),
            "navigation_authorized": False,
        })

        print("PLAN REJECTED:", error)
        raise SystemExit(1)

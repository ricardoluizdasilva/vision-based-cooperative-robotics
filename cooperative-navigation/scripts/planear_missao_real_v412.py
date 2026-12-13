"""V412.4 - EXP40B planning from live robot poses.

Real perception.
Virtual goals.
Sequential cooperative planning.
No physical actuation.
"""

import json
import math
import time

from pathlib import Path
from datetime import datetime

from src.planning.astar import (
    OccupancyGrid,
    astar,
    simplify_path,
)

from src.safety.sensor_freshness import (
    boottime_ns,
    validate_sensor_freshness,
)


ROOT = Path(__file__).resolve().parents[1]

STATE_PATH = ROOT / "runtime/robot_poses.json"

WIDTH = 100.0
LENGTH = 130.0
CELL_SIZE = 5.0

RADII = {
    "0": math.hypot(11.0, 10.8) / 2 + 3.0,
    "1": math.hypot(16.0, 23.5) / 2 + 3.0,
}

NAMES = {
    "0": "Thymio",
    "1": "Keyestudio",
}


def require(condition, reason):

    if not condition:
        raise RuntimeError(reason)


def read_live_pose():

    deadline = time.monotonic() + 10

    while time.monotonic() < deadline:

        state = json.loads(STATE_PATH.read_text())

        valid, reason = validate_sensor_freshness(
            state,
            max_age_ms=500,
            now_ns=boottime_ns(),
        )

        if (
            valid
            and state.get("localization_valid") is True
            and state.get("navigation_authorized") is False
            and {"0", "1"}.issubset(
                state.get("robots", {})
            )
            and {10, 11, 13}.issubset(
                state.get("fixed_references", [])
            )
        ):

            return state

        time.sleep(0.02)

    raise RuntimeError("NO_FRESH_VALID_LOCALIZATION")


def obstacle(robot_id, position):

    return {
        "name": NAMES[robot_id],
        "center_cm": list(position),
        "radius_cm": RADII[robot_id],
    }


def plan_robot(robot_id, start, other_position):

    other_id = "1" if robot_id == "0" else "0"

    obstacles = [
        obstacle(other_id, other_position)
    ]

    grid = OccupancyGrid(
        WIDTH,
        LENGTH,
        CELL_SIZE,
        RADII[robot_id],
        obstacles,
    )

    require(
        grid.point_free(start),
        f"UNSAFE_START_IN_MODEL: {NAMES[robot_id]}",
    )

    # Select a virtual goal from interior grid points.
    # Prefer goals between 20 and 45 cm from the start.

    candidates = []

    for x in range(20, 81, 5):

        for y in range(20, 111, 5):

            goal = (float(x), float(y))

            distance = math.dist(start, goal)

            if (
                20 <= distance <= 45
                and grid.point_free(goal)
            ):

                candidates.append((
                    abs(distance - 30),
                    goal,
                ))

    candidates.sort()

    started = time.monotonic_ns()

    for _, goal in candidates:

        result = astar(grid, start, goal)

        if result is None:
            continue

        path = [
            tuple(point)
            for point in result["path_cm"]
        ]

        if not path or path[0] != start:
            path.insert(0, start)

        if path[-1] != goal:
            path.append(goal)

        path = simplify_path(grid, path)

        collision_free = all(
            grid.segment_free(a, b)
            for a, b in zip(path, path[1:])
        )

        if not collision_free:
            continue

        require(
            all(grid.point_free(p) for p in path),
            "UNSAFE_WAYPOINT",
        )

        length = sum(
            math.dist(a, b)
            for a, b in zip(path, path[1:])
        )

        return {
            "robot_id": robot_id,
            "name": NAMES[robot_id],
            "start_cm": list(start),
            "goal_cm": list(goal),
            "waypoints_cm": path,
            "obstacles": obstacles,
            "radius_cm": RADII[robot_id],
            "path_length_cm": length,
            "expanded_nodes": result["expanded_nodes"],
            "planning_time_ms": (
                time.monotonic_ns() - started
            ) / 1e6,
            "collision_free_in_model": True,
        }

    raise RuntimeError(
        f"NO_FEASIBLE_VIRTUAL_GOAL: {robot_id}"
    )


def main():

    report = {
        "version": "V412.4",
        "experiment": "EXP40B",
        "simulation_only": True,
        "real_perception": True,
        "virtual_goals": True,
        "navigation_authorized": False,
        "physical_commands_sent": 0,
        "planning_order": ["0", "1"],
        "robots": {},
        "result": "FAIL",
    }

    try:

        state = read_live_pose()

        positions = {}

        for robot_id in ("0", "1"):

            robot = state["robots"][robot_id]

            position = (
                float(robot["x_cm"]),
                float(robot["y_cm"]),
            )

            require(
                all(map(math.isfinite, position)),
                "NON_FINITE_POSITION",
            )

            positions[robot_id] = position

            print(
                NAMES[robot_id],
                "REAL POSITION:",
                tuple(round(v, 3) for v in position),
            )

        separation = math.dist(
            positions["0"], positions["1"]
        )

        require(
            separation > RADII["0"] + RADII["1"],
            "ROBOTS_TOO_CLOSE_IN_MODEL",
        )

        report["source_session"] = state["session"]
        report["source_frame"] = state["frame_id"]

        report["source_sensor_timestamp_ns"] = (
            state["sensor_timestamp_ns"]
        )

        report["initial_positions_cm"] = positions

        report["initial_headings_deg"] = {
            robot_id: state["robots"][robot_id][
                "robot_heading_deg"
            ]
            for robot_id in ("0", "1")
        }

        report["initial_separation_cm"] = separation

        thymio = plan_robot(
            "0",
            positions["0"],
            positions["1"],
        )

        report["robots"]["0"] = thymio

        # The second robot is planned assuming the
        # first robot has reached its virtual goal.

        keyestudio = plan_robot(
            "1",
            positions["1"],
            thymio["goal_cm"],
        )

        report["robots"]["1"] = keyestudio

        report["requires_replanning_before_execution"] = True

        report["result"] = "PASS"

        for robot in report["robots"].values():

            print()
            print("ROBOT:", robot["name"])
            print("START:", robot["start_cm"])
            print("VIRTUAL GOAL:", robot["goal_cm"])
            print("WAYPOINTS:", robot["waypoints_cm"])
            print(
                "PATH LENGTH CM:",
                round(robot["path_length_cm"], 3),
            )
            print(
                "PLANNING TIME MS:",
                round(robot["planning_time_ms"], 3),
            )
            print("COLLISION FREE IN MODEL: PASS")

    except Exception as error:

        report["error"] = str(error)

        print("ERROR:", error)

    output = (
        ROOT / "evidencias/planeamento/metricas"
        / (
            "V4124_EXP40B_REAL_POSE_PLANNING_"
            + datetime.now().strftime(
                "%Y%m%d_%H%M%S_%f"
            )
            + ".json"
        )
    )

    output.parent.mkdir(
        parents=True,
        exist_ok=True,
    )

    output.write_text(
        json.dumps(
            report,
            indent=2,
            allow_nan=False,
        ) + "\n"
    )

    print()
    print("=" * 65)
    print("RESULT:", report["result"])
    print("PLANNED ROBOTS:", len(report["robots"]))
    print("NAVIGATION AUTHORIZED: FALSE")
    print("PHYSICAL COMMANDS SENT: 0")
    print("REPORT:", output)

    return 0 if report["result"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())

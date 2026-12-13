"""EXP25 - Live perception with simulated motion authorization."""

import json
import math
import sys
import time

from datetime import datetime
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.planning.astar import (
    OccupancyGrid,
    astar,
    simplify_path,
)

from src.safety.models import MotionRequest
from src.safety.validators import SafetyValidator
from src.safety.supervisor import CentralSafetySupervisor


def load(path):
    return json.loads(
        (ROOT / path).read_text()
    )


safety = load("config/safety/safety_v407.json")
planner = load("config/planning/planner_v406.json")

scene = load(
    "evidencias/planeamento/metricas/"
    "V406_EXP23_object_approach.json"
)

validator = SafetyValidator(safety, planner)
supervisor = CentralSafetySupervisor(validator)

state_path = ROOT / "runtime/robot_poses.json"

obstacles = [
    {
        "name": obj["name"],
        "center_cm": obj["center_cm"],
        "radius_cm": obj["radius_cm"],
    }
    for obj in scene["objects"].values()
]

report = {
    "version": "V407.1.2",
    "experiment": "EXP25",
    "mode": "LIVE_PERCEPTION_SIMULATED_EXECUTION",
    "communication_simulated": True,
    "stop_confirmation_simulated": True,
    "physical_commands_sent": 0,
    "navigation_authorized": False,
    "obstacle_source": "EXP23_STATIC_SCENE",
    "events": [],
    "robots": {},
}


def record(event, decision):

    item = {
        "event": event,
        "timestamp_monotonic_ns": time.monotonic_ns(),
        **decision.to_dict(),
    }

    report["events"].append(item)

    print(
        f"{event}: {decision.state}"
        f" | {decision.reason}"
    )

    if decision.navigation_authorized:
        raise RuntimeError(
            "Unexpected physical authorization"
        )

    if decision.state == "FAULT":
        raise RuntimeError(decision.reason)


def read_state():

    try:
        return json.loads(state_path.read_text())
    except (OSError, ValueError):
        return {
            "localization_valid": False,
            "reason": "STATE_UNAVAILABLE",
        }


def position(state, robot_id):

    robot = state["robots"][robot_id]

    return (
        robot["x_cm"],
        robot["y_cm"],
    )


def wait_initial_state(timeout_s=20):

    deadline = time.monotonic() + timeout_s

    reason = "NO_STATE"

    while time.monotonic() < deadline:

        state = read_state()

        valid, reason = validator.validate_perception(
            state,
            time.monotonic_ns(),
        )

        if valid:
            return state

        time.sleep(0.05)

    raise RuntimeError(
        f"No valid initial perception: {reason}"
    )


def wait_new_state(after_frame, after_ns):

    deadline = time.monotonic() + 2.0

    while time.monotonic() < deadline:

        state = read_state()

        decision = supervisor.tick(
            state,
            communication_ok=True,
        )

        if decision.state == "FAULT":
            record("WAIT_NEW_FRAME", decision)

        if (
            state["frame_id"] > after_frame
            and state["timestamp_monotonic_ns"] > after_ns
        ):
            return state

        time.sleep(0.02)

    raise RuntimeError("NEW_FRAME_TIMEOUT")


def plan_increment(robot_id, state):

    other_id = "1" if robot_id == "0" else "0"

    start = position(state, robot_id)

    goal = tuple(
        scene["robots"][robot_id]
        ["selected_approach"]["goal_cm"]
    )

    occupied = obstacles + [
        {
            "name": f"robot_{other_id}",
            "center_cm": position(state, other_id),
            "radius_cm": validator.radii[other_id],
        }
    ]

    arena = planner["arena"]

    grid = OccupancyGrid(
        width=arena["width_cm"],
        length=arena["length_cm"],
        cell_size=arena["cell_size_cm"],
        robot_radius=validator.radii[robot_id],
        obstacles=occupied,
    )

    plan = astar(grid, start, goal)

    if plan is None:
        raise RuntimeError(
            f"No path available for robot {robot_id}"
        )

    waypoints = simplify_path(
        grid,
        plan["path_cm"],
    )

    waypoint = next(
        (
            point for point in waypoints
            if math.dist(start, point) > 1e-6
        ),
        None,
    )

    if waypoint is None:
        raise RuntimeError(
            "No movement required or available"
        )

    distance = math.dist(start, waypoint)

    step = min(0.5, distance)

    target = (
        start[0] + step *
        (waypoint[0] - start[0]) / distance,

        start[1] + step *
        (waypoint[1] - start[1]) / distance,
    )

    request = MotionRequest(
        robot_id=robot_id,
        goal_x_cm=target[0],
        goal_y_cm=target[1],
        duration_ms=100,
    )

    report["robots"][robot_id] = {
        "name": planner["robots"][robot_id]["name"],
        "observed_start_cm": start,
        "mission_goal_cm": goal,
        "planned_waypoints_cm": waypoints,
        "simulated_step_cm": step,
        "simulated_target_cm": target,
        "source_frame": state["frame_id"],
        "physical_motion_executed": False,
    }

    print("\nRobot:", robot_id)
    print("Observed start:", start)
    print("Mission goal:", goal)
    print("Simulated target:", target)
    print("Frame:", state["frame_id"])

    return request


def simulated_pulse(robot_id, state):

    request = plan_increment(robot_id, state)

    decision = supervisor.request_motion(
        request,
        state,
        obstacles,
        communication_ok=True,
        both_stopped=True,
    )

    record(f"REQUEST_ROBOT_{robot_id}", decision)

    if not decision.simulated_motion_authorized:
        raise RuntimeError("SIMULATED_MOVE_REJECTED")

    deadline = time.monotonic() + 1.0

    while time.monotonic() < deadline:

        decision = supervisor.tick(
            read_state(),
            communication_ok=True,
        )

        if decision.state == "FAULT":
            record("MONITORING_FAULT", decision)

        if decision.state == "STOPPING":

            record("SIMULATED_STOP_REQUEST", decision)

            decision = supervisor.confirm_stop(
                both_stopped=True,
            )

            record("SIMULATED_STOP_CONFIRMATION", decision)

            report["robots"][robot_id]["result"] = "PASS"

            return time.monotonic_ns()

        time.sleep(0.02)

    raise RuntimeError("SIMULATION_LOOP_TIMEOUT")


print("=" * 65)
print("V407.1.2 - EXP25 LIVE PERCEPTION DRY RUN")
print("=" * 65)
print("PHYSICAL MOTION DISABLED")

try:

    initial_state = wait_initial_state()

    report["source_session"] = initial_state["session"]

    print("Session:", initial_state["session"])
    print("Initial frame:", initial_state["frame_id"])

    decision = supervisor.arm(
        initial_state,
        communication_ok=True,
        both_stopped=True,
    )

    record("SIMULATED_ARM", decision)

    stop_ns = simulated_pulse("0", initial_state)

    second_state = wait_new_state(
        initial_state["frame_id"],
        stop_ns,
    )

    simulated_pulse("1", second_state)

    record(
        "DRY_RUN_COMPLETED",
        supervisor.complete(both_stopped=True),
    )

    report["result"] = "PASS_DRY_RUN"

except (RuntimeError, ValueError, KeyError) as error:

    decision = supervisor.fault(str(error))

    report["events"].append(decision.to_dict())
    report["result"] = "FAIL_DRY_RUN"
    report["error"] = str(error)

    print("\nFAIL:", error)

finally:

    output_dir = ROOT / "evidencias/seguranca/metricas"

    output_dir.mkdir(parents=True, exist_ok=True)

    stamp = datetime.now().strftime(
        "%Y%m%d_%H%M%S_%f"
    )

    output = output_dir / (
        f"V407_EXP25_{stamp}.json"
    )

    output.write_text(
        json.dumps(
            report,
            indent=2,
            allow_nan=False,
        )
    )

    print("\n" + "=" * 65)
    print("FINAL RESULT:", report["result"])
    print("PHYSICAL COMMANDS SENT: 0")
    print("NAVIGATION AUTHORIZED: FALSE")
    print("Report:", output)

raise SystemExit(
    report["result"] != "PASS_DRY_RUN"
)

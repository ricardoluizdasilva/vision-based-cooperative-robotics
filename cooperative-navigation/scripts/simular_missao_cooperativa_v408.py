"""V408.5 - EXP31 cooperative navigation simulation."""

import json
import math
import sys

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
    Action,
    Pose,
    Waypoint,
    MotionProfile,
    IncrementalController,
)

from src.navigation.incremental_simulator import (
    IncrementalSimulator,
)

from src.safety.models import MotionRequest
from src.safety.validators import SafetyValidator
from src.safety.supervisor import CentralSafetySupervisor


def load(path):
    return json.loads((ROOT / path).read_text())


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


safety = load("config/safety/safety_v408_simulation.json")
planner = load("config/planning/planner_v406.json")

model = load(
    "config/robots/motion_model_keyestudio_v407.json"
)

actions = model["actions"]

profiles = {
    "0": MotionProfile(1.6, 22.5, -22.5, 500),
    "1": MotionProfile(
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
}

names = {
    "0": "Thymio",
    "1": "Keyestudio",
}

scenarios = [
    {
        "id": "EXP31A",
        "name": "PARALLEL_GOALS",
        "start": {
            "0": Pose(25, 30, 90),
            "1": Pose(75, 30, 90),
        },
        "goals": {
            "0": (25, 95),
            "1": (75, 95),
        },
        "order": ["0", "1"],
        "obstacles": [],
    },
    {
        "id": "EXP31B",
        "name": "DIAGONAL_GOALS",
        "start": {
            "0": Pose(25, 25, 0),
            "1": Pose(75, 25, 90),
        },
        "goals": {
            "0": (70, 105),
            "1": (25, 90),
        },
        "order": ["0", "1"],
        "obstacles": [],
    },
    {
        "id": "EXP31C",
        "name": "STATIC_OBSTACLE",
        "start": {
            "0": Pose(25, 25, 90),
            "1": Pose(75, 25, 90),
        },
        "goals": {
            "0": (25, 100),
            "1": (75, 100),
        },
        "order": ["1", "0"],
        "obstacles": [
            {
                "name": "central_obstacle",
                "center_cm": (50, 65),
                "radius_cm": 7,
            }
        ],
    },
]


def run_scenario(scenario):

    validator = SafetyValidator(safety, planner)
    supervisor = CentralSafetySupervisor(validator)

    poses = dict(scenario["start"])

    frame = 1
    now_ns = 1_000_000_000

    def perception():
        return {
            "session": scenario["id"],
            "frame_id": frame,
            "timestamp_monotonic_ns": now_ns,
            "localization_valid": True,
            "fixed_references": [10, 11, 13],
            "navigation_authorized": False,
            "robots": {
                rid: {
                    "x_cm": pose.x_cm,
                    "y_cm": pose.y_cm,
                    "robot_heading_deg": (
                        pose.heading_deg % 360
                    ),
                    "inside_arena": True,
                }
                for rid, pose in poses.items()
            },
        }

    def separation():
        return math.hypot(
            poses["0"].x_cm - poses["1"].x_cm,
            poses["0"].y_cm - poses["1"].y_cm,
        )

    required_separation = (
        validator.radii["0"]
        + validator.radii["1"]
    )

    minimum_separation = separation()

    result = {
        "scenario": scenario["id"],
        "name": scenario["name"],
        "status": "FAIL",
        "initial_poses": {
            rid: asdict(pose)
            for rid, pose in poses.items()
        },
        "goals": scenario["goals"],
        "obstacles": scenario["obstacles"],
        "execution_order": scenario["order"],
        "missions": [],
        "history": [],
        "authorized_impulses": 0,
        "confirmed_stops": 0,
        "navigation_authorized": False,
    }

    try:

        decision = supervisor.arm(
            perception(),
            communication_ok=True,
            both_stopped=True,
            now_ns=now_ns,
        )

        require(
            decision.state == "READY",
            decision.reason,
        )

        for robot_id in scenario["order"]:

            other_id = (
                "1" if robot_id == "0" else "0"
            )

            profile = profiles[robot_id]
            obstacles = list(scenario["obstacles"])

            occupied = obstacles + [
                {
                    "name": names[other_id],
                    "center_cm": (
                        poses[other_id].x_cm,
                        poses[other_id].y_cm,
                    ),
                    "radius_cm": validator.radii[other_id],
                }
            ]

            grid = OccupancyGrid(
                100,
                130,
                5,
                validator.radii[robot_id] + 2.0,
                occupied,
            )

            initial = poses[robot_id]
            goal = scenario["goals"][robot_id]

            plan = astar(
                grid,
                (initial.x_cm, initial.y_cm),
                goal,
            )

            require(
                plan is not None,
                "NO_COOPERATIVE_PATH",
            )

            path = simplify_path(
                grid,
                plan["path_cm"],
            )

            controller = IncrementalController(
                profile,
                goal_tolerance_cm=2.0,
                heading_tolerance_deg=5.0,
            )

            simulator = IncrementalSimulator(
                controller,
                max_steps=1000,
            )

            mission = {
                "robot_id": robot_id,
                "robot": names[robot_id],
                "planned_path_cm": path,
                "stationary_robot_pose": (
                    asdict(poses[other_id])
                ),
                "impulses": 0,
                "status": "FAIL",
            }

            result["missions"].append(mission)

            for waypoint_index, point in enumerate(path):

                waypoint = Waypoint(*point)

                while True:

                    pose = poses[robot_id]

                    decision = controller.decide(
                        pose,
                        waypoint,
                    )

                    if decision.action == Action.GOAL_REACHED:
                        break

                    require(
                        decision.action != Action.STOP,
                        decision.reason,
                    )

                    require(
                        mission["impulses"] < 1000,
                        "MAXIMUM_STEPS_EXCEEDED",
                    )

                    candidate = simulator.apply_action(
                        pose,
                        decision.action,
                    )

                    frame += 1
                    now_ns += 1_000_000

                    request = MotionRequest(
                        robot_id=robot_id,
                        goal_x_cm=candidate.x_cm,
                        goal_y_cm=candidate.y_cm,
                        duration_ms=profile.duration_ms,
                    )

                    authorization = supervisor.request_motion(
                        request,
                        perception(),
                        obstacles,
                        communication_ok=True,
                        both_stopped=True,
                        now_ns=now_ns,
                    )

                    require(
                        authorization.simulated_motion_authorized,
                        authorization.reason,
                    )

                    require(
                        authorization.navigation_authorized
                        is False,
                        "PHYSICAL_AUTHORIZATION_FORBIDDEN",
                    )

                    result["authorized_impulses"] += 1

                    poses[robot_id] = candidate

                    now_ns += (
                        profile.duration_ms * 1_000_000
                    )

                    frame += 1

                    stopping = supervisor.tick(
                        perception(),
                        communication_ok=True,
                        now_ns=now_ns,
                    )

                    require(
                        stopping.state == "STOPPING"
                        and stopping.stop_required,
                        stopping.reason,
                    )

                    now_ns += 1_000_000

                    stopped = supervisor.confirm_stop(
                        both_stopped=True,
                        now_ns=now_ns,
                    )

                    require(
                        stopped.state == "READY",
                        stopped.reason,
                    )

                    result["confirmed_stops"] += 1
                    mission["impulses"] += 1

                    current_separation = separation()

                    minimum_separation = min(
                        minimum_separation,
                        current_separation,
                    )

                    require(
                        current_separation
                        > required_separation,
                        "ROBOT_COLLISION_RISK",
                    )

                    result["history"].append({
                        "step": len(result["history"]) + 1,
                        "robot_id": robot_id,
                        "waypoint_index": waypoint_index,
                        "action": decision.action.value,
                        "before": asdict(pose),
                        "after": asdict(candidate),
                        "both_poses": {
                            rid: asdict(p)
                            for rid, p in poses.items()
                        },
                        "separation_cm": current_separation,
                        "stop_confirmed": True,
                    })

            final = poses[robot_id]

            mission["final_pose"] = asdict(final)

            mission["goal_error_cm"] = math.hypot(
                final.x_cm - goal[0],
                final.y_cm - goal[1],
            )

            require(
                mission["goal_error_cm"] <= 2.0,
                "GOAL_TOLERANCE_EXCEEDED",
            )

            mission["status"] = "PASS"

        completion = supervisor.complete(
            both_stopped=True
        )

        require(
            completion.state == "COMPLETED",
            completion.reason,
        )

        result["status"] = "PASS"

    except Exception as error:

        result["error"] = str(error)

        supervisor.fault(str(error))

    result["minimum_robot_separation_cm"] = (
        minimum_separation
    )

    result["required_separation_cm"] = (
        required_separation
    )

    result["final_supervisor_state"] = (
        supervisor.state.value
    )

    result["final_poses"] = {
        rid: asdict(pose)
        for rid, pose in poses.items()
    }

    return result


report = {
    "version": "V408.5",
    "experiment": "EXP31",
    "simulation_only": True,
    "physical_commands_sent": 0,
    "navigation_authorized": False,
    "results": [],
}

for scenario in scenarios:

    result = run_scenario(scenario)
    report["results"].append(result)

    print("\n" + "=" * 65)
    print("SCENARIO:", result["scenario"])
    print("NAME:", result["name"])
    print("STATUS:", result["status"])
    print("AUTHORIZED:", result["authorized_impulses"])
    print("CONFIRMED STOPS:", result["confirmed_stops"])
    print("MIN SEPARATION:", result["minimum_robot_separation_cm"])
    print("REQUIRED SEPARATION:", result["required_separation_cm"])
    print("SUPERVISOR:", result["final_supervisor_state"])

    for mission in result["missions"]:

        print(
            mission["robot"],
            "| IMPULSES:", mission["impulses"],
            "| ERROR CM:", mission.get("goal_error_cm"),
            "| STATUS:", mission["status"],
        )

    print("ERROR:", result.get("error"))


passed = sum(
    result["status"] == "PASS"
    for result in report["results"]
)

report["passed"] = passed
report["total"] = len(scenarios)

report["authorized_impulses"] = sum(
    r["authorized_impulses"]
    for r in report["results"]
)

report["confirmed_stops"] = sum(
    r["confirmed_stops"]
    for r in report["results"]
)

report["result"] = (
    "PASS" if passed == len(scenarios) else "FAIL"
)

stamp = datetime.now().strftime(
    "%Y%m%d_%H%M%S_%f"
)

output = (
    ROOT
    / "evidencias/seguranca/metricas"
    / f"V4085_EXP31_COOPERATIVE_{stamp}.json"
)

output.write_text(
    json.dumps(report, indent=2, allow_nan=False)
    + "\n"
)

print("\n" + "=" * 65)
print("FINAL RESULT:", report["result"])
print("SCENARIOS:", passed, "/", len(scenarios))
print("AUTHORIZED IMPULSES:", report["authorized_impulses"])
print("CONFIRMED STOPS:", report["confirmed_stops"])
print("PHYSICAL COMMANDS SENT: 0")
print("REPORT:", output)

raise SystemExit(
    0 if report["result"] == "PASS" else 1
)

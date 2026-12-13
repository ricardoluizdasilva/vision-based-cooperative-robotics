"""V417.2 - EXP44 individual Keyestudio virtual mission.

Initial positions and headings from real perception.
Experimental motion models.
Sequential simulated execution.
No physical motor access.
"""

import argparse
from src.execution.action_mapper import prepare_command
import json
import math
import time

from pathlib import Path
from datetime import datetime
from dataclasses import asdict
from collections import Counter

from src.planning.astar import (
    OccupancyGrid,
    astar,
    simplify_path,
)

from src.navigation.incremental_controller import (
    Action,
    Pose,
    Waypoint,
    IncrementalController,
)

from src.navigation.experimental_motion_model import (
    ExperimentalMotionModel,
)

from src.navigation.keyestudio_step import (
    KeyestudioNavigationStep,
)

from src.execution.coordinator import (
    ExecutionCoordinator,
)

from src.execution.simulated import SimulatedExecutor
from src.execution.models import MotorCommand

from src.safety.models import MotionRequest
from src.safety.validators import SafetyValidator
from src.safety.supervisor import CentralSafetySupervisor


ROOT = Path(__file__).resolve().parents[1]

SOURCE = (
    ROOT / "evidencias/planeamento/metricas"
    / "V4124_EXP40B_REAL_POSE_PLANNING_20261207_125912_311782.json"
)

NAMES = {
    "0": "Thymio",
    "1": "Keyestudio",
}

MOTOR_PAIRS = {
    "0": {
        Action.FORWARD: (100, 100),
        Action.TURN_LEFT: (-100, 100),
        Action.TURN_RIGHT: (100, -100),
    },
    "1": {
        Action.FORWARD: (30, 30),
        Action.TURN_LEFT: (-30, 30),
        Action.TURN_RIGHT: (30, -30),
    },
}


def load(path):
    return json.loads(Path(path).read_text())


def require(condition, reason):

    if not condition:
        raise RuntimeError(reason)


class VirtualClock:

    def __init__(self):
        self.now = 1_000_000_000

    def __call__(self):
        return self.now

    def advance(self, milliseconds):
        self.now += int(milliseconds * 1_000_000)


def main():

    parser = argparse.ArgumentParser(
        description="Individual Keyestudio virtual mission"
    )

    parser.add_argument(
        "--plan",
        type=Path,
        required=True,
    )

    args = parser.parse_args()

    object_plan = load(args.plan)

    require(
        object_plan["result"] == "PASS"
        and object_plan["navigation_authorized"] is False
        and object_plan["simulation_only"] is True,
        "INVALID_OBJECT_PLAN",
    )

    historical = load(object_plan["source"])

    goal = tuple(object_plan["plan"]["goal_cm"])
    target_position = tuple(
        object_plan["target"]["position_cm"]
    )

    started = time.monotonic()

    source = {
        "result": "PASS",
        "navigation_authorized": False,
        "source_session": "EXP22_HISTORICAL",
        "source_frame": None,
        "initial_positions_cm": {
            rid: robot["marker_position_cm"]
            for rid, robot in historical["robots"].items()
        },
        "initial_headings_deg": {
            rid: (
                robot["marker_edge_angle_deg"]
                + {"0": 91.89035917, "1": 183.17190996}[rid]
            ) % 360
            for rid, robot in historical["robots"].items()
        },
    }

    require(
        source["result"] == "PASS"
        and source["navigation_authorized"] is False,
        "INVALID_SOURCE_PLAN",
    )

    planner = load(
        ROOT / "config/planning/planner_v406.json"
    )

    safety = load(
        ROOT / "config/safety/safety_v408_simulation.json"
    )

    models = {
        "0": ExperimentalMotionModel(
            ROOT / "config/robots/motion_model_thymio_v409.json"
        ),
        "1": ExperimentalMotionModel(
            ROOT / "config/robots/motion_model_keyestudio_v407.json"
        ),
    }

    validator = SafetyValidator(safety, planner)

    supervisor = CentralSafetySupervisor(validator)

    controllers = {
        rid: IncrementalController(
            model.profile(),
            goal_tolerance_cm=2.0,
            heading_tolerance_deg=(
                15.0 if rid == "0" else 5.0
            ),
        )
        for rid, model in models.items()
    }

    executor_config = {
        "mode": "SIMULATION_ONLY",
        "physical_motion_enabled": False,
        "robots": {
            "0": {
                "protocol": "ASEBA",
                "fixed_duration_ms": 500,
                "allowed_motor_pairs": [
                    [100, 100],
                    [-100, 100],
                    [100, -100],
                ],
            },
            "1": {
                "protocol": "KRCP_V1",
                "max_duration_ms": 100,
                "max_absolute_duty": 30,
                "watchdog_timeout_ms": 500,
            },
        },
    }

    clock = VirtualClock()

    executors = {
        rid: SimulatedExecutor(
            rid,
            executor_config,
            clock=clock,
        )
        for rid in ("0", "1")
    }

    coordinator = ExecutionCoordinator(
        supervisor,
        executors,
        clock,
    )

    poses = {
        rid: Pose(
            *source["initial_positions_cm"][rid],
            float(source["initial_headings_deg"][rid]),
        )
        for rid in ("0", "1")
    }

    goals = {"1": goal}

    initial_thymio = poses["0"]

    for pose in poses.values():

        require(
            all(
                math.isfinite(value)
                for value in asdict(pose).values()
            ),
            "NON_FINITE_INITIAL_POSE",
        )

    frame = 0

    def perception():

        nonlocal frame
        frame += 1

        # Synthetic observations generated from the
        # virtual world, not new camera measurements.

        return {
            "session": "EXP44_KEYESTUDIO_VIRTUAL",
            "frame_id": frame,
            "timestamp_monotonic_ns": clock(),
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
                    "inside_arena": (
                        0 <= pose.x_cm <= 100
                        and 0 <= pose.y_cm <= 130
                    ),
                }
                for rid, pose in poses.items()
            },
        }

    def separation():

        return math.dist(
            (poses["0"].x_cm, poses["0"].y_cm),
            (poses["1"].x_cm, poses["1"].y_cm),
        )

    required_separation = (
        validator.radii["0"]
        + validator.radii["1"]
    )

    min_separation = separation()

    report = {
        "version": "V417.4.1",
        "experiment": "EXP45B_KEYESTUDIO_OBJECT_MISSION",
        "simulation_only": True,
        "physical_commands_sent": 0,
        "navigation_authorized": False,
        "initial_perception": "EXP22_HISTORICAL_SNAPSHOT",
        "subsequent_perception": "VIRTUAL_WORLD",
        "source_plan": str(args.plan),
        "source_session": source["source_session"],
        "source_frame": source["source_frame"],
        "initial_poses": {
            rid: asdict(pose)
            for rid, pose in poses.items()
        },
        "goals": goals,
        "execution_order": ["1"],
        "stationary_robots": ["0"],
        "target_type": "HISTORICAL_OBJECT_APPROACH",
        "missions": [],
        "history": [],
        "authorized_impulses": 0,
        "confirmed_stops": 0,
        "nominal_motor_duration_ms": 0,
        "result": "FAIL",
    }

    try:

        require(
            coordinator.initialize(),
            "EXECUTOR_INITIALIZATION_FAILED",
        )

        require(
            coordinator.arm_supervisor(perception()),
            "SUPERVISOR_ARM_FAILED",
        )

        print("COORDINATOR INITIALIZED: PASS")
        print("SIMULATED EXECUTORS: 2/2")

        for rid in ("1",):

            other = "0"

            obstacles = object_plan["obstacles"]

            grid = OccupancyGrid(
                100,
                130,
                5,
                validator.radii[rid],
                obstacles,
            )

            navigator = KeyestudioNavigationStep(
                models[rid],
                grid,
            )

            start = (
                poses[rid].x_cm,
                poses[rid].y_cm,
            )

            goal = goals[rid]

            plan = astar(grid, start, goal)

            require(
                plan is not None,
                "NO_INDIVIDUAL_PATH",
            )

            path = [
                tuple(point)
                for point in plan["path_cm"]
            ]

            if path[0] != start:
                path.insert(0, start)

            if path[-1] != goal:
                path.append(goal)

            path = simplify_path(grid, path)

            require(
                all(
                    grid.segment_free(a, b)
                    for a, b in zip(path, path[1:])
                ),
                "UNSAFE_PLANNED_SEGMENT",
            )

            mission = {
                "robot_id": rid,
                "robot": NAMES[rid],
                "start": asdict(poses[rid]),
                "goal": goal,
                "planned_path_cm": path,
                "impulses": 0,
                "actual_path_length_cm": 0,
                "actions": {},
                "status": "FAIL",
            }

            report["missions"].append(mission)

            counts = Counter()

            print()
            print("STARTING VIRTUAL MISSION:", NAMES[rid])
            print("GOAL:", goal)
            print("PATH:", path)

            for waypoint_index, point in enumerate(
                path + [goal]
            ):

                alignment_phase = (
                    waypoint_index == len(path)
                )

                waypoint = Waypoint(*point)

                while True:

                    pose = poses[rid]

                    if alignment_phase:

                        from src.navigation.incremental_controller import (
                            Decision,
                            normalize_angle,
                        )

                        target_heading = math.degrees(
                            math.atan2(
                                target_position[1] - pose.y_cm,
                                target_position[0] - pose.x_cm,
                            )
                        ) % 360

                        error = normalize_angle(
                            target_heading - pose.heading_deg
                        )

                        if abs(error) <= 5.0:
                            break

                        action = (
                            Action.TURN_LEFT
                            if error > 0
                            else Action.TURN_RIGHT
                        )

                        decision = Decision(
                            action,
                            math.dist(
                                (pose.x_cm, pose.y_cm), goal
                            ),
                            target_heading,
                            error,
                            "FINAL_OBJECT_ALIGNMENT",
                        )

                        proposal = {
                            "command": asdict(
                                prepare_command(rid, action)
                            ),
                            "predicted_pose": asdict(
                                models[rid].predict(pose, action)
                            ),
                        }

                    else:

                        proposal = navigator.propose(
                            pose, waypoint
                        )

                        require(
                            proposal["proposal_valid"],
                            proposal["reason"],
                        )

                        decision = navigator.controller.decide(
                            pose, waypoint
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

                    candidate = Pose(
                        **proposal["predicted_pose"]
                    )

                    require(
                        grid.segment_free(
                            (pose.x_cm, pose.y_cm),
                            (candidate.x_cm, candidate.y_cm),
                        ),
                        "UNSAFE_PREDICTED_SEGMENT",
                    )

                    duration = (
                        500 if rid == "0" else 100
                    )

                    command = MotorCommand(
                        **proposal["command"]
                    )

                    require(
                        command.duration_ms == duration,
                        "DURATION_MISMATCH",
                    )

                    request = MotionRequest(
                        robot_id=rid,
                        goal_x_cm=candidate.x_cm,
                        goal_y_cm=candidate.y_cm,
                        duration_ms=duration,
                    )

                    require(
                        coordinator.request_motion(
                            request,
                            command,
                            perception(),
                            [],
                        ),
                        "SIMULATED_AUTHORIZATION_FAILED",
                    )

                    report["authorized_impulses"] += 1

                    # Advance virtual time in 50 ms
                    # intervals to exercise supervision.

                    remaining = duration

                    while remaining > 0:

                        interval = min(50, remaining)

                        clock.advance(interval)
                        remaining -= interval

                        if remaining == 0:
                            poses[rid] = candidate

                        require(
                            coordinator.tick(perception()),
                            "SUPERVISION_FAILED",
                        )

                    if coordinator.active_robot is not None:

                        clock.advance(1)

                        require(
                            coordinator.tick(perception()),
                            "STOP_CONFIRMATION_FAILED",
                        )

                    require(
                        coordinator.active_robot is None,
                        "MOVEMENT_STILL_ACTIVE",
                    )

                    report["confirmed_stops"] += 1

                    report["nominal_motor_duration_ms"] += (
                        duration
                    )

                    mission["impulses"] += 1

                    counts[decision.action.value] += 1

                    mission["actual_path_length_cm"] += (
                        math.dist(
                            (pose.x_cm, pose.y_cm),
                            (candidate.x_cm, candidate.y_cm),
                        )
                    )

                    current_separation = separation()

                    min_separation = min(
                        min_separation,
                        current_separation,
                    )

                    require(
                        current_separation
                        > required_separation,
                        "ROBOT_COLLISION_RISK",
                    )

                    report["history"].append({
                        "step": len(report["history"]) + 1,
                        "robot_id": rid,
                        "waypoint_index": waypoint_index,
                        "action": decision.action.value,
                        "duration_ms": duration,
                        "virtual_timestamp_ns": clock(),
                        "before": asdict(pose),
                        "after": asdict(candidate),
                        "both_poses": {
                            r: asdict(p)
                            for r, p in poses.items()
                        },
                        "separation_cm": current_separation,
                        "stop_confirmed": True,
                    })

                    if mission["impulses"] % 20 == 0:

                        print(
                            NAMES[rid],
                            "IMPULSES:",
                            mission["impulses"],
                            flush=True,
                        )

            final = poses[rid]

            error = math.dist(
                (final.x_cm, final.y_cm),
                goal,
            )

            mission["final_pose"] = asdict(final)
            mission["goal_error_cm"] = error
            mission["actions"] = dict(counts)

            require(
                error <= 2.0,
                "GOAL_TOLERANCE_EXCEEDED",
            )

            final_bearing = math.degrees(
                math.atan2(
                    target_position[1] - final.y_cm,
                    target_position[0] - final.x_cm,
                )
            ) % 360

            alignment_error = abs(
                (final_bearing - final.heading_deg + 180)
                % 360 - 180
            )

            target_distance = math.dist(
                (final.x_cm, final.y_cm),
                target_position,
            )

            require(
                alignment_error <= 5.0,
                "OBJECT_ALIGNMENT_FAILED",
            )

            require(
                grid.point_free((final.x_cm, final.y_cm)),
                "UNSAFE_FINAL_POSITION",
            )

            mission["object_alignment_error_deg"] = alignment_error
            mission["target_distance_cm"] = target_distance
            mission["target"] = object_plan["target"]
            mission["status"] = "PASS"

            print("OBJECT ALIGNMENT ERROR DEG:", alignment_error)
            print("TARGET DISTANCE CM:", target_distance)

            print("ROBOT:", NAMES[rid])
            print("IMPULSES:", mission["impulses"])
            print("ACTIONS:", mission["actions"])
            print("FINAL POSE:", mission["final_pose"])
            print("GOAL ERROR CM:", error)
            print("MISSION: PASS")

        require(
            coordinator.complete(),
            "COORDINATOR_COMPLETION_FAILED",
        )

        require(
            poses["0"] == initial_thymio,
            "UNEXPECTED_THYMIO_MOVEMENT",
        )

        require(
            report["authorized_impulses"]
            == report["confirmed_stops"],
            "UNCONFIRMED_SIMULATED_STOP",
        )

        report["thymio_stationary"] = True

        report["result"] = "PASS"

    except Exception as error:

        report["error"] = str(error)

        coordinator.emergency_stop(str(error))

        print("ERROR:", error)

    report["minimum_robot_separation_cm"] = (
        min_separation
    )

    report["required_separation_cm"] = (
        required_separation
    )

    report["final_supervisor_state"] = (
        supervisor.state.value
    )

    report["coordinator_events"] = coordinator.events

    report["final_poses"] = {
        rid: asdict(pose)
        for rid, pose in poses.items()
    }

    report["final_executor_status"] = {
        rid: asdict(status)
        for rid, status in coordinator.statuses().items()
    }

    report["elapsed_computation_seconds"] = (
        time.monotonic() - started
    )

    output = (
        ROOT / "evidencias/seguranca/metricas"
        / (
            "V41741_EXP45B_OBJECT_MISSION_"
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
    print("FINAL RESULT:", report["result"])

    print(
        "MISSIONS COMPLETED:",
        sum(
            m["status"] == "PASS"
            for m in report["missions"]
        ),
        "/ 1",
    )

    for key in (
        "authorized_impulses",
        "confirmed_stops",
        "nominal_motor_duration_ms",
        "minimum_robot_separation_cm",
        "required_separation_cm",
        "final_supervisor_state",
        "elapsed_computation_seconds",
    ):

        print(key.upper() + ":", report[key])

    print("PHYSICAL COMMANDS SENT: 0")
    print("NAVIGATION AUTHORIZED: FALSE")
    print("REPORT:", output)

    return 0 if report["result"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())

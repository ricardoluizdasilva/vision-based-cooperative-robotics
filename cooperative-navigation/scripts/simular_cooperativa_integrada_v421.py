"""EXP59 - Adaptive cooperative navigation.

Simulation only. No physical actuator or network access.
"""

import argparse
import json
import math
import sys
from dataclasses import asdict
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.execution.cooperative_execution_v421 import (
    CooperativeExecution,
    SimulationClock,
)
from src.navigation.cooperative_planner_v421 import (
    CooperativePlanner,
)
from src.navigation.cooperative_uncertainty_v421 import (
    ExperimentalMotionSampler,
    ExperimentalPerception,
    SpatialBiasField,
)
from src.navigation.experimental_motion_model import (
    ExperimentalMotionModel,
)
from src.navigation.incremental_controller import (
    Action,
    IncrementalController,
    Pose,
    normalize_angle,
)
from src.planning.astar import (
    distance_to_segment,
)
from src.safety.supervisor import CentralSafetySupervisor
from src.safety.validators import SafetyValidator


def load(path):
    return json.loads((ROOT / path).read_text())


def xy(pose):
    return pose.x_cm, pose.y_cm


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def run(
    level, seed, heading_error, stochastic,
    central=True, dynamic=True,
):

    planner = load("config/planning/planner_v406.json")
    safety = load("config/safety/safety_v421_simulation.json")

    geometry = load(
        "evidencias/seguranca/metricas/"
        "V42045C_EXP58B_REFINED_HOMOGRAPHY_"
        "20261208_221813_721451.json"
    )

    field = SpatialBiasField(geometry)

    models = {
        "0": ExperimentalMotionModel(
            ROOT / "config/robots/"
            "motion_model_thymio_v409.json"
        ),
        "1": ExperimentalMotionModel(
            ROOT / "config/robots/"
            "motion_model_keyestudio_v407.json"
        ),
    }

    bias_scale = 0.0 if level == 0 else 1.0

    perception_models = {
        rid: ExperimentalPerception(
            field,
            position_error_cm=level,
            heading_error_deg=heading_error,
            bias_scale=bias_scale,
            seed=seed + int(rid),
        )
        for rid in models
    }

    samplers = {
        rid: ExperimentalMotionSampler(
            model,
            seed=seed + 100 + int(rid),
        )
        for rid, model in models.items()
    }

    controllers = {
        rid: IncrementalController(
            model.profile(),
            goal_tolerance_cm=2.0,
            heading_tolerance_deg=5.0,
        )
        for rid, model in models.items()
    }

    truth = {
        "0": Pose(28 if central else 25, 30, 90),
        "1": Pose(72 if central else 75, 30, 90),
    }

    goals = {
        "0": (28 if central else 25, 85),
        "1": (72 if central else 75, 80),
    }

    objects = [
        {
            "name": "cup",
            "center_cm": (25, 110),
            "radius_cm": 8.75,
        },
        {
            "name": "bottle",
            "center_cm": (75, 110),
            "radius_cm": 5.5,
        },
    ]

    requested_goals = dict(goals)
    goal_changes = []

    targets = {
        "0": objects[0],
        "1": objects[1],
    }

    validator = SafetyValidator(safety, planner)
    supervisor = CentralSafetySupervisor(validator)

    radii = validator.radii

    # Synthetic uncertainty envelope.
    # Not a certified physical error bound.
    bias_max = max(
        math.hypot(*vector)
        for vector in field.vectors.values()
    )

    uncertainty = level + bias_scale * bias_max

    frame = 0
    now_ns = 1_000_000_000

    clock = SimulationClock(
        initial_ns=now_ns,
    )

    execution = CooperativeExecution(
        supervisor=supervisor,
        clock=clock,
    )

    maximum_concurrent = 0

    estimates = {}
    observation_details = {}

    history = []

    distances = {"0": 0.0, "1": 0.0}
    replans = {"0": 0, "1": 0}

    reached = {"0": False, "1": False}

    authorized = 0
    confirmed = 0
    violations = 0

    minimum_separation = math.dist(
        xy(truth["0"]), xy(truth["1"])
    )

    required_separation = radii["0"] + radii["1"]

    def observe():
        nonlocal frame

        frame += 1

        for rid in models:
            observations = [
                perception_models[rid].observe(truth[rid])
                for _ in range(9)
            ]

            poses = [
                estimate for estimate, _ in observations
            ]

            n = len(poses)

            x = sum(p.x_cm for p in poses) / n
            y = sum(p.y_cm for p in poses) / n

            sin_mean = sum(
                math.sin(math.radians(p.heading_deg))
                for p in poses
            ) / n

            cos_mean = sum(
                math.cos(math.radians(p.heading_deg))
                for p in poses
            ) / n

            heading = math.degrees(
                math.atan2(sin_mean, cos_mean)
            ) % 360

            estimate = Pose(x, y, heading)

            estimates[rid] = estimate

            observation_details[rid] = {
                "fusion": "MEAN_AND_CIRCULAR_MEAN",
                "sample_count": n,
                "position_error_cm": math.dist(
                    xy(estimate), xy(truth[rid])
                ),
                "heading_error_deg": normalize_angle(
                    estimate.heading_deg
                    - truth[rid].heading_deg
                ),
                "position_dispersion_cm": math.sqrt(
                    sum(
                        math.dist(xy(p), xy(estimate))**2
                        for p in poses
                    ) / n
                ),
                "physical_position_validated": False,
            }

    def perception():

        return {
            "session": f"EXP59-{seed}-{level}",
            "frame_id": frame,
            "timestamp_monotonic_ns": now_ns,
            "localization_valid": True,
            "fixed_references": [10, 11, 12, 13],
            "navigation_authorized": False,
            "robots": {
                rid: {
                    "x_cm": pose.x_cm,
                    "y_cm": pose.y_cm,
                    "robot_heading_deg": pose.heading_deg,
                    "inside_arena": (
                        0 <= pose.x_cm <= 100
                        and 0 <= pose.y_cm <= 130
                    ),
                }
                for rid, pose in estimates.items()
            },
        }

    cooperative_planner = CooperativePlanner(
        objects=objects,
        targets=targets,
        models=models,
        controllers=controllers,
        goals=goals,
        radii=radii,
        uncertainty=uncertainty,
        goal_changes=goal_changes,
        dynamic=dynamic,
    )

    def build_grid(rid, observed, extra):

        return cooperative_planner.build_grid(
            rid, observed, extra
        )

    def decide(rid, observed):

        return cooperative_planner.decide(
            rid, observed, frame
        )


    status = "FAIL"
    reason = None

    initial_truth = {
        rid: asdict(pose)
        for rid, pose in truth.items()
    }

    try:

        observe()

        require(
            execution.initialize(perception()),
            "EXECUTION_INITIALIZATION_FAILED",
        )

        for rid in ("0", "1"):

            other = "1" if rid == "0" else "0"

            for _ in range(500):

                # The controller receives estimates only.
                action, path, predicted = decide(
                    rid, dict(estimates)
                )

                replans[rid] += 1

                if action == Action.GOAL_REACHED:
                    reached[rid] = True
                    break

                before_truth = truth[rid]
                before_estimate = estimates[rid]

                duration = models[rid].profile().duration_ms

                require(
                    execution.request(
                        rid=rid,
                        action=action,
                        predicted=predicted,
                        duration_ms=duration,
                        perception=perception(),
                        obstacles=objects,
                    ),
                    "SIMULATED_EXECUTION_REJECTED",
                )

                moving = [
                    robot_id
                    for robot_id, status
                    in execution.statuses().items()
                    if status.state == "MOVING"
                ]

                require(
                    moving == [rid],
                    "INVALID_ACTIVE_ROBOT",
                )

                maximum_concurrent = max(
                    maximum_concurrent,
                    len(moving),
                )

                # Preserve the last observation timestamp.
                # Do not manufacture fresh perception during
                # an unfinished simulated action.

                active_perception = perception()

                elapsed = 0

                while elapsed < duration:

                    delta = min(
                        50,
                        duration - elapsed,
                    )

                    clock.advance_ms(delta)

                    elapsed += delta
                    now_ns = clock()

                    if elapsed < duration:

                        require(
                            execution.tick(
                                active_perception
                            ),
                            "EXECUTION_MONITORING_FAILED",
                        )

                        moving = [
                            robot_id
                            for robot_id, status
                            in execution.statuses().items()
                            if status.state == "MOVING"
                        ]

                        require(
                            moving == [rid],
                            "UNEXPECTED_EXECUTION_STATE",
                        )

                        maximum_concurrent = max(
                            maximum_concurrent,
                            len(moving),
                        )

                authorized += 1

                # Independent simulated physical state.
                after_truth = samplers[rid].apply(
                    before_truth,
                    action,
                    stochastic=stochastic,
                )

                truth[rid] = after_truth

                distances[rid] += math.dist(
                    xy(before_truth), xy(after_truth)
                )

                # Ground-truth evaluation only.
                true_grid = build_grid(
                    rid, truth, 0.0
                )

                safe_segment = true_grid.segment_free(
                    xy(before_truth),
                    xy(after_truth),
                )

                separation = distance_to_segment(
                    xy(truth[other]),
                    xy(before_truth),
                    xy(after_truth),
                )

                minimum_separation = min(
                    minimum_separation, separation
                )

                if not safe_segment:
                    violations += 1

                now_ns = clock()

                observe()

                residual = math.dist(
                    xy(predicted), xy(estimates[rid])
                )

                history.append({
                    "step": len(history) + 1,
                    "robot_id": rid,
                    "action": action.value,
                    "planned_path_cm": path,
                    "truth_before": asdict(before_truth),
                    "truth_after": asdict(after_truth),
                    "estimate_before": asdict(before_estimate),
                    "estimate_after": asdict(estimates[rid]),
                    "predicted_pose": asdict(predicted),
                    "position_residual_cm": residual,
                    "heading_residual_deg": normalize_angle(
                        estimates[rid].heading_deg
                        - predicted.heading_deg
                    ),
                    "observation": observation_details[rid],
                    "true_segment_free": safe_segment,
                    "minimum_separation_cm": separation,
                    "stop_confirmed": False,
                })

                require(
                    execution.tick(perception()),
                    "STOP_MONITORING_FAILED",
                )

                require(
                    execution.coordinator.active_robot is None,
                    "ACTIVE_ROBOT_NOT_RELEASED",
                )

                require(
                    supervisor.state.value == "READY",
                    "SUPERVISOR_NOT_READY",
                )

                require(
                    all(
                        status.stopped
                        and not status.stop_pending
                        for status in execution.statuses().values()
                    ),
                    "STOP_NOT_CONFIRMED",
                )

                clock.advance_ms(1)
                now_ns = clock()

                confirmed += 1
                history[-1]["stop_confirmed"] = True

                # End an unsafe experimental run.
                # Never use truth to silently correct the plan.
                require(
                    safe_segment,
                    "GROUND_TRUTH_MARGIN_VIOLATION",
                )

            require(
                reached[rid],
                "ACTION_BUDGET_EXHAUSTED",
            )

        require(
            execution.complete(),
            "EXECUTION_COMPLETION_FAILED",
        )

        require(
            supervisor.state.value == "COMPLETED",
            "INVALID_FINAL_SUPERVISOR_STATE",
        )

        require(
            all(
                status.state == "DISARMED"
                and status.stopped
                and status.simulated
                and not status.physical_motion_authorized
                for status in execution.statuses().values()
            ),
            "INVALID_FINAL_EXECUTOR_STATE",
        )

        status = "PASS"

    except Exception as error:  # noqa: BLE001

        reason = str(error)
        if not execution.coordinator.fault_latched:
            execution.emergency_stop(reason)

    final_executor_statuses = {
        rid: asdict(status)
        for rid, status in execution.statuses().items()
    }

    events = list(
        execution.coordinator.events
    )

    accepted_commands = sum(
        item["event"] == "SIMULATED_COMMAND_ACCEPTED"
        for item in events
    )

    confirmed_commands = sum(
        item["event"] == "SIMULATED_STOP_CONFIRMED"
        for item in events
    )

    execution.close()

    true_errors = {
        rid: math.dist(xy(truth[rid]), goals[rid])
        for rid in models
    }

    estimated_errors = {
        rid: math.dist(xy(estimates[rid]), goals[rid])
        for rid in estimates
    }

    actual_goals_reached = sum(
        error <= 2.0
        for error in true_errors.values()
    )

    experimental_pass = (
        status == "PASS"
        and actual_goals_reached == 2
        and violations == 0
        and authorized == confirmed
        and accepted_commands == confirmed_commands
        and accepted_commands == authorized
        and maximum_concurrent <= 1
        and minimum_separation > required_separation
    )

    return {
        "version": "V421.0-experimental",
        "experiment": "EXP60C_INTEGRATED_COOPERATIVE",
        "execution_coordinator_integrated": True,
        "simulated_executors_integrated": True,
        "fixed_references": [10, 11, 12, 13],
        "accepted_executor_commands": accepted_commands,
        "confirmed_executor_stops": confirmed_commands,
        "maximum_concurrent_moving_robots": maximum_concurrent,
        "final_executor_statuses": final_executor_statuses,
        "execution_events": events,
        "simulation_only": True,
        "physical_commands_sent": 0,
        "navigation_authorized": False,
        "level_cm": level,
        "heading_error_deg": heading_error,
        "stochastic_motion": stochastic,
        "seed": seed,
        "synthetic_uncertainty_cm": uncertainty,
        "initial_truth": initial_truth,
        "goals": goals,
        "requested_goals": requested_goals,
        "goal_changes": goal_changes,
        "central_configuration": central,
        "dynamic_goals": dynamic,
        "objects": objects,
        "controller_result": status,
        "reason": reason,
        "result": "PASS" if experimental_pass else "FAIL",
        "estimated_goals_reached": sum(reached.values()),
        "true_goals_reached": actual_goals_reached,
        "true_goal_errors_cm": true_errors,
        "estimated_goal_errors_cm": estimated_errors,
        "distance_travelled_cm": distances,
        "replanning_cycles": replans,
        "authorized_impulses": authorized,
        "confirmed_stops": confirmed,
        "margin_violations": violations,
        "minimum_robot_separation_cm": minimum_separation,
        "required_separation_cm": required_separation,
        "final_supervisor_state": supervisor.state.value,
        "final_truth": {
            rid: asdict(pose)
            for rid, pose in truth.items()
        },
        "history": history,
    }


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--level",
        type=float,
        choices=[0, 1, 2, 3, 5, 9],
        default=0,
    )

    parser.add_argument(
        "--seed", type=int, default=59
    )

    parser.add_argument(
        "--heading-error", type=float, default=0
    )

    parser.add_argument(
        "--stochastic", action="store_true"
    )

    args = parser.parse_args()

    result = run(
        args.level,
        args.seed,
        args.heading_error,
        args.stochastic,
    )

    stamp = datetime.now().strftime(
        "%Y%m%d_%H%M%S_%f"
    )

    output = (
        ROOT / "evidencias/seguranca/metricas"
        / f"V421_EXP60C_INTEGRATED_{stamp}.json"
    )

    with output.open("x") as stream:
        json.dump(
            result,
            stream,
            indent=2,
            allow_nan=False,
        )

    summary = {
        key: value
        for key, value in result.items()
        if key not in ("history", "execution_events")
    }

    print(json.dumps(summary, indent=2))
    print("REPORT:", output)
    print("PHYSICAL COMMANDS SENT: 0")
    print("FINAL RESULT:", result["result"])

    return 0 if result["result"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())

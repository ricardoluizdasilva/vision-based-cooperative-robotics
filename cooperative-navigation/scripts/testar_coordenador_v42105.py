"""Integrated cooperative coordinator simulation."""

import argparse
import copy
import json
from pathlib import Path

from src.navigation.approach_planner_v42105 import (
    evaluate_forward,
)
from src.navigation.clearance_model_v42105 import (
    ClearanceModel,
)
from src.navigation.cooperative_coordinator_v42105 import (
    CooperativeCoordinator,
)
from src.navigation.experimental_motion_model import (
    ExperimentalMotionModel,
)
from src.navigation.geometry_safety_v42105 import (
    Footprint,
)

ROOT = Path(__file__).resolve().parents[1]

FOLDER = (
    ROOT / "evidencias/validacao/aproximacao_v42105"
)


def load(path):
    return json.loads(path.read_text())


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--fault",
        choices=(
            "none",
            "localization",
            "session",
            "communication",
            "execution",
            "unexpected_motion",
        ),
        default="none",
    )

    args = parser.parse_args()

    config = load(
        ROOT / "config/robots/physical_geometry_v42105.json"
    )

    corridor = load(
        FOLDER / "NEW_LAYOUT_CORRIDOR_VALIDATION.json"
    )

    validation = load(
        FOLDER / "NEW_LAYOUT_INDEPENDENT_P4_VALIDATION.json"
    )

    footprints = {
        rid: Footprint(
            robot["front_cm"],
            robot["rear_cm"],
            robot["left_cm"],
            robot["right_cm"],
        )
        for rid, robot in config["robots"].items()
    }

    targets = {
        target["name"]: target
        for target in config["targets"].values()
    }

    models = {}

    for rid in ("0", "1"):

        robot = corridor["robots"][rid]
        calibration = robot["clearance_model"]

        models[rid] = ClearanceModel(
            slope=calibration["slope"],
            intercept=calibration["intercept"],
            minimum_y_cm=robot["P2"]["estimated"][1],
            maximum_y_cm=robot["P3"]["estimated"][1],
            validation_error_cm=validation["robots"][rid][
                "clearance_error_cm"
            ],
        )

    motion = {
        "0": ExperimentalMotionModel(
            str(ROOT / "config/robots/motion_model_thymio_v409.json")
        ),
        "1": ExperimentalMotionModel(
            str(ROOT / "config/robots/motion_model_keyestudio_v407.json")
        ),
    }

    state = {
        "session": "SIMULATED_V42105",
        "frame_id": 0,
        "sensor_timestamp_ns": 0,
        "localization_valid": True,
        "navigation_authorized": False,
        "robots": {
            "0": {
                "x_cm": 25.0,
                "y_cm": 30.0,
                "robot_heading_deg": 90.0,
                "marker_size_max_error_percent": 1.0,
            },
            "1": {
                "x_cm": 70.0,
                "y_cm": 30.0,
                "robot_heading_deg": 90.0,
                "marker_size_max_error_percent": 1.0,
            },
        },
    }

    simulated_attempts = 0

    def observe():

        state["frame_id"] += 1
        state["sensor_timestamp_ns"] += 150_000_000

        return copy.deepcopy(state)

    def check_health():

        if (
            args.fault == "communication"
            and simulated_attempts >= 3
        ):
            raise RuntimeError("INJECTED_COMMUNICATION_FAULT")

    def decide(rid, observation):

        return evaluate_forward(
            robot_id=rid,
            poses=observation["robots"],
            motion_model=motion[rid],
            footprints=footprints,
            targets=targets,
            clearance_model=models[rid],
        )

    def execute(rid, before, decision):

        nonlocal simulated_attempts

        simulated_attempts += 1

        state["robots"][rid].update(
            decision["predicted_pose"]
        )

        if simulated_attempts == 3:

            if args.fault == "localization":

                state["localization_valid"] = False

            elif args.fault == "session":

                state["session"] = "UNEXPECTED_SESSION"

            elif args.fault == "execution":

                return {
                    "simulated": True,
                    "completed": False,
                }

            elif args.fault == "unexpected_motion":

                other = "1" if rid == "0" else "0"

                state["robots"][other]["x_cm"] += 1.0

        return {
            "simulated": True,
            "completed": True,
        }

    coordinator = CooperativeCoordinator(
        decide=decide,
        observe=observe,
        execute=execute,
        check_health=check_health,
        footprints=footprints,
        targets=targets,
    )

    error = None
    result = None

    try:

        result = coordinator.run()

    except Exception as exc:  # noqa: BLE001

        error = str(exc)

    if args.fault == "none":

        passed = (
            error is None
            and coordinator.state == "CONSERVATIVE_STOP"
            and all(
                count > 0
                for count in coordinator.completed_counts.values()
            )
        )

    else:

        passed = (
            coordinator.state == "FAULT"
            and simulated_attempts == 3
            and sum(
                coordinator.completed_counts.values()
            ) == 2
        )

    report = {
        "version": "V421.0.5-experimental",
        "experiment": "COORDINATOR_INTEGRATION_SIMULATION",
        "fault_injection": args.fault,
        "coordinator_state": coordinator.state,
        "simulated_attempts": simulated_attempts,
        "completed_actions": coordinator.completed_counts,
        "error": error,
        "result": result,
        "actions": coordinator.actions,
        "test_pass": passed,
        "physical_commands_sent": 0,
        "navigation_authorized": False,
    }

    output = (
        FOLDER
        / f"COORDINATOR_INTEGRATION_{args.fault}.json"
    )

    output.write_text(
        json.dumps(
            report,
            indent=2,
            allow_nan=False,
        ) + "\n"
    )

    print("\n========== INTEGRATION SUMMARY ==========")
    print("FAULT INJECTION:", args.fault)
    print("COORDINATOR STATE:", coordinator.state)
    print("SIMULATED ATTEMPTS:", simulated_attempts)
    print("COMPLETED:", coordinator.completed_counts)
    print("ERROR:", error)

    if result is not None:
        print("ROBOT STATES:", result["robot_states"])

    print("TEST:", "PASS" if passed else "FAIL")
    print("REPORT:", output)
    print("PHYSICAL COMMANDS SENT: 0")
    print("NAVIGATION AUTHORIZED: False")

    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())

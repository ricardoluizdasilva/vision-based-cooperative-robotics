"""V420 - Integrated autonomous mission runner.

Model execution only.
Physical transport remains disabled.
"""

import argparse
import json

from collections import Counter
from datetime import datetime
from pathlib import Path
from dataclasses import asdict

from src.navigation.autonomous_mission_v420 import (
    AutonomousMission,
)

from src.navigation.incremental_controller import Pose

from src.navigation.experimental_motion_model import (
    ExperimentalMotionModel,
)


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--mission",
        type=Path,
        required=True,
    )

    args = parser.parse_args()

    mission = json.loads(
        args.mission.read_text()
    )

    model = ExperimentalMotionModel(
        "config/robots/"
        "motion_model_keyestudio_v407.json"
    )

    manager = AutonomousMission(mission, model)

    pose = Pose(**mission["poses"]["1"])

    thymio = mission["poses"]["0"]

    thymio_position = (
        thymio["x_cm"],
        thymio["y_cm"],
    )

    steps = []
    actions = Counter()

    print("=" * 65)
    print("V420 AUTONOMOUS MISSION")
    print("MODE: MODEL EXECUTION ONLY")
    print("TARGET:", manager.target)
    print("INITIAL POSE:", pose)
    print("=" * 65)

    for index in range(150):

        decision = manager.next_step(
            pose,
            thymio_position,
        )

        steps.append(decision)

        print(
            f"{index + 1:03d} | "
            f"{decision['status']:28s} | "
            f"{decision['action']:12s} | "
            f"DISTANCE: {decision['distance_cm']:.3f} cm"
        )

        if manager.completed:
            break

        actions[decision["action"]] += 1

        pose = Pose(
            **decision["predicted_pose"]
        )

    if not manager.completed:
        raise RuntimeError("MISSION_INCOMPLETE")

    report = {
        "version": "V420.2",
        "source_mission": str(args.mission),
        "mode": "MODEL_EXECUTION_ONLY",
        "initial_pose": mission["poses"]["1"],
        "final_pose": asdict(pose),
        "target_cm": manager.target,
        "goal_cm": manager.goal,
        "actions": dict(actions),
        "total_impulses": sum(actions.values()),
        "steps": steps,
        "final_goal_error_cm": (
            steps[-1]["distance_cm"]
        ),
        "final_heading_error_deg": (
            steps[-1]["heading_error_deg"]
        ),
        "manual_action_confirmations": 0,
        "physical_commands_sent": 0,
        "navigation_authorized": False,
        "result": "PASS",
    }

    output = Path(
        "evidencias/missoes/"
        "V4202_AUTONOMOUS_"
        + datetime.now().strftime(
            "%Y%m%d_%H%M%S_%f"
        )
        + ".json"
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

    print("=" * 65)
    print("RESULT: PASS")
    print("TOTAL IMPULSES:", sum(actions.values()))
    print("ACTIONS:", dict(actions))
    print("FINAL POSE:", pose)
    print(
        "FINAL GOAL ERROR CM:",
        report["final_goal_error_cm"],
    )
    print(
        "FINAL HEADING ERROR DEG:",
        report["final_heading_error_deg"],
    )
    print("MANUAL ACTION CONFIRMATIONS: 0")
    print("PHYSICAL COMMANDS SENT: 0")
    print("REPORT:", output)


if __name__ == "__main__":
    main()

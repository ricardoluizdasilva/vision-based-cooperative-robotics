"""V420.4.4.4 - Distributed autonomous model mission.

Real planner and remote KRCP server.
Model execution only.
No physical actuator access.
"""

import argparse
import json
import math
import statistics
import time
from dataclasses import asdict
from datetime import datetime
from pathlib import Path

from src.execution.autonomous_mission_client import (
    AutonomousMissionClient,
)
from src.execution.autonomous_mission_heartbeat import (
    AutonomousMissionHeartbeat,
)
from src.execution.autonomous_mission_session import (
    AutonomousMissionSession,
)
from src.execution.autonomous_model_runner import (
    AutonomousModelRunner,
)
from src.navigation.autonomous_mission_v420 import (
    AutonomousMission,
)
from src.navigation.experimental_motion_model import (
    ExperimentalMotionModel,
)
from src.navigation.incremental_controller import Pose


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--mission",
        type=Path,
        required=True,
    )

    parser.add_argument(
        "--mission-id",
        required=True,
    )

    parser.add_argument(
        "--port",
        type=int,
        default=18768,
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

    initial_pose = Pose(
        **mission["poses"]["1"]
    )

    thymio = mission["poses"]["0"]

    thymio_position = (
        thymio["x_cm"],
        thymio["y_cm"],
    )

    client = AutonomousMissionClient(
        port=args.port,
        timeout_s=0.2,
    )

    heartbeat = AutonomousMissionHeartbeat(
        client,
        interval_s=0.2,
    )

    session = AutonomousMissionSession(
        client,
        heartbeat,
    )

    runner = AutonomousModelRunner(
        session,
        maximum_actions=100,
    )

    result = "FAIL"
    failure = None
    goal_error = None

    print("=" * 70)
    print("V420.4.4.4 DISTRIBUTED MODEL MISSION")
    print("MODE: SIMULATION ONLY")
    print("MISSION ID:", args.mission_id)
    print("TARGET:", manager.target)
    print("INITIAL POSE:", initial_pose)
    print("MAXIMUM SIMULATED ACTIONS: 100")
    print("=" * 70)

    start = time.monotonic()

    try:

        runner.run(
            manager,
            initial_pose,
            thymio_position,
            mission_id=args.mission_id,
        )

        goal_error = math.dist(
            (
                runner.final_pose.x_cm,
                runner.final_pose.y_cm,
            ),
            manager.goal,
        )

        if not runner.completed:
            raise RuntimeError("MODEL_MISSION_INCOMPLETE")

        if goal_error > manager.goal_tolerance:
            raise RuntimeError("GOAL_TOLERANCE_EXCEEDED")

        result = "PASS"

    except Exception as exc:  # noqa: BLE001

        failure = str(exc)
        print("ERROR:", failure)

    finally:

        elapsed = time.monotonic() - start

        session.close()

        state = runner.status()

        requests = state["session"]["client"]["requests"]

        rtts = [
            request["rtt_ms"]
            for request in requests
        ]

        metrics = {
            "total_requests": len(requests),
            "minimum_rtt_ms": min(rtts) if rtts else None,
            "mean_rtt_ms": (
                statistics.mean(rtts)
                if rtts else None
            ),
            "median_rtt_ms": (
                statistics.median(rtts)
                if rtts else None
            ),
            "maximum_rtt_ms": max(rtts) if rtts else None,
            "duration_s": elapsed,
        }

        report = {
            "version": "V420.4.4.4",
            "mode": "DISTRIBUTED_MODEL_SIMULATION_ONLY",
            "source_mission": str(args.mission),
            "mission_id": args.mission_id,
            "initial_pose": asdict(initial_pose),
            "final_pose": (
                asdict(runner.final_pose)
                if runner.final_pose is not None
                else None
            ),
            "target_cm": manager.target,
            "goal_cm": manager.goal,
            "final_goal_error_cm": goal_error,
            "metrics": metrics,
            "runner": state,
            "failure": failure,
            "result": result,
            "physical_commands_sent": 0,
            "physical_motion_enabled": False,
            "navigation_authorized": False,
        }

        output = Path(
            "evidencias/missoes/"
            "V420444_DISTRIBUTED_MODEL_"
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

        for step in runner.steps:

            decision = step["decision"]

            print(
                f"{step['index']:03d} | "
                f"{step['action']:12s} | "
                f"DISTANCE: "
                f"{decision['distance_cm']:.3f} cm"
            )

        print("=" * 70)
        print("DISTRIBUTED MODEL MISSION:", result)
        print("TOTAL ACTIONS:", len(runner.steps))
        print("FINAL POSE:", runner.final_pose)
        print("FINAL GOAL ERROR CM:", goal_error)
        print("SESSION STATE:", session.state)
        print("PHYSICAL COMMANDS SENT: 0")

        print(json.dumps(metrics, indent=2))

        print("REPORT:", output)

    return 0 if result == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())

"""EXP57C - Live visual decision and KRCP simulation."""

import argparse
import json
from datetime import datetime
from pathlib import Path

from src.execution.autonomous_live_runner import AutonomousLiveRunner
from src.execution.autonomous_mission_client import AutonomousMissionClient
from src.execution.autonomous_mission_heartbeat import (
    AutonomousMissionHeartbeat,
)
from src.execution.autonomous_mission_session import AutonomousMissionSession
from src.navigation.autonomous_feedback_v420 import AutonomousFeedback
from src.navigation.autonomous_mission_v420 import AutonomousMission
from src.navigation.characterization import VisualCharacterizer
from src.navigation.experimental_motion_model import ExperimentalMotionModel
from src.navigation.keyestudio_feedback import KeyestudioVisualFeedback
from src.safety.validators import SafetyValidator


def load(path):
    return json.loads(Path(path).read_text())


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument("--mission", required=True)
    parser.add_argument("--mission-id", required=True)
    parser.add_argument("--port", type=int, default=18768)

    args = parser.parse_args()

    mission = load(args.mission)

    assert mission["result"] == "PASS"
    assert mission["multi_object_scene"] is True

    assert {
        obstacle["name"]
        for obstacle in mission["obstacles"]
    } == {"Thymio", "cup", "bottle"}

    planner = load("config/planning/planner_v406.json")
    safety = load("config/safety/safety_v407.json")

    validator = SafetyValidator(safety, planner)

    model = ExperimentalMotionModel(
        "config/robots/motion_model_keyestudio_v407.json"
    )

    manager = AutonomousMission(mission, model)

    visual = KeyestudioVisualFeedback(
        VisualCharacterizer(
            "runtime/robot_poses.json",
            validator,
        )
    )

    feedback = AutonomousFeedback(manager, visual)

    client = AutonomousMissionClient(
        host="127.0.0.1",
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

    runner = AutonomousLiveRunner(
        session,
        feedback,
    )

    print("MODE: LIVE PERCEPTION + SIMULATION ONLY")

    report = runner.run(
        mission_id=args.mission_id
    )

    report["source_mission"] = args.mission

    report["session_after_cleanup"] = session.status()

    assert report["physical_commands_sent"] == 0
    assert report["goal_completion_claimed"] is False
    assert session.completed is False
    assert not client.connected

    output = Path(
        "evidencias/missoes/"
        "V42045A_EXP57C_"
        + datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        + ".json"
    )

    output.write_text(
        json.dumps(
            report,
            indent=2,
            allow_nan=False,
        ) + "\n"
    )

    print(json.dumps(report, indent=2))

    print("LIVE DISTRIBUTED ACTION: PASS")
    print("SIMULATED VERIFICATION: PASS")
    print("PHYSICAL COMMANDS SENT: 0")
    print("EXP57C CLIENT: PASS")
    print("REPORT:", output)


if __name__ == "__main__":
    main()

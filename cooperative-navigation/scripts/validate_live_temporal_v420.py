"""EXP58C - Distributed live temporal simulation."""

import argparse
import json
from datetime import datetime
from pathlib import Path

from src.execution.autonomous_mission_client import (
    AutonomousMissionClient,
)
from src.execution.autonomous_mission_heartbeat import (
    AutonomousMissionHeartbeat,
)
from src.execution.live_temporal_codec import (
    LiveTemporalCodec,
)
from src.execution.live_temporal_runner import (
    LiveTemporalRunner,
)
from src.execution.live_temporal_session import (
    LiveTemporalSession,
)
from src.navigation.autonomous_feedback_v420 import (
    AutonomousFeedback,
)
from src.navigation.autonomous_mission_v420 import (
    AutonomousMission,
)
from src.navigation.characterization import (
    VisualCharacterizer,
)
from src.navigation.experimental_motion_model import (
    ExperimentalMotionModel,
)
from src.navigation.keyestudio_feedback import (
    KeyestudioVisualFeedback,
)
from src.safety.validators import SafetyValidator


def load(path):
    return json.loads(Path(path).read_text())


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument("--mission", required=True)
    parser.add_argument("--mission-id", required=True)
    parser.add_argument("--port", type=int, default=18769)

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

    client.codec = LiveTemporalCodec()

    heartbeat = AutonomousMissionHeartbeat(
        client,
        interval_s=0.2,
    )

    session = LiveTemporalSession(
        client,
        heartbeat,
    )

    runner = LiveTemporalRunner(
        session,
        feedback,
    )

    report = {
        "version": "V420.4.5b",
        "experiment": "EXP58C_LIVE_TEMPORAL",
        "mission_id": args.mission_id,
        "mode": "SIMULATION_ONLY",
        "physical_commands_sent": 0,
        "physical_motion_enabled": False,
        "navigation_authorized": False,
        "mechanical_stop_verified": False,
        "goal_completion_claimed": False,
        "result": "FAIL",
    }

    print("=" * 65)
    print("V420.4.5b - LIVE TEMPORAL VALIDATION")
    print("MISSION ID:", args.mission_id)
    print("SERVER PORT:", args.port)
    print("CHALLENGE TTL: 500 ms")
    print("PHYSICAL MOTION: DISABLED")
    print("=" * 65)

    try:

        result = runner.run(
            mission_id=args.mission_id
        )

        assert result["physical_commands_sent"] == 0
        assert result["physical_motion_enabled"] is False
        assert result["navigation_authorized"] is False
        assert result["goal_completion_claimed"] is False

        assert result["post_challenge_observation"] is True
        assert result["simulated_action_verified"] is True

        assert result["challenge_to_action_ack_ms"] < 500

        assert session.completed is False
        assert session.completed_actions == 1
        assert not client.connected

        report.update(result)

    # Experimental boundary: preserve unexpected failure evidence.
    except Exception as error:  # noqa: BLE001

        report["result"] = "FAIL"
        report["error_type"] = type(error).__name__
        report["error"] = str(error)

        print("EXPERIMENT FAILED:", error)

    finally:

        report["source_mission"] = args.mission
        report["session_after_cleanup"] = session.status()
        report["runner_failed"] = runner.failed

        output = Path(
            "evidencias/missoes/"
            "V42045B_EXP58C_LIVE_TEMPORAL_"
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

        print(json.dumps(report, indent=2))

        print("=" * 65)
        print("RESULT:", report["result"])
        print("PHYSICAL COMMANDS SENT: 0")
        print("REPORT:", output)

    return 0 if report["result"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())

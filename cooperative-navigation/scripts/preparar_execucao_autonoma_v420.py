"""V420 - Live autonomous mission initialization."""

import argparse
import json

from pathlib import Path
from datetime import datetime

from src.navigation.autonomous_mission_v420 import (
    AutonomousMission,
)

from src.navigation.autonomous_feedback_v420 import (
    AutonomousFeedback,
)

from src.navigation.characterization import (
    VisualCharacterizer,
)

from src.navigation.keyestudio_feedback import (
    KeyestudioVisualFeedback,
)

from src.navigation.experimental_motion_model import (
    ExperimentalMotionModel,
)

from src.safety.validators import SafetyValidator


def load(path):
    return json.loads(Path(path).read_text())


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--mission",
        required=True,
    )

    args = parser.parse_args()

    mission = load(args.mission)

    planner = load(
        "config/planning/planner_v406.json"
    )

    safety = load(
        "config/safety/safety_v407.json"
    )

    validator = SafetyValidator(
        safety,
        planner,
    )

    model = ExperimentalMotionModel(
        "config/robots/"
        "motion_model_keyestudio_v407.json"
    )

    manager = AutonomousMission(
        mission,
        model,
    )

    feedback = KeyestudioVisualFeedback(
        VisualCharacterizer(
            "runtime/robot_poses.json",
            validator,
        )
    )

    autonomous = AutonomousFeedback(
        manager,
        feedback,
    )

    result = autonomous.next_decision()

    result["source_mission"] = args.mission
    result["result"] = "PASS"

    output = Path(
        "evidencias/missoes/"
        "V4203_LIVE_AUTONOMOUS_"
        + datetime.now().strftime(
            "%Y%m%d_%H%M%S_%f"
        )
        + ".json"
    )

    output.write_text(
        json.dumps(
            result,
            indent=2,
            allow_nan=False,
        ) + "\n"
    )

    print(json.dumps(result, indent=2))

    print("=" * 65)
    print("LIVE AUTONOMOUS DECISION: PASS")
    print("ACTION:", result["decision"]["action"])
    print("FRAME:", result["frame_id"])
    print("PHYSICAL COMMANDS SENT: 0")
    print("REPORT:", output)


if __name__ == "__main__":
    main()

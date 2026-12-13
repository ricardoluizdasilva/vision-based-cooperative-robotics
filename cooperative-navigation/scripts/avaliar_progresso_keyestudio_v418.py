"""V418.10.3 - Evaluate supervised navigation progress."""

import argparse
import json

from pathlib import Path
from datetime import datetime

from src.navigation.keyestudio_progress import (
    evaluate_progress,
)


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--plan", type=Path, required=True
    )

    parser.add_argument(
        "--trial", type=Path, required=True
    )

    args = parser.parse_args()

    plan = json.loads(args.plan.read_text())
    trial = json.loads(args.trial.read_text())

    if not (
        plan["result"] == "PASS"
        and plan["navigation_authorized"] is False
    ):
        raise RuntimeError("INVALID_MISSION_PLAN")

    result = evaluate_progress(
        trial,
        tuple(plan["plan"]["goal_cm"]),
        tuple(plan["target"]["position_cm"]),
    )

    result["source_plan"] = str(args.plan)
    result["source_trial"] = str(args.trial)
    result["result"] = "PASS_EVALUATION"

    output = Path(
        "evidencias/seguranca/metricas"
    ) / (
        "V418103_NAVIGATION_PROGRESS_"
        + datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        + ".json"
    )

    output.parent.mkdir(
        parents=True, exist_ok=True
    )

    output.write_text(
        json.dumps(
            result,
            indent=2,
            allow_nan=False,
        ) + "\n"
    )

    print(json.dumps(result, indent=2))
    print("REPORT:", output)
    print("PHYSICAL COMMANDS SENT: 0")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())

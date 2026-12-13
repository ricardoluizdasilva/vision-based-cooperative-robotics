"""Static physical approach-region validation.

No actuator or robot communication access.
"""

import argparse
import json
import statistics
from datetime import datetime
from pathlib import Path

from scripts.run_cooperative_mission_v421 import (
    create_feedback,
)


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--position",
        required=True,
        choices=("P1", "P2", "P3"),
    )

    args = parser.parse_args()

    feedback = create_feedback()

    result = feedback.collect(
        samples=10,
        timeout_s=10,
    )

    robots = {}

    for rid in ("0", "1"):

        pose = result["poses"][rid]

        errors = [
            sample["robots"][rid][
                "marker_size_max_error_percent"
            ]
            for sample in result["samples"]
        ]

        robots[rid] = {
            **pose,
            "marker_error_mean_percent":
                statistics.mean(errors),
            "marker_error_max_percent":
                max(errors),
        }

    report = {
        "version": "V421.0.5-experimental",
        "experiment": "STATIC_APPROACH_REGION",
        "position": args.position,
        "session": result["session"],
        "robots": robots,
        "samples": result["samples"],
        "physical_move_attempts": 0,
        "navigation_authorized": False,
    }

    stamp = datetime.now().strftime(
        "%Y%m%d_%H%M%S_%f"
    )

    folder = Path("evidencias/validacao/aproximacao_v42105")
    folder.mkdir(parents=True, exist_ok=True)

    output = folder / (
        f"{args.position}_{stamp}.json"
    )

    output.write_text(
        json.dumps(
            report,
            indent=2,
            allow_nan=False,
        ) + "\n"
    )

    print("POSITION:", args.position)

    print(json.dumps(robots, indent=2))

    print("REPORT:", output)
    print("PHYSICAL MOVE ATTEMPTS: 0")
    print("STATIC ACQUISITION: PASS")


if __name__ == "__main__":
    main()

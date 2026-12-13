"""Read-only integrated cooperative preflight."""

import json
from datetime import datetime
from pathlib import Path

from scripts.run_cooperative_physical_trial_v421 import (
    create_feedback,
    stationary_pair,
)
from src.navigation.clearance_model_v42105 import (
    ClearanceModel,
)
from src.navigation.geometry_safety_v42105 import (
    Footprint,
    analyze_pose,
)
from src.navigation.physical_feedback_v42105 import (
    create_feedback_v42105,
)
from src.safety.sensor_freshness import boottime_ns

ROOT = Path(__file__).resolve().parents[1]

FOLDER = (
    ROOT / "evidencias/validacao/aproximacao_v42105"
)


def load(path):
    return json.loads(path.read_text())


def main():

    config = load(
        ROOT / "config/robots/physical_geometry_v42105.json"
    )

    corridor = load(
        FOLDER / "NEW_LAYOUT_CORRIDOR_VALIDATION.json"
    )

    validation = load(
        FOLDER / "NEW_LAYOUT_INDEPENDENT_P4_VALIDATION.json"
    )

    if not validation["independent_static_validation_pass"]:
        raise RuntimeError("CLEARANCE_VALIDATION_INVALID")

    # Reuse the existing validator, not its data source.
    legacy_feedback = create_feedback()

    feedback = create_feedback_v42105(
        legacy_feedback.validator
    )

    footprints = {
        rid: Footprint(
            front=robot["front_cm"],
            rear=robot["rear_cm"],
            left=robot["left_cm"],
            right=robot["right_cm"],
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

    observations = []

    for index in range(3):

        state = stationary_pair(
            feedback,
            boottime_ns(),
        )

        observations.append(state)

        print(
            "STATIONARY PAIR:",
            index + 1,
            "| SESSION:",
            state["session"],
            "| FRAME:",
            state["frame_id"],
        )

    state = observations[-1]

    poses = state["robots"]

    results = {}

    for rid in ("0", "1"):

        robot = poses[rid]

        safety = analyze_pose(
            rid,
            poses,
            footprints,
            targets,
        )

        y_cm = robot["y_cm"]

        clearance = (
            models[rid].evaluate(y_cm)
            if models[rid].contains(y_cm)
            else None
        )

        result = {
            "pose": robot,
            "geometry": safety,
            "clearance_model": clearance,
            "heading_corridor_pass": (
                80 <= robot["robot_heading_deg"] <= 100
            ),
            "physical_motion_authorized": False,
        }

        results[rid] = result

        print("\n========== ROBOT", rid, "==========")
        print(json.dumps(result, indent=2))

    passed = all(
        result["geometry"]["experimental_geometry_pass"]
        and result["heading_corridor_pass"]
        and result["clearance_model"] is not None
        for result in results.values()
    )

    report = {
        "version": "V421.0.5-experimental",
        "experiment": "INTEGRATED_READ_ONLY_PREFLIGHT",
        "source": str(feedback.state_path),
        "session": state["session"],
        "frame_id": state["frame_id"],
        "stationary_pairs": 3,
        "observations": observations,
        "robots": results,
        "experimental_preflight_pass": passed,
        "full_trajectory_validated": False,
        "uncertainty_bound_certified": False,
        "physical_motion_authorized": False,
        "navigation_authorized": False,
        "physical_commands_sent": 0,
    }

    stamp = datetime.now().strftime(
        "%Y%m%d_%H%M%S_%f"
    )

    output = (
        FOLDER / f"INTEGRATED_PREFLIGHT_{stamp}.json"
    )

    output.write_text(
        json.dumps(
            report,
            indent=2,
            allow_nan=False,
        ) + "\n"
    )

    print("\n========== PREFLIGHT SUMMARY ==========")
    print("VISUAL FEEDBACK: PASS")
    print("VISUAL STATIONARY PAIRS: 3/3")
    print(
        "EXPERIMENTAL PREFLIGHT:",
        "PASS" if passed else "FAIL",
    )
    print("PHYSICAL COMMANDS SENT: 0")
    print("NAVIGATION AUTHORIZED: False")
    print("REPORT:", output)
    print("STEP 353.5: COMPLETE")


if __name__ == "__main__":
    main()

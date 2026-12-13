"""V417.5.5 - Live visual navigation preparation.

Real camera observations.
Virtual destination.
Motion proposals only.
No physical actuation or network communication.
"""

import argparse
import json
import math

from pathlib import Path
from datetime import datetime

from src.navigation.characterization import (
    VisualCharacterizer,
)

from src.navigation.experimental_motion_model import (
    ExperimentalMotionModel,
)

from src.navigation.incremental_controller import Waypoint

from src.navigation.keyestudio_feedback import (
    KeyestudioVisualFeedback,
)

from src.navigation.keyestudio_step import (
    KeyestudioNavigationStep,
)

from src.navigation.keyestudio_closed_loop import (
    KeyestudioClosedLoop,
)

from src.planning.astar import (
    OccupancyGrid,
    astar,
    simplify_path,
)

from src.safety.validators import SafetyValidator
from src.navigation.keyestudio_mission import KeyestudioMission


ROOT = Path(__file__).resolve().parents[1]


def load(path):
    return json.loads(Path(path).read_text())


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument("--goal-x", type=float)
    parser.add_argument("--goal-y", type=float)

    args = parser.parse_args()

    if (args.goal_x is None) != (args.goal_y is None):
        parser.error("Provide both goal coordinates")

    planner = load(
        ROOT / "config/planning/planner_v406.json"
    )

    safety = load(
        ROOT / "config/safety/safety_v407.json"
    )

    validator = SafetyValidator(safety, planner)

    characterizer = VisualCharacterizer(
        ROOT / "runtime/robot_poses.json",
        validator,
    )

    feedback = KeyestudioVisualFeedback(
        characterizer
    )

    model = ExperimentalMotionModel(
        ROOT
        / "config/robots"
        / "motion_model_keyestudio_v407.json"
    )

    report = {
        "version": "V418.3",
        "experiment": "EXP46_LIVE_NAVIGATION_PROPOSAL",
        "real_perception": True,
        "virtual_destination": True,
        "physical_commands_sent": 0,
        "navigation_authorized": False,
        "result": "FAIL",
    }

    try:

        initial = feedback.observe()

        pose = initial["pose"]
        state = initial["perception"]

        thymio = state["robots"]["0"]

        start = (pose.x_cm, pose.y_cm)

        thymio_position = (
            float(thymio["x_cm"]),
            float(thymio["y_cm"]),
        )

        if not all(map(math.isfinite, thymio_position)):
            raise RuntimeError("INVALID_THYMIO_POSITION")

        grid = OccupancyGrid(
            width=100.0,
            length=130.0,
            cell_size=5.0,
            robot_radius=validator.radii["1"],
            obstacles=[{
                "name": "Thymio",
                "center_cm": thymio_position,
                "radius_cm": validator.radii["0"],
            }],
        )

        if not grid.point_free(start):
            raise RuntimeError("UNSAFE_START_IN_MODEL")

        if args.goal_x is not None:

            goal = (
                args.goal_x,
                args.goal_y,
            )

            if not all(map(math.isfinite, goal)):
                raise RuntimeError("INVALID_GOAL")

        else:

            candidates = []

            for x in range(20, 81, 5):
                for y in range(20, 111, 5):

                    candidate = (float(x), float(y))
                    distance = math.dist(start, candidate)

                    if (
                        10 <= distance <= 25
                        and grid.point_free(candidate)
                        and grid.segment_free(start, candidate)
                    ):
                        candidates.append((
                            abs(distance - 15),
                            candidate,
                        ))

            if not candidates:
                raise RuntimeError("NO_VIRTUAL_DESTINATION")

            goal = min(candidates)[1]

        plan = astar(grid, start, goal)

        if plan is None:
            raise RuntimeError("NO_FEASIBLE_PATH")

        path = simplify_path(
            grid, plan["path_cm"]
        )

        if len(path) < 2:
            raise RuntimeError("NO_NAVIGATION_SEGMENT")

        waypoint = Waypoint(*path[1])

        navigator = KeyestudioNavigationStep(
            model,
            grid,
        )

        closed_loop = KeyestudioClosedLoop(
            feedback,
            navigator,
        )

        mission_config = load(
            ROOT / "config/navigation/keyestudio_v418.json"
        )

        mission = KeyestudioMission(
            mission_config,
            closed_loop,
        )

        mission_step = mission.prepare_step(
            waypoint
        )

        result = mission_step["navigation_step"]

        report["mission_step"] = mission_step

        print("MISSION STATUS:", mission_step["status"])
        print("SENSOR AGE MS:", mission_step["sensor_age_ms"])

        observed = closed_loop.last_observation

        current_thymio = (
            observed["perception"]["robots"]["0"]
        )

        current_thymio_position = (
            float(current_thymio["x_cm"]),
            float(current_thymio["y_cm"]),
        )

        if math.dist(
            thymio_position,
            current_thymio_position,
        ) > 0.5:
            raise RuntimeError("OBSTACLE_POSITION_CHANGED")

        proposal = result["proposal"]

        if proposal["proposal_valid"] is not True:
            raise RuntimeError(proposal["reason"])

        report.update({
            "initial_position_cm": start,
            "stationary_thymio_cm": thymio_position,
            "goal_cm": goal,
            "planned_path_cm": path,
            "initial_frame": initial["frame_id"],
            "navigation_step": result,
            "result": "PASS",
        })

        print("LIVE POSITION:", start)
        print("THYMIO POSITION:", thymio_position)
        print("VIRTUAL GOAL:", goal)
        print("PLANNED PATH:", path)
        print("INITIAL FRAME:", initial["frame_id"])
        print("OBSERVED FRAME:", result["source_frame"])

        print("MOTION PROPOSAL:")
        print(json.dumps(proposal, indent=2))

    except Exception as error:

        report["error"] = str(error)

        print("ERROR:", error)

    output = (
        ROOT / "evidencias/seguranca/metricas"
        / (
            "V4183_EXP47_MISSION_PREPARATION_"
            + datetime.now().strftime(
                "%Y%m%d_%H%M%S_%f"
            )
            + ".json"
        )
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
    print("RESULT:", report["result"])
    print("PHYSICAL COMMANDS SENT: 0")
    print("NAVIGATION AUTHORIZED: FALSE")
    print("REPORT:", output)

    return 0 if report["result"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())

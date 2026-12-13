"""V418.7 - Live object mission preparation.

Current robot observations and EXP49 object plan.
Motion proposals only.
No physical actuation.
"""

import json
import math

from pathlib import Path
from datetime import datetime

from src.navigation.characterization import VisualCharacterizer
from src.navigation.experimental_motion_model import ExperimentalMotionModel
from src.navigation.incremental_controller import Waypoint
from src.navigation.keyestudio_feedback import KeyestudioVisualFeedback
from src.navigation.keyestudio_step import KeyestudioNavigationStep
from src.navigation.keyestudio_closed_loop import KeyestudioClosedLoop
from src.navigation.keyestudio_mission import KeyestudioMission

from src.planning.astar import (
    OccupancyGrid,
    astar,
    simplify_path,
)

from src.safety.validators import SafetyValidator

from src.planning.object_approach import (
    plan_object_approach,
)


ROOT = Path(__file__).resolve().parents[1]

PLAN = (
    ROOT / "evidencias/planeamento/metricas"
    / "V4185_EXP49_OBJECT_APPROACH_20261207_225738_257385.json"
)


def load(path):
    return json.loads(Path(path).read_text())


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def main():

    report = {
        "version": "V418.11.1",
        "experiment": "EXP50_LIVE_OBJECT_MISSION",
        "source_plan": str(PLAN),
        "physical_commands_sent": 0,
        "navigation_authorized": False,
        "result": "FAIL",
    }

    try:

        plan = load(PLAN)

        require(
            plan["result"] == "PASS"
            and plan["navigation_authorized"] is False,
            "INVALID_OBJECT_PLAN",
        )

        config = load(
            ROOT / "config/navigation/keyestudio_v418.json"
        )

        planner = load(
            ROOT / "config/planning/planner_v406.json"
        )

        safety = load(
            ROOT / "config/safety/safety_v407.json"
        )

        validator = SafetyValidator(safety, planner)

        feedback = KeyestudioVisualFeedback(
            VisualCharacterizer(
                ROOT / "runtime/robot_poses.json",
                validator,
            )
        )

        initial = feedback.observe()

        pose = initial["pose"]
        start = (pose.x_cm, pose.y_cm)

        thymio = initial["perception"]["robots"]["0"]

        thymio_position = (
            float(thymio["x_cm"]),
            float(thymio["y_cm"]),
        )

        require(
            all(map(math.isfinite, (*start, *thymio_position))),
            "INVALID_CURRENT_POSITION",
        )

        report["previous_plan_start_cm"] = plan["start_cm"]

        report["previous_thymio_position_cm"] = (
            plan["stationary_thymio_cm"]
        )

        report["current_thymio_position_cm"] = (
            thymio_position
        )

        report["keyestudio_position_change_cm"] = (
            math.dist(start, plan["start_cm"])
        )

        report["thymio_position_change_cm"] = (
            math.dist(
                thymio_position,
                plan["stationary_thymio_cm"],
            )
        )

        target = plan["target"]
        goal = tuple(plan["plan"]["goal_cm"])

        obstacles = [
            {
                **obstacle,
                "center_cm": (
                    thymio_position
                    if obstacle["name"] == "Thymio"
                    else obstacle["center_cm"]
                ),
            }
            for obstacle in plan["obstacles"]
        ]

        grid = OccupancyGrid(
            width=100.0,
            length=130.0,
            cell_size=5.0,
            robot_radius=validator.radii["1"],
            obstacles=obstacles,
        )

        target_radius = 5.75 + 3.0

        updated_plan = plan_object_approach(
            grid=grid,
            start=start,
            target_position=target["position_cm"],
            target_radius=target_radius,
            approach_margin_cm=5.0,
        )

        goal = tuple(updated_plan["goal_cm"])

        path = updated_plan["path_cm"]

        report["updated_approach_plan"] = updated_plan

        report["dynamic_replanning"] = True

        print("DYNAMIC REPLANNING: PASS")
        print("NEW APPROACH GOAL:", goal)
        print(
            "NEW PATH LENGTH CM:",
            updated_plan["path_length_cm"],
        )

        require(len(path) >= 2, "EMPTY_PATH")

        model = ExperimentalMotionModel(
            ROOT / "config/robots"
            / "motion_model_keyestudio_v407.json"
        )

        navigator = KeyestudioNavigationStep(
            model,
            grid,
        )

        closed_loop = KeyestudioClosedLoop(
            feedback,
            navigator,
        )

        mission = KeyestudioMission(
            config,
            closed_loop,
        )

        step = mission.prepare_step(
            Waypoint(*path[1])
        )

        observed = closed_loop.last_observation

        current_thymio = (
            observed["perception"]["robots"]["0"]
        )

        require(
            math.dist(
                thymio_position,
                (
                    current_thymio["x_cm"],
                    current_thymio["y_cm"],
                ),
            ) <= 0.5,
            "OBSTACLE_POSITION_CHANGED",
        )

        report.update({
            "target": target,
            "goal_cm": goal,
            "planned_path_cm": path,
            "initial_position_cm": start,
            "mission_step": step,
            "result": "PASS",
        })

        print("TARGET:", target["physical_identity"])
        print("TARGET POSITION:", target["position_cm"])
        print("LIVE POSITION:", start)
        print("APPROACH GOAL:", goal)
        print("PATH:", path)
        print("MISSION STATUS:", step["status"])
        print("SENSOR AGE MS:", step["sensor_age_ms"])
        print("NEXT ACTION:", step["action"])

        print(json.dumps(
            step["navigation_step"]["proposal"],
            indent=2,
        ))

    except Exception as error:

        report["error"] = str(error)
        print("ERROR:", error)

    output = (
        ROOT / "evidencias/seguranca/metricas"
        / (
            "V418111_EXP52_DYNAMIC_REPLANNING_"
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

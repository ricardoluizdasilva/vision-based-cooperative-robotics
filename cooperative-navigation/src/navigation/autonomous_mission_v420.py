"""V420 - Autonomous object mission decision manager.

Decision and planning layer only.
No physical motor access.
"""

import math
from dataclasses import asdict

from src.execution.action_mapper import prepare_command
from src.navigation.incremental_controller import (
    Action,
    Waypoint,
    normalize_angle,
)
from src.navigation.keyestudio_step import (
    KeyestudioNavigationStep,
)
from src.planning.astar import (
    OccupancyGrid,
    astar,
    simplify_path,
)
from src.planning.object_approach import (
    plan_object_approach,
)


class AutonomousMission:

    def __init__(self, mission, model):

        if mission["result"] != "PASS":
            raise ValueError("INVALID_MISSION")

        if mission["historical_perception"] is not False:
            raise ValueError("HISTORICAL_PERCEPTION")

        if mission["navigation_authorized"] is not False:
            raise ValueError("UNEXPECTED_AUTHORIZATION")

        self.mission = mission
        self.model = model

        self.target = tuple(
            mission["target"]["position_cm"]
        )

        self.target_radius = mission["target_radius_cm"]

        self.goal = None

        self.goal_tolerance = 2.0
        self.heading_tolerance = 5.0

        self.completed = False
        self.failed = False
        self.decisions = 0

    def build_grid(self, thymio_position):

        arena = self.mission["arena"]

        obstacles = [
            {
                **obstacle,
                "center_cm": (
                    thymio_position
                    if obstacle["name"] == "Thymio"
                    else obstacle["center_cm"]
                ),
            }
            for obstacle in self.mission["obstacles"]
        ]

        return OccupancyGrid(
            width=arena["width_cm"],
            length=arena["length_cm"],
            cell_size=arena["cell_size_cm"],
            robot_radius=self.mission["robot_radius_cm"],
            obstacles=obstacles,
        )

    def next_step(self, pose, thymio_position):

        if self.failed or self.completed:
            raise RuntimeError("MISSION_TERMINAL")

        try:
            return self._next_step(
                pose,
                thymio_position,
            )

        except Exception:
            self.failed = True
            raise

    def _next_step(self, pose, thymio_position):

        self.decisions += 1

        if self.decisions > 150:
            raise RuntimeError("MISSION_BUDGET_EXHAUSTED")

        start = (pose.x_cm, pose.y_cm)

        if not all(
            math.isfinite(value)
            for value in (
                *start,
                pose.heading_deg,
                *thymio_position,
                *self.target,
            )
        ):
            raise RuntimeError("INVALID_PERCEPTION")

        grid = self.build_grid(thymio_position)

        if not grid.point_free(start):
            raise RuntimeError("UNSAFE_CURRENT_POSITION")

        if self.goal is None:

            approach = plan_object_approach(
                grid,
                start,
                self.target,
                self.target_radius,
                approach_margin_cm=5.0,
            )

            self.goal = tuple(approach["goal_cm"])

        distance = math.dist(start, self.goal)

        if distance <= self.goal_tolerance:

            heading = math.degrees(
                math.atan2(
                    self.target[1] - pose.y_cm,
                    self.target[0] - pose.x_cm,
                )
            ) % 360

            error = normalize_angle(
                heading - pose.heading_deg
            )

            if abs(error) <= self.heading_tolerance:

                self.completed = True

                return {
                    "status": "MISSION_COMPLETED_IN_MODEL",
                    "action": "GOAL_REACHED",
                    "distance_cm": distance,
                    "heading_error_deg": error,
                    "command": None,
                    "navigation_authorized": False,
                }

            action = (
                Action.TURN_LEFT
                if error > 0
                else Action.TURN_RIGHT
            )

            predicted = self.model.predict(
                pose,
                action,
            )

            if not grid.segment_free(
                start,
                (predicted.x_cm, predicted.y_cm),
            ):
                raise RuntimeError(
                    "UNSAFE_FINAL_ALIGNMENT"
                )

            return {
                "status": "ALIGNING_OBJECT",
                "action": action.value,
                "distance_cm": distance,
                "heading_error_deg": error,
                "command": asdict(
                    prepare_command("1", action)
                ),
                "predicted_pose": asdict(predicted),
                "navigation_authorized": False,
            }

        if grid.segment_free(start, self.goal):

            path = [start, self.goal]

        else:

            plan = astar(grid, start, self.goal)

            if plan is None:
                raise RuntimeError("NO_SAFE_PATH")

            path = simplify_path(
                grid,
                plan["path_cm"],
            )

        waypoint = next(
            (
                point for point in path[1:]
                if math.dist(start, point)
                > self.goal_tolerance
            ),
            None,
        )

        if waypoint is None:
            raise RuntimeError("NO_VALID_WAYPOINT")

        navigator = KeyestudioNavigationStep(
            self.model,
            grid,
        )

        proposal = navigator.propose(
            pose,
            Waypoint(*waypoint),
        )

        if not proposal["proposal_valid"]:
            raise RuntimeError(proposal["reason"])

        if not proposal["segment_free_in_model"]:
            raise RuntimeError("UNSAFE_SEGMENT")

        if proposal["command"] is None:
            raise RuntimeError("MISSING_COMMAND")

        return {
            "status": "NAVIGATING",
            "action": proposal["decision"]["action"].value,
            "distance_cm": distance,
            "goal_cm": self.goal,
            "path_cm": path,
            "command": proposal["command"],
            "predicted_pose": proposal["predicted_pose"],
            "navigation_authorized": False,
        }

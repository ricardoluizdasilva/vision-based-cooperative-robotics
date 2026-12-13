"""V421 reusable cooperative navigation planner.

Experimental planning only.
No physical actuator, network or camera access.
"""

import math
from dataclasses import dataclass

from src.navigation.incremental_controller import (
    Action,
    Waypoint,
    normalize_angle,
)
from src.planning.astar import (
    OccupancyGrid,
    astar,
    simplify_path,
)
from src.planning.object_approach import plan_object_approach


def xy(pose):
    return pose.x_cm, pose.y_cm


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


@dataclass
class CooperativePlanner:
    """Shared estimated-state cooperative planner."""

    objects: list
    targets: dict
    models: dict
    controllers: dict
    goals: dict
    radii: dict
    uncertainty: float
    goal_changes: list
    dynamic: bool = True


    def build_grid(self, rid, observed, extra):

        objects = self.objects
        radii = self.radii

        other = "1" if rid == "0" else "0"

        obstacles = objects + [
            {
                "name": f"robot_{other}",
                "center_cm": xy(observed[other]),
                "radius_cm": radii[other] + extra,
            }
        ]

        return OccupancyGrid(
            100,
            130,
            5,
            radii[rid] + extra,
            obstacles,
        )

    def decide(self, rid, observed, frame):
        """Planning has no access to simulator truth."""

        models = self.models
        controllers = self.controllers
        goals = self.goals
        targets = self.targets
        goal_changes = self.goal_changes
        uncertainty = self.uncertainty
        dynamic = self.dynamic

        pose = observed[rid]

        grid = self.build_grid(
            rid, observed, uncertainty + 2.0
        )

        start = xy(pose)
        goal = goals[rid]

        require(
            grid.point_free(start),
            "UNSAFE_ESTIMATED_START",
        )

        if not grid.point_free(goal) and dynamic:

            target = targets[rid]

            approach = plan_object_approach(
                grid,
                start,
                target["center_cm"],
                target["radius_cm"],
                approach_margin_cm=5.0,
            )

            new_goal = tuple(approach["goal_cm"])

            goal_changes.append({
                "robot_id": rid,
                "frame": frame,
                "old_goal_cm": goal,
                "new_goal_cm": new_goal,
                "reason": "UNSAFE_ESTIMATED_GOAL",
            })

            goals[rid] = new_goal
            goal = new_goal

        require(
            grid.point_free(goal),
            "UNSAFE_ESTIMATED_GOAL",
        )

        if math.dist(start, goal) <= 2.0:
            return Action.GOAL_REACHED, [start, goal], pose

        if grid.segment_free(start, goal):
            path = [start, goal]
        else:
            plan = astar(grid, start, goal)

            require(
                plan is not None,
                "NO_SAFE_PATH",
            )

            path = simplify_path(
                grid, plan["path_cm"]
            )

        waypoint = next(
            (
                point for point in path[1:]
                if math.dist(start, point) > 2.0
            ),
            None,
        )

        require(
            waypoint is not None,
            "NO_VALID_WAYPOINT",
        )

        decision = controllers[rid].decide(
            pose, Waypoint(*waypoint)
        )

        require(
            decision.action in (
                Action.FORWARD,
                Action.TURN_LEFT,
                Action.TURN_RIGHT,
            ),
            "INVALID_ACTION",
        )

        selected_action = decision.action

        # Predictive action selection for Thymio.
        # Uses estimated state exclusively.
        if rid == "0":

            candidates = []

            current_distance = math.dist(
                start, waypoint
            )

            for candidate_action in (
                Action.FORWARD,
                Action.TURN_LEFT,
                Action.TURN_RIGHT,
            ):

                candidate = models[rid].predict(
                    pose, candidate_action
                )

                if not grid.segment_free(
                    start, xy(candidate)
                ):
                    continue

                remaining = math.dist(
                    xy(candidate), waypoint
                )

                bearing = math.degrees(math.atan2(
                    waypoint[1] - candidate.y_cm,
                    waypoint[0] - candidate.x_cm,
                ))

                heading_error = abs(normalize_angle(
                    bearing - candidate.heading_deg
                ))

                if candidate_action == Action.FORWARD:
                    if current_distance - remaining < 0.3:
                        continue

                    if abs(decision.heading_error_deg) > 25:
                        continue

                if remaining <= 2.0:
                    heading_error = 0.0

                cost = (
                    remaining
                    + 0.08 * heading_error
                    + (
                        0.25
                        if candidate_action != Action.FORWARD
                        else 0.0
                    )
                )

                candidates.append(
                    (cost, candidate_action.value,
                     candidate_action)
                )

            require(
                bool(candidates),
                "NO_ADMISSIBLE_PREDICTIVE_ACTION",
            )

            selected_action = min(candidates)[2]

        predicted = models[rid].predict(
            pose, selected_action
        )

        require(
            grid.segment_free(start, xy(predicted)),
            "UNSAFE_PREDICTED_SEGMENT",
        )

        return selected_action, path, predicted

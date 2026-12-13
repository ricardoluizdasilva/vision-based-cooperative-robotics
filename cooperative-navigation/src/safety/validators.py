"""Safety validation for simulation-only operation."""

import math

from src.planning.astar import OccupancyGrid


def finite_number(value):

    return (
        isinstance(value, (int, float))
        and not isinstance(value, bool)
        and math.isfinite(value)
    )


def valid_point(point):

    return (
        isinstance(point, (tuple, list))
        and len(point) == 2
        and all(finite_number(v) for v in point)
    )


class SafetyValidator:

    def __init__(self, safety_config, planner_config):

        self.config = safety_config

        if (
            safety_config.get("mode") != "SIMULATION_ONLY"
            or safety_config.get(
                "physical_motion_enabled"
            ) is not False
        ):
            raise ValueError(
                "Physical operation is not supported"
            )

        self.arena = planner_config["arena"]

        self.radii = {
            robot_id: (
                math.hypot(
                    robot["width_cm"],
                    robot["length_cm"],
                ) / 2
                + robot["safety_margin_cm"]
            )
            for robot_id, robot
            in planner_config["robots"].items()
        }

    def validate_perception(self, state, now_ns):

        if not isinstance(state, dict):
            return False, "INVALID_STATE_SCHEMA"

        if state.get("localization_valid") is not True:
            return False, "LOCALIZATION_INVALID"

        if not isinstance(state.get("session"), str):
            return False, "INVALID_SESSION"

        if not state["session"]:
            return False, "INVALID_SESSION"

        frame = state.get("frame_id")

        if type(frame) is not int or frame < 1:
            return False, "INVALID_FRAME"

        timestamp = state.get("timestamp_monotonic_ns")

        if type(timestamp) is not int or timestamp <= 0:
            return False, "INVALID_TIMESTAMP"

        age_ms = (now_ns - timestamp) / 1e6

        if age_ms < 0:
            return False, "FUTURE_TIMESTAMP"

        if age_ms > self.config["max_state_age_ms"]:
            return False, "STALE_PERCEPTION"

        references = state.get("fixed_references")

        if (
            not isinstance(references, list)
            or not all(type(v) is int for v in references)
        ):
            return False, "INVALID_REFERENCES"

        required = set(
            self.config["required_reference_ids"]
        )

        if not required.issubset(set(references)):
            return False, "INSUFFICIENT_REFERENCES"

        robots = state.get("robots")

        if not isinstance(robots, dict):
            return False, "INVALID_ROBOT_SCHEMA"

        required_robots = set(
            self.config["required_robot_ids"]
        )

        if not required_robots.issubset(robots):
            return False, "ROBOT_MISSING"

        positions = {}

        for robot_id in required_robots:

            robot = robots[robot_id]

            if not isinstance(robot, dict):
                return False, "INVALID_ROBOT_SCHEMA"

            point = (
                robot.get("x_cm"),
                robot.get("y_cm"),
            )

            if not valid_point(point):
                return False, "INVALID_POSITION"

            heading = robot.get("robot_heading_deg")

            if (
                not finite_number(heading)
                or not 0 <= heading < 360
            ):
                return False, "INVALID_HEADING"

            if robot.get("inside_arena") is not True:
                return False, "ROBOT_OUTSIDE_ARENA"

            radius = self.radii[robot_id]

            x, y = point

            if not (
                radius <= x <=
                self.arena["width_cm"] - radius
                and radius <= y <=
                self.arena["length_cm"] - radius
            ):
                return False, "UNSAFE_ARENA_BOUNDARY"

            positions[robot_id] = point

        separation = math.dist(
            positions["0"], positions["1"]
        )

        if separation <= (
            self.radii["0"] + self.radii["1"]
        ):
            return False, "ROBOT_COLLISION_RISK"

        return True, "PERCEPTION_VALID"

    def validate_obstacles(self, obstacles):

        if not isinstance(obstacles, list):
            return False, "INVALID_OBSTACLES"

        for item in obstacles:

            if not isinstance(item, dict):
                return False, "INVALID_OBSTACLE"

            if not valid_point(item.get("center_cm")):
                return False, "INVALID_OBSTACLE_POSITION"

            radius = item.get("radius_cm")

            if not finite_number(radius) or radius <= 0:
                return False, "INVALID_OBSTACLE_RADIUS"

        return True, "OBSTACLES_VALID"

    def validate_motion(
        self,
        request,
        state,
        obstacles,
    ):

        robot_id = request.robot_id

        if robot_id not in self.radii:
            return False, "UNKNOWN_ROBOT"

        duration = request.duration_ms

        max_duration = self.config.get(
            "robot_duration_limits_ms", {}
        ).get(
            robot_id,
            self.config[
                "max_simulated_move_duration_ms"
            ],
        )

        if (
            type(duration) is not int
            or duration <= 0
            or duration > max_duration
        ):
            return False, "UNSAFE_DURATION"

        goal = (
            request.goal_x_cm,
            request.goal_y_cm,
        )

        if not valid_point(goal):
            return False, "INVALID_GOAL"

        valid, reason = self.validate_obstacles(
            obstacles
        )

        if not valid:
            return False, reason

        robots = state["robots"]

        start = (
            robots[robot_id]["x_cm"],
            robots[robot_id]["y_cm"],
        )

        distance = math.dist(start, goal)

        if distance > self.config[
            "max_simulated_step_cm"
        ]:
            return False, "STEP_TOO_LONG"

        other_id = (
            "1" if robot_id == "0" else "0"
        )

        other = robots[other_id]

        occupied = list(obstacles)

        occupied.append({
            "name": f"robot_{other_id}",
            "center_cm": (
                other["x_cm"],
                other["y_cm"],
            ),
            "radius_cm": self.radii[other_id],
        })

        grid = OccupancyGrid(
            width=self.arena["width_cm"],
            length=self.arena["length_cm"],
            cell_size=self.arena["cell_size_cm"],
            robot_radius=self.radii[robot_id],
            obstacles=occupied,
        )

        if not grid.point_free(start):
            return False, "UNSAFE_START"

        if not grid.point_free(goal):
            return False, "UNSAFE_GOAL"

        if not grid.segment_free(start, goal):
            return False, "UNSAFE_SEGMENT"

        return True, "MOTION_VALID_IN_MODEL"

"""V408.2 - Closed-loop incremental kinematic simulation.

No communication or physical motor access.
"""

import math

from dataclasses import asdict

from src.navigation.incremental_controller import (
    Action,
    Pose,
    Waypoint,
)


class IncrementalSimulator:

    def __init__(
        self,
        controller,
        max_steps=500,
        segment_validator=None,
    ):

        if type(max_steps) is not int or max_steps <= 0:
            raise ValueError("INVALID_STEP_LIMIT")

        self.controller = controller
        self.max_steps = max_steps
        self.segment_validator = segment_validator

    def apply_action(self, pose, action):

        profile = self.controller.profile

        if action == Action.FORWARD:

            heading = math.radians(
                pose.heading_deg
            )

            return Pose(
                pose.x_cm
                + profile.forward_cm * math.cos(heading),
                pose.y_cm
                + profile.forward_cm * math.sin(heading),
                pose.heading_deg,
            )

        if action == Action.TURN_LEFT:

            return Pose(
                pose.x_cm,
                pose.y_cm,
                (pose.heading_deg + profile.left_deg) % 360,
            )

        if action == Action.TURN_RIGHT:

            return Pose(
                pose.x_cm,
                pose.y_cm,
                (pose.heading_deg + profile.right_deg) % 360,
            )

        raise ValueError("INVALID_SIMULATION_ACTION")

    def navigate(self, initial_pose, waypoints):

        pose = initial_pose
        history = []
        completed = []

        counters = {
            "FORWARD": 0,
            "TURN_LEFT": 0,
            "TURN_RIGHT": 0,
        }

        def result(status, reason):

            return {
                "status": status,
                "reason": reason,
                "initial_pose": asdict(initial_pose),
                "final_pose": asdict(pose),
                "completed_waypoints": completed,
                "total_waypoints": len(waypoints),
                "total_impulses": len(history),
                "action_counts": counters,
                "nominal_motion_time_s": (
                    len(history)
                    * self.controller.profile.duration_ms
                    / 1000
                ),
                "history": history,
                "simulation_only": True,
                "navigation_authorized": False,
            }

        if not waypoints:

            return result(
                "FAIL",
                "EMPTY_WAYPOINT_LIST",
            )

        for index, waypoint in enumerate(waypoints):

            while True:

                decision = self.controller.decide(
                    pose,
                    waypoint,
                )

                if decision.action == Action.GOAL_REACHED:

                    completed.append({
                        "waypoint_index": index,
                        "target": asdict(waypoint),
                        "actual_pose": asdict(pose),
                        "distance_error_cm": (
                            decision.distance_cm
                        ),
                    })

                    break

                if decision.action == Action.STOP:

                    return result(
                        "FAIL",
                        decision.reason,
                    )

                if len(history) >= self.max_steps:

                    return result(
                        "FAIL",
                        "MAXIMUM_STEPS_EXCEEDED",
                    )

                next_pose = self.apply_action(
                    pose,
                    decision.action,
                )

                if self.segment_validator is not None:

                    valid = self.segment_validator(
                        pose,
                        next_pose,
                    )

                    if not valid:

                        return result(
                            "FAIL",
                            "UNSAFE_SIMULATED_SEGMENT",
                        )

                counters[decision.action.value] += 1

                history.append({
                    "step": len(history) + 1,
                    "waypoint_index": index,
                    "action": decision.action.value,
                    "before": asdict(pose),
                    "after": asdict(next_pose),
                    "distance_error_cm": (
                        decision.distance_cm
                    ),
                    "heading_error_deg": (
                        decision.heading_error_deg
                    ),
                })

                pose = next_pose

        return result(
            "PASS",
            "ALL_WAYPOINTS_REACHED",
        )

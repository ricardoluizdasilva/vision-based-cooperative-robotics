"""V417.3 - Individual Keyestudio navigation step.

Motion proposal only.
No network, GPIO or physical motor access.
"""

from dataclasses import asdict

from src.execution.action_mapper import prepare_command
from src.execution.models import validate_command

from src.navigation.incremental_controller import (
    Action,
    IncrementalController,
)


class KeyestudioNavigationStep:

    ROBOT_ID = "1"

    ROBOT_CONFIG = {
        "protocol": "KRCP_V1",
        "max_duration_ms": 100,
        "max_absolute_duty": 30,
        "watchdog_timeout_ms": 500,
    }

    def __init__(self, motion_model, grid):

        self.model = motion_model
        self.grid = grid

        self.controller = IncrementalController(
            motion_model.profile(),
            goal_tolerance_cm=2.0,
            heading_tolerance_deg=5.0,
        )

    def propose(self, pose, waypoint):

        decision = self.controller.decide(
            pose,
            waypoint,
        )

        proposal = {
            "version": "V417.3",
            "robot_id": self.ROBOT_ID,
            "pose": asdict(pose),
            "waypoint": asdict(waypoint),
            "decision": asdict(decision),
            "command": None,
            "predicted_pose": None,
            "segment_free_in_model": False,
            "proposal_valid": False,
            "physical_motion_authorized": False,
            "navigation_authorized": False,
        }

        start = (pose.x_cm, pose.y_cm)
        goal = (waypoint.x_cm, waypoint.y_cm)

        if decision.action == Action.STOP:
            proposal["reason"] = decision.reason
            return proposal

        if not self.grid.point_free(start):
            proposal["reason"] = "UNSAFE_START"
            return proposal

        if not self.grid.point_free(goal):
            proposal["reason"] = "UNSAFE_WAYPOINT"
            return proposal

        if decision.action == Action.GOAL_REACHED:

            proposal["proposal_valid"] = True
            proposal["reason"] = "GOAL_REACHED"

            return proposal

        command = prepare_command(
            self.ROBOT_ID,
            decision.action,
        )

        validate_command(
            command,
            self.ROBOT_CONFIG,
        )

        predicted = self.model.predict(
            pose,
            decision.action,
        )

        end = (
            predicted.x_cm,
            predicted.y_cm,
        )

        if not self.grid.segment_free(start, end):

            proposal["reason"] = (
                "UNSAFE_PREDICTED_SEGMENT"
            )

            return proposal

        proposal.update({
            "command": asdict(command),
            "predicted_pose": asdict(predicted),
            "segment_free_in_model": True,
            "proposal_valid": True,
            "reason": "VALID_MOTION_PROPOSAL",
        })

        return proposal

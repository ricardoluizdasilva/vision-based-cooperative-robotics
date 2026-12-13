"""V418.3 - Supervised Keyestudio mission preparation.

Validates navigation proposals.
No physical actuation or network communication.
"""

import math

from src.navigation.incremental_controller import Action
from src.execution.action_mapper import ACTION_MAP
from src.safety.sensor_freshness import boottime_ns


class KeyestudioMission:

    def __init__(self, config, closed_loop):

        self.config = config
        self.closed_loop = closed_loop
        self.fault_latched = False
        self.history = []

        if config["physical_motion_enabled"] is not False:
            raise RuntimeError("PHYSICAL_MODE_FORBIDDEN")

        if config["navigation_authorized"] is not False:
            raise RuntimeError("INVALID_AUTHORIZATION")

    def prepare_step(self, waypoint, *, after_stop_ns=None):

        if self.fault_latched:
            raise RuntimeError("MISSION_FAULT_LATCHED")

        try:

            result = self.closed_loop.next_step(
                waypoint,
                after_stop_ns=after_stop_ns,
            )

            proposal = result["proposal"]

            if proposal["proposal_valid"] is not True:
                raise RuntimeError(proposal["reason"])

            if proposal["navigation_authorized"] is not False:
                raise RuntimeError("UNEXPECTED_AUTHORIZATION")

            if proposal["physical_motion_authorized"] is not False:
                raise RuntimeError("UNEXPECTED_PHYSICAL_AUTHORIZATION")

            timestamp = result["sensor_timestamp_ns"]

            age_ms = (
                boottime_ns() - timestamp
            ) / 1e6

            max_age = self.config["perception"][
                "maximum_sensor_age_ms"
            ]

            if not 0 <= age_ms <= max_age:
                raise RuntimeError("STALE_NAVIGATION_PROPOSAL")

            if after_stop_ns is not None:

                if timestamp <= after_stop_ns:
                    raise RuntimeError("PRE_STOP_OBSERVATION")

            action = Action(
                proposal["decision"]["action"]
            )

            if action == Action.GOAL_REACHED:

                if proposal["command"] is not None:
                    raise RuntimeError("UNEXPECTED_MOTOR_COMMAND")

                status = "WAYPOINT_REACHED"

            else:

                if action not in ACTION_MAP["1"]:
                    raise RuntimeError("INVALID_ACTION")

                if proposal["segment_free_in_model"] is not True:
                    raise RuntimeError("UNSAFE_PREDICTED_SEGMENT")

                command = proposal["command"]

                if command["robot_id"] != "1":
                    raise RuntimeError("INVALID_ROBOT_ID")

                actual = (
                    command["left"],
                    command["right"],
                    command["duration_ms"],
                )

                if any(type(v) is not int for v in actual):
                    raise RuntimeError("INVALID_COMMAND_TYPE")

                if actual != ACTION_MAP["1"][action]:
                    raise RuntimeError("ACTION_COMMAND_MISMATCH")

                predicted = proposal["predicted_pose"]

                if not all(
                    math.isfinite(predicted[key])
                    for key in (
                        "x_cm", "y_cm", "heading_deg"
                    )
                ):
                    raise RuntimeError("INVALID_PREDICTED_POSE")

                status = "PROPOSAL_READY"

            record = {
                "version": "V418.3",
                "status": status,
                "action": action.value,
                "sensor_age_ms": age_ms,
                "navigation_step": result,
                "physical_commands_sent": 0,
                "physical_motion_authorized": False,
                "navigation_authorized": False,
            }

            self.history.append(record)

            return record

        except Exception:

            self.fault_latched = True
            raise

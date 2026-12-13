"""Experimental cooperative coordination core.

No physical actuator or network access.
"""

import copy
import math

from src.navigation.geometry_safety_v42105 import (
    analyze_pose,
)
from src.navigation.physical_feedback_v421 import (
    verify_forward,
)


class CooperativeCoordinator:

    def __init__(
        self,
        decide,
        observe,
        execute,
        check_health,
        footprints,
        targets,
        maximum_pulses=25,
    ):

        self.decide = decide
        self.observe = observe
        self.execute = execute
        self.check_health = check_health

        self.footprints = footprints
        self.targets = targets

        self.maximum_pulses = maximum_pulses

        self.counts = {"0": 0, "1": 0}
        self.completed_counts = {"0": 0, "1": 0}

        self.actions = []
        self.session = None
        self.last_frame = -1
        self.last_sensor_timestamp = -1

        self.state = "READY"

    def read_observation(self):

        self.check_health()

        state = copy.deepcopy(self.observe())

        if state.get("localization_valid") is not True:
            raise RuntimeError("LOCALIZATION_INVALID")

        if state.get("navigation_authorized") is not False:
            raise RuntimeError("UNEXPECTED_AUTHORIZATION")

        if set(state["robots"]) != {"0", "1"}:
            raise RuntimeError("INVALID_ROBOT_SET")

        if self.session is None:
            self.session = state["session"]

        if state["session"] != self.session:
            raise RuntimeError("SESSION_CHANGED")

        frame = state["frame_id"]
        sensor = state["sensor_timestamp_ns"]

        if frame <= self.last_frame:
            raise RuntimeError("FRAME_NOT_PROGRESSIVE")

        if sensor <= self.last_sensor_timestamp:
            raise RuntimeError("SENSOR_NOT_PROGRESSIVE")

        self.last_frame = frame
        self.last_sensor_timestamp = sensor

        for rid, robot in state["robots"].items():

            if not all(
                math.isfinite(robot[key])
                for key in (
                    "x_cm",
                    "y_cm",
                    "robot_heading_deg",
                    "marker_size_max_error_percent",
                )
            ):
                raise RuntimeError(
                    f"NONFINITE_OBSERVATION:{rid}"
                )

            if not (
                0 <= robot["marker_size_max_error_percent"]
                <= 5
            ):
                raise RuntimeError(
                    f"INVALID_MARKER_GEOMETRY:{rid}"
                )

        self.validate_geometry(state)

        return state

    def validate_geometry(self, state):

        for rid in ("0", "1"):

            result = analyze_pose(
                rid,
                state["robots"],
                self.footprints,
                self.targets,
            )

            if not result["experimental_geometry_pass"]:
                raise RuntimeError(
                    f"CURRENT_GEOMETRY_INVALID:{rid}"
                )

    def classify_stop(self, decision):

        reason = decision["reason"]

        if reason == "ESTIMATED_CLEARANCE_THRESHOLD_REACHED":

            clearance = decision["current_clearance_cm"]

            if clearance is not None and 8 <= clearance <= 11:
                return "TARGET_REACHED"

            raise RuntimeError("CLEARANCE_OUTSIDE_INTERVAL")

        if reason in (
            "GEOMETRIC_MARGIN",
            "CLEARANCE_THRESHOLD",
        ):
            return "CONSERVATIVE_STOP"

        raise RuntimeError(
            f"INVALID_STOP_CONDITION:{reason}"
        )

    def run(self):

        if self.state != "READY":
            raise RuntimeError("COORDINATOR_ALREADY_USED")

        self.state = "RUNNING"

        terminal = {}

        try:

            for _ in range(self.maximum_pulses + 1):

                progress = False

                terminal = {}

                for rid in ("0", "1"):

                    before = self.read_observation()

                    decision = self.decide(rid, before)

                    if decision["action"] == "STOP":

                        terminal[rid] = self.classify_stop(
                            decision
                        )

                        continue

                    if not (
                        decision["action"] == "FORWARD"
                        and decision["candidate_accepted"] is True
                        and decision["physical_motion_authorized"]
                        is False
                    ):
                        raise RuntimeError("INVALID_DECISION")

                    if self.counts[rid] >= self.maximum_pulses:

                        terminal[rid] = "ACTION_LIMIT"

                        continue

                    self.check_health()

                    record = {
                        "index": len(self.actions) + 1,
                        "robot_id": rid,
                        "before": before,
                        "decision": decision,
                        "result": "PENDING",
                    }

                    self.actions.append(record)

                    self.counts[rid] += 1

                    # Injected simulated execution only.
                    execution = self.execute(
                        rid,
                        before,
                        decision,
                    )

                    if execution.get("simulated") is not True:
                        raise RuntimeError(
                            "SIMULATED_EXECUTION_REQUIRED"
                        )

                    if execution.get("completed") is not True:
                        raise RuntimeError(
                            "EXECUTION_NOT_CONFIRMED"
                        )

                    record["execution"] = execution

                    after = self.read_observation()

                    metrics = verify_forward(
                        before,
                        after,
                        rid,
                    )

                    if (
                        after["robots"][rid]["y_cm"]
                        <= before["robots"][rid]["y_cm"]
                    ):
                        raise RuntimeError(
                            "NO_POSITIVE_Y_PROGRESS"
                        )

                    record["after"] = after
                    record["motion_metrics"] = metrics

                    self.check_health()

                    record["result"] = "PASS"

                    self.completed_counts[rid] += 1

                    progress = True

                    print(
                        "ACTION:", record["index"],
                        "| ROBOT:", rid,
                        "| RESULT: PASS",
                    )

                if not progress:

                    final = self.read_observation()

                    # Re-evaluate both robots using the same
                    # final cooperative state.
                    for rid in ("0", "1"):

                        decision = self.decide(rid, final)

                        if decision["action"] == "STOP":

                            terminal[rid] = self.classify_stop(
                                decision
                            )

                        elif self.counts[rid] >= self.maximum_pulses:

                            terminal[rid] = "ACTION_LIMIT"

                        else:
                            raise RuntimeError(
                                "INCONSISTENT_TERMINATION"
                            )

                    if "ACTION_LIMIT" in terminal.values():
                        self.state = "ACTION_LIMIT"

                    elif all(
                        value == "TARGET_REACHED"
                        for value in terminal.values()
                    ):
                        self.state = "TARGET_REACHED"

                    else:
                        self.state = "CONSERVATIVE_STOP"

                    return {
                        "state": self.state,
                        "robot_states": terminal,
                        "attempts": self.counts,
                        "completed": self.completed_counts,
                        "actions": self.actions,
                        "final_observation": final,
                        "physical_motion_authorized": False,
                    }

            raise RuntimeError("COORDINATION_LIMIT")

        except Exception:

            self.state = "FAULT"

            raise

"""EXP60D cooperative temporal feedback.

Experimental perception and simulation only.
No physical actuator access.
"""

import math
import time
from dataclasses import asdict

from src.navigation.incremental_controller import (
    Action,
    Pose,
)
from src.safety.sensor_freshness import boottime_ns


class CooperativeTemporalFeedback:
    """Adapt cooperative planning to the temporal protocol."""

    TTL_NS = 500_000_000

    def __init__(
        self,
        planner,
        validator,
        state_reader,
        visual_session,
        minimum_frame,
        local_execution,
    ):
        self.planner = planner
        self.validator = validator
        self.state_reader = state_reader
        self.visual_session = visual_session
        self.minimum_frame = minimum_frame
        self.local_execution = local_execution

        self.used = False
        self.failed = False
        self.last_observation = None

    @staticmethod
    def require(condition, reason):

        if not condition:
            raise RuntimeError(reason)

    def verify_local_stop(self):

        coordinator = self.local_execution.coordinator

        self.require(
            not coordinator.fault_latched,
            "LOCAL_EXECUTION_FAULT",
        )

        self.require(
            coordinator.active_robot is None,
            "LOCAL_EXECUTION_ACTIVE",
        )

        statuses = self.local_execution.statuses()

        self.require(
            all(
                status.connected
                and status.stopped
                and not status.stop_pending
                and status.simulated
                and not status.physical_motion_authorized
                and status.state == "READY"
                for status in statuses.values()
            ),
            "LOCAL_STOP_NOT_CONFIRMED",
        )

    def next_decision(self, *, after_stop_ns=None):

        self.require(
            not self.used and not self.failed,
            "TEMPORAL_FEEDBACK_REUSE_FORBIDDEN",
        )

        self.used = True

        try:

            return self._next_decision(
                after_stop_ns
            )

        except Exception:

            self.failed = True
            raise

    def _next_decision(self, cutoff_ns):

        self.require(
            type(cutoff_ns) is int
            and 0 < cutoff_ns <= boottime_ns(),
            "POST_CHALLENGE_TIMESTAMP_REQUIRED",
        )

        while boottime_ns() - cutoff_ns < self.TTL_NS:

            state = self.state_reader()

            self.require(
                state["session"] == self.visual_session,
                "PERCEPTION_SESSION_CHANGED",
            )

            # Refresh the local simulated watchdog
            # while the remote authorization is pending.
            self.require(
                self.local_execution.tick(state),
                "LOCAL_MONITORING_FAILED",
            )

            self.verify_local_stop()

            valid, reason = (
                self.validator.validate_perception(
                    state, time.monotonic_ns()
                )
            )

            self.require(valid, reason)

            self.require(
                state.get("simulation_only") is True
                and state.get(
                    "navigation_authorized"
                ) is False
                and state.get(
                    "physical_position_validated"
                ) is False,
                "UNEXPECTED_AUTHORIZATION_STATE",
            )

            self.require(
                state.get("fixed_references")
                == [10, 11, 12, 13],
                "FOUR_REFERENCES_REQUIRED",
            )

            timestamp = state.get(
                "sensor_timestamp_ns"
            )

            now = boottime_ns()

            self.require(
                type(timestamp) is int
                and 0 < timestamp <= now,
                "INVALID_SENSOR_TIMESTAMP",
            )

            self.require(
                now - timestamp < self.TTL_NS,
                "STALE_SENSOR_OBSERVATION",
            )

            if (
                timestamp <= cutoff_ns
                or state["frame_id"] <= self.minimum_frame
            ):

                time.sleep(0.01)
                continue

            poses = {
                rid: Pose(
                    item["x_cm"],
                    item["y_cm"],
                    item["robot_heading_deg"],
                )
                for rid, item
                in state["robots"].items()
            }

            self.require(
                set(poses) == {"0", "1"},
                "TWO_ROBOTS_REQUIRED",
            )

            action, path, predicted = (
                self.planner.decide(
                    "1",
                    poses,
                    state["frame_id"],
                )
            )

            self.require(
                action in (
                    Action.FORWARD,
                    Action.TURN_LEFT,
                    Action.TURN_RIGHT,
                ),
                "NO_ADMISSIBLE_TEMPORAL_ACTION",
            )

            displacement = math.dist(
                (
                    poses["1"].x_cm,
                    poses["1"].y_cm,
                ),
                (
                    predicted.x_cm,
                    predicted.y_cm,
                ),
            )

            self.require(
                math.isfinite(displacement),
                "INVALID_PREDICTED_DISPLACEMENT",
            )

            # Check the proposed action using the
            # existing central motion validator.
            from src.safety.models import MotionRequest

            request = MotionRequest(
                robot_id="1",
                goal_x_cm=predicted.x_cm,
                goal_y_cm=predicted.y_cm,
                duration_ms=(
                    self.planner.models["1"]
                    .profile().duration_ms
                ),
            )

            valid, reason = (
                self.validator.validate_motion(
                    request,
                    state,
                    self.planner.objects,
                )
            )

            self.require(valid, reason)

            self.verify_local_stop()

            finished = boottime_ns()

            self.require(
                0 <= finished - timestamp < self.TTL_NS,
                "SENSOR_BUDGET_EXPIRED",
            )

            self.require(
                finished - cutoff_ns < self.TTL_NS,
                "TEMPORAL_PLANNING_BUDGET_EXPIRED",
            )

            self.minimum_frame = state["frame_id"]

            result = {
                "version": "V421.0-exp60d",
                "robot_id": "1",
                "session": state["session"],
                "frame_id": state["frame_id"],
                "sensor_timestamp_ns": timestamp,
                "after_stop_ns": cutoff_ns,
                "pose": asdict(poses["1"]),
                "thymio_position_cm": [
                    poses["0"].x_cm,
                    poses["0"].y_cm,
                ],
                "decision": {
                    "action": action.value,
                    "predicted_pose": asdict(predicted),
                    "planned_path_cm": path,
                    "predicted_displacement_cm": (
                        displacement
                    ),
                    "navigation_authorized": False,
                },
                "local_simulated_stop_confirmed": True,
                "physical_commands_sent": 0,
                "physical_motion_authorized": False,
                "navigation_authorized": False,
                "geometry_validated": False,
            }

            self.last_observation = result

            return result

        raise RuntimeError(
            "POST_CHALLENGE_OBSERVATION_TIMEOUT"
        )

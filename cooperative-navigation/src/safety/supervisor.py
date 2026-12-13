"""V407.1.1 simulation-only central safety supervisor."""

import time

from src.safety.models import SafetyDecision
from src.safety.states import SafetyState


class CentralSafetySupervisor:

    def __init__(self, validator):

        self.validator = validator
        self.config = validator.config

        self.state = SafetyState.INITIALIZING

        self.active_robot = None
        self.active_session = None

        self.last_frame = 0

        self.move_deadline_ns = None
        self.stop_deadline_ns = None

        self.fault_reason = None

        self.state = SafetyState.DISARMED

    def decision(
        self,
        reason,
        authorized=False,
        stop=False,
    ):

        return SafetyDecision(
            state=self.state.value,
            reason=reason,
            simulated_motion_authorized=authorized,
            navigation_authorized=False,
            stop_required=stop,
            robot_id=self.active_robot,
            frame_id=self.last_frame,
            session=self.active_session,
        )

    def fault(self, reason):

        self.state = SafetyState.FAULT
        self.fault_reason = reason

        return self.decision(
            reason,
            stop=True,
        )

    def arm(
        self,
        perception,
        communication_ok,
        both_stopped,
        now_ns=None,
    ):

        now_ns = (
            time.monotonic_ns()
            if now_ns is None else now_ns
        )

        if self.state != SafetyState.DISARMED:
            return self.decision(
                "ARM_NOT_ALLOWED",
                stop=self.state == SafetyState.FAULT,
            )

        if communication_ok is not True:
            return self.fault(
                "COMMUNICATION_UNAVAILABLE"
            )

        if both_stopped is not True:
            return self.fault(
                "STOP_NOT_CONFIRMED"
            )

        valid, reason = (
            self.validator.validate_perception(
                perception, now_ns
            )
        )

        if not valid:
            return self.fault(reason)

        self.active_session = perception["session"]

        self.last_frame = (
            perception["frame_id"] - 1
        )

        self.state = SafetyState.READY

        return self.decision("SIMULATED_ARM_ACCEPTED")

    def request_motion(
        self,
        request,
        perception,
        obstacles,
        communication_ok,
        both_stopped,
        now_ns=None,
    ):

        now_ns = (
            time.monotonic_ns()
            if now_ns is None else now_ns
        )

        if self.state == SafetyState.FAULT:
            return self.decision(
                "FAULT_LATCHED",
                stop=True,
            )

        if self.state in {
            SafetyState.EXECUTING_THYMIO,
            SafetyState.EXECUTING_KEYESTUDIO,
            SafetyState.STOPPING,
        }:
            return self.fault(
                "CONCURRENT_MOTION_REQUEST"
            )

        if self.state != SafetyState.READY:
            return self.decision(
                "SUPERVISOR_NOT_READY"
            )

        if communication_ok is not True:
            return self.fault(
                "COMMUNICATION_UNAVAILABLE"
            )

        if both_stopped is not True:
            return self.fault(
                "STOP_NOT_CONFIRMED"
            )

        valid, reason = (
            self.validator.validate_perception(
                perception, now_ns
            )
        )

        if not valid:
            return self.fault(reason)

        if perception["session"] != self.active_session:
            return self.fault(
                "PERCEPTION_SESSION_CHANGED"
            )

        if perception["frame_id"] <= self.last_frame:
            return self.fault("FRAME_NOT_NEW")

        valid, reason = self.validator.validate_motion(
            request,
            perception,
            obstacles,
        )

        if not valid:
            return self.fault(reason)

        self.active_robot = request.robot_id

        self.last_frame = perception["frame_id"]

        self.move_deadline_ns = (
            now_ns + request.duration_ms * 1_000_000
        )

        self.state = (
            SafetyState.EXECUTING_THYMIO
            if request.robot_id == "0"
            else SafetyState.EXECUTING_KEYESTUDIO
        )

        return self.decision(
            "SIMULATED_MOTION_ACCEPTED",
            authorized=True,
        )

    def tick(
        self,
        perception,
        communication_ok,
        now_ns=None,
    ):

        now_ns = (
            time.monotonic_ns()
            if now_ns is None else now_ns
        )

        if self.state == SafetyState.FAULT:
            return self.decision(
                "FAULT_LATCHED",
                stop=True,
            )

        if self.state in {
            SafetyState.DISARMED,
            SafetyState.COMPLETED,
        }:
            return self.decision("MOTION_DISABLED")

        if communication_ok is not True:
            return self.fault(
                "COMMUNICATION_LOST"
            )

        valid, reason = (
            self.validator.validate_perception(
                perception, now_ns
            )
        )

        if not valid:
            return self.fault(reason)

        if perception["session"] != self.active_session:
            return self.fault(
                "PERCEPTION_SESSION_CHANGED"
            )

        if perception["frame_id"] < self.last_frame:
            return self.fault(
                "FRAME_REGRESSION"
            )

        if self.state in {
            SafetyState.EXECUTING_THYMIO,
            SafetyState.EXECUTING_KEYESTUDIO,
        }:

            if now_ns >= self.move_deadline_ns:

                self.state = SafetyState.STOPPING

                self.stop_deadline_ns = (
                    now_ns
                    + self.config[
                        "stop_confirmation_timeout_ms"
                    ] * 1_000_000
                )

                return self.decision(
                    "MOVE_DURATION_EXPIRED",
                    stop=True,
                )

        elif self.state == SafetyState.STOPPING:

            if now_ns >= self.stop_deadline_ns:
                return self.fault(
                    "STOP_CONFIRMATION_TIMEOUT"
                )

            return self.decision(
                "WAITING_FOR_STOP",
                stop=True,
            )

        return self.decision("MONITORING")

    def confirm_stop(
        self,
        both_stopped,
        now_ns=None,
    ):

        now_ns = (
            time.monotonic_ns()
            if now_ns is None else now_ns
        )

        if self.state == SafetyState.FAULT:
            return self.decision(
                "FAULT_LATCHED",
                stop=True,
            )

        if self.state != SafetyState.STOPPING:
            return self.decision(
                "UNEXPECTED_STOP_CONFIRMATION"
            )

        if now_ns >= self.stop_deadline_ns:
            return self.fault(
                "STOP_CONFIRMATION_TIMEOUT"
            )

        if both_stopped is not True:
            return self.fault(
                "STOP_NOT_CONFIRMED"
            )

        self.active_robot = None
        self.move_deadline_ns = None
        self.stop_deadline_ns = None

        self.state = SafetyState.READY

        return self.decision("SIMULATED_STOP_CONFIRMED")

    def reset(
        self,
        explicit_operator_reset,
        both_stopped,
    ):

        if (
            self.state != SafetyState.FAULT
            or explicit_operator_reset is not True
            or both_stopped is not True
        ):
            return self.decision(
                "RESET_REJECTED",
                stop=self.state == SafetyState.FAULT,
            )

        self.active_robot = None
        self.active_session = None
        self.last_frame = 0

        self.move_deadline_ns = None
        self.stop_deadline_ns = None

        self.fault_reason = None

        self.state = SafetyState.DISARMED

        return self.decision("MANUAL_RESET_ACCEPTED")

    def complete(self, both_stopped):

        if (
            self.state != SafetyState.READY
            or self.active_robot is not None
            or both_stopped is not True
        ):
            return self.fault(
                "UNSAFE_COMPLETION"
            )

        self.state = SafetyState.COMPLETED

        return self.decision(
            "SIMULATED_MISSION_COMPLETED"
        )

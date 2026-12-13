"""V413.3 - Physical bench lifecycle model.

State transitions only.
No hardware or network access.
"""

import threading

from enum import Enum

from src.communication.bench_authorization import (
    BenchAuthorization,
)


class BenchState(str, Enum):

    DISARMED = "DISARMED"
    AUTHORIZED = "AUTHORIZED"
    ARM_PENDING = "ARM_PENDING"
    ARMED = "ARMED"
    MOVING = "MOVING"
    STOP_CONFIRMED = "STOP_CONFIRMED"
    VERIFY_PENDING = "VERIFY_PENDING"
    COMPLETED = "COMPLETED"
    FAULT = "FAULT"


class PhysicalBenchPolicy:

    def __init__(self, clock=None):

        self.lock = threading.RLock()

        self.authorization = (
            BenchAuthorization()
            if clock is None
            else BenchAuthorization(clock=clock)
        )

        self.state = BenchState.DISARMED

        self.active_command = None
        self.fault_reason = None

    def fail(self, reason):

        with self.lock:

            self.authorization.fail(reason)

            self.state = BenchState.FAULT

            if self.fault_reason is None:
                self.fault_reason = reason

            return False, reason

    def authorize(
        self,
        command_id,
        action,
        *,
        operator_confirmed,
        healthy,
        disarmed,
    ):

        with self.lock:

            if (
                self.state != BenchState.DISARMED
                or healthy is not True
                or disarmed is not True
            ):

                return self.fail(
                    "UNSAFE_AUTHORIZATION_STATE"
                )

            accepted, reason = (
                self.authorization.authorize(
                    command_id,
                    action,
                    operator_confirmed=operator_confirmed,
                )
            )

            if not accepted:
                return self.fail(reason)

            self.state = BenchState.AUTHORIZED

            return True, reason

    def request_arm(
        self,
        command_id,
        action,
        *,
        healthy,
        disarmed,
    ):

        with self.lock:

            if (
                self.state != BenchState.AUTHORIZED
                or healthy is not True
                or disarmed is not True
            ):

                return self.fail("ARM_NOT_ALLOWED")

            accepted, reason = (
                self.authorization.consume(
                    command_id,
                    action,
                )
            )

            if not accepted:
                return self.fail(reason)

            self.active_command = command_id
            self.state = BenchState.ARM_PENDING

            return True, "ARM_TRANSITION_REQUESTED"

    def confirm_arm(
        self,
        command_id,
        *,
        healthy,
        ready,
        stopped,
    ):

        with self.lock:

            if (
                self.state != BenchState.ARM_PENDING
                or command_id != self.active_command
                or healthy is not True
                or ready is not True
                or stopped is not True
            ):

                return self.fail("ARM_UNCONFIRMED")

            self.state = BenchState.ARMED

            return True, "ARM_CONFIRMED"

    def record_movement(
        self,
        command_id,
        *,
        accepted,
    ):

        with self.lock:

            if (
                self.state != BenchState.ARMED
                or command_id != self.active_command
                or accepted is not True
            ):

                return self.fail("MOVEMENT_REJECTED")

            self.state = BenchState.MOVING

            return True, "MOVEMENT_RECORDED"

    def confirm_software_stop(
        self,
        command_id,
        *,
        healthy,
        stopped,
    ):

        with self.lock:

            if (
                self.state != BenchState.MOVING
                or command_id != self.active_command
                or healthy is not True
                or stopped is not True
            ):

                return self.fail(
                    "SOFTWARE_STOP_UNCONFIRMED"
                )

            self.state = BenchState.STOP_CONFIRMED

            return True, "SOFTWARE_STOP_CONFIRMED"

    def confirm_disarm(
        self,
        command_id,
        *,
        healthy,
        disarmed,
    ):

        with self.lock:

            if (
                self.state != BenchState.STOP_CONFIRMED
                or command_id != self.active_command
                or healthy is not True
                or disarmed is not True
            ):

                return self.fail("DISARM_UNCONFIRMED")

            self.state = BenchState.VERIFY_PENDING

            return True, "DISARM_CONFIRMED"

    def verify_local_stop(
        self,
        command_id,
        *,
        operator_stopped,
        healthy,
        disarmed,
    ):

        with self.lock:

            if (
                self.state != BenchState.VERIFY_PENDING
                or command_id != self.active_command
                or healthy is not True
                or disarmed is not True
            ):

                return self.fail(
                    "UNSAFE_VERIFICATION_STATE"
                )

            accepted, reason = (
                self.authorization.confirm_stop(
                    command_id,
                    software_stopped=True,
                    operator_stopped=operator_stopped,
                )
            )

            if not accepted:
                return self.fail(reason)

            self.active_command = None

            self.state = (
                BenchState.COMPLETED
                if self.authorization.index == 3
                else BenchState.DISARMED
            )

            return True, reason

    def disconnect(self):

        return self.fail("COMMUNICATION_LOST")

    def status(self):

        with self.lock:

            return {
                "mode": "PHYSICAL_BENCH_POLICY_MODEL",
                "state": self.state.value,
                "active_command": self.active_command,
                "completed_pulses": (
                    self.authorization.index
                ),
                "maximum_pulses": 3,
                "fault_reason": self.fault_reason,
                "authorization": (
                    self.authorization.status()
                ),
                "physical_motion_enabled": False,
                "navigation_authorized": False,
            }

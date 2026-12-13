"""V421 deadline-aware cooperative executor.

Extends existing safety protections.
Does not authorize a physical mission.
"""

import time

from src.control.safety_executor import SafetyExecutor
from src.hardware.motors import MotorController


class DeadlineMotorController(MotorController):

    @staticmethod
    def _is_cancelled(cancel_event):

        if cancel_event is None:
            return False

        if cancel_event.is_set():
            return True

        deadline = getattr(
            cancel_event,
            "authorization_deadline_ns",
            None,
        )

        all_on = getattr(
            cancel_event,
            "pwm_all_on_ns",
            None,
        )

        if (
            deadline is not None
            and all_on is None
            and time.monotonic_ns() >= deadline
        ):

            cancel_event.authorization_expired = True

            cancel_event.request_cancel(
                "ACTIVATION_AUTHORIZATION_EXPIRED"
            )

            return True

        return False


class CooperativeSafetyExecutor(SafetyExecutor):

    def __init__(self, *args, **kwargs):

        super().__init__(*args, **kwargs)

        self.last_authorized_trace = None

    def move(self, left, right, duration_ms=100):

        # Ordinary MOVE must not bypass authorization.
        return False

    def move_authorized(
        self,
        left,
        right,
        duration_ms,
        *,
        deadline_ns,
    ):

        if type(deadline_ns) is not int:
            return False

        if duration_ms != 100:
            return False

        if (left, right) not in {
            (30, 30),
            (-30, 30),
            (30, -30),
        }:
            return False

        with self._condition:

            remaining = (
                deadline_ns - time.monotonic_ns()
            )

            # Reserve time for the existing GPIO dead time.
            if not 30_000_000 <= remaining <= 500_000_000:

                return False

            accepted = super().move(
                left,
                right,
                duration_ms,
            )

            if not accepted:
                return False

            trace = self._cancel_event

            # The worker cannot acquire the pending job
            # until this condition lock is released.

            trace.authorization_deadline_ns = deadline_ns
            trace.authorization_expired = False

            self.last_authorized_trace = trace

            return True

    def activation_status(self):

        with self._condition:

            trace = self.last_authorized_trace

            if trace is None:

                return {
                    "available": False,
                    "activation_valid": False,
                }

            first_on = trace.pwm_first_on_ns
            all_on = trace.pwm_all_on_ns

            deadline = trace.authorization_deadline_ns

            valid = (
                first_on is not None
                and all_on is not None
                and first_on <= all_on < deadline
                and not trace.authorization_expired
            )

            return {
                "available": True,
                "activation_valid": valid,
                "authorization_expired":
                    trace.authorization_expired,
                "authorization_deadline_ns":
                    deadline,
                "pwm_first_on_ns": first_on,
                "pwm_all_on_ns": all_on,
                "stop_completed_ns":
                    trace.stop_completed_ns,
            }

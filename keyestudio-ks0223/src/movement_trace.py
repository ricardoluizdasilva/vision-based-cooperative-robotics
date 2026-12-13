"""V404.11.11 - Movement timing instrumentation."""

import threading
import time
import uuid


class MovementTrace(threading.Event):
    """Cancellation event with monotonic timing metadata."""

    def __init__(self, left, right, duration_ms):
        super().__init__()

        self.trace_id = uuid.uuid4().hex
        self.left = left
        self.right = right
        self.duration_ms = duration_ms

        self.accepted_ns = time.monotonic_ns()

        self.pwm_first_on_ns = None
        self.pwm_all_on_ns = None

        self.cancel_requested_ns = None
        self.cancel_reason = None

        self.pwm_all_zero_ns = None
        self.stop_completed_ns = None
        self.stop_confirmed_ns = None

    def request_cancel(self, reason):
        """Preserve the first cancellation request."""

        if not self.is_set():
            self.cancel_requested_ns = time.monotonic_ns()
            self.cancel_reason = reason

        self.set()

    @staticmethod
    def elapsed_ms(start, end):
        """Convert two timestamps to milliseconds."""

        if start is None or end is None:
            return None

        return round((end - start) / 1_000_000, 6)

    def report(self):
        """Return movement telemetry."""

        elapsed = self.elapsed_ms

        return {
            "trace_id": self.trace_id,
            "left": self.left,
            "right": self.right,
            "duration_ms": self.duration_ms,
            "accepted_ns": self.accepted_ns,
            "pwm_first_on_ns": self.pwm_first_on_ns,
            "pwm_all_on_ns": self.pwm_all_on_ns,
            "cancel_requested_ns": self.cancel_requested_ns,
            "cancel_reason": self.cancel_reason,
            "pwm_all_zero_ns": self.pwm_all_zero_ns,
            "stop_completed_ns": self.stop_completed_ns,
            "stop_confirmed_ns": self.stop_confirmed_ns,
            "activation_latency_ms": elapsed(
                self.accepted_ns,
                self.pwm_first_on_ns,
            ),
            "pwm_setup_ms": elapsed(
                self.pwm_first_on_ns,
                self.pwm_all_on_ns,
            ),
            "pwm_active_interval_ms": elapsed(
                self.pwm_first_on_ns,
                self.pwm_all_zero_ns,
            ),
            "cancel_to_pwm_zero_ms": elapsed(
                self.cancel_requested_ns,
                self.pwm_all_zero_ns,
            ),
            "cancel_to_stop_ms": elapsed(
                self.cancel_requested_ns,
                self.stop_completed_ns,
            ),
            "cancel_to_confirmed_ms": elapsed(
                self.cancel_requested_ns,
                self.stop_confirmed_ns,
            ),
            "total_execution_ms": elapsed(
                self.accepted_ns,
                self.stop_confirmed_ns,
            ),
        }

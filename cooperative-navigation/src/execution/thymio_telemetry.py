"""V409.2 - Timestamped Thymio motor telemetry.

Passive telemetry validation.
No physical motor commands.
"""

import threading
import time


TARGETS = (
    "motor.left.target",
    "motor.right.target",
)

SPEEDS = (
    "motor.left.speed",
    "motor.right.speed",
)

VARIABLES = TARGETS + SPEEDS


def signed16(value):

    if type(value) is not int:
        raise ValueError("INVALID_VARIABLE_TYPE")

    if not -32768 <= value <= 65535:
        raise ValueError("INVALID_INT16")

    return value - 65536 if value > 32767 else value


class MotorTelemetry:

    def __init__(self):

        self.lock = threading.Lock()
        self.samples = {}
        self.sequence = 0

    def ingest(self, values, received_ns=None):

        if received_ns is None:
            received_ns = time.monotonic_ns()

        if type(received_ns) is not int or received_ns <= 0:
            raise ValueError("INVALID_TIMESTAMP")

        decoded = {
            name: signed16(value)
            for name, value in values.items()
            if name in VARIABLES
        }

        if not decoded:
            return

        with self.lock:

            for name in decoded:

                previous = self.samples.get(name)

                if (
                    previous is not None
                    and received_ns <= previous["received_ns"]
                ):
                    raise ValueError("TELEMETRY_TIMESTAMP_REGRESSION")

            self.sequence += 1

            for name, value in decoded.items():

                self.samples[name] = {
                    "value": value,
                    "received_ns": received_ns,
                    "sequence": self.sequence,
                }

    def snapshot(self):

        with self.lock:

            return {
                name: dict(sample)
                for name, sample in self.samples.items()
            }

    def validate(
        self,
        *,
        after_ns,
        now_ns=None,
        max_age_ms=650,
        max_skew_ms=50,
    ):

        if now_ns is None:
            now_ns = time.monotonic_ns()

        samples = self.snapshot()

        if set(samples) != set(VARIABLES):

            return False, "MISSING_VARIABLES"

        timestamps = [
            sample["received_ns"]
            for sample in samples.values()
        ]

        if any(ts > now_ns for ts in timestamps):

            return False, "FUTURE_TELEMETRY"

        if any(ts <= after_ns for ts in timestamps):

            return False, "PRE_STOP_TELEMETRY"

        if any(
            now_ns - ts > max_age_ms * 1_000_000
            for ts in timestamps
        ):

            return False, "STALE_TELEMETRY"

        skew_ms = (
            max(timestamps) - min(timestamps)
        ) / 1e6

        if skew_ms > max_skew_ms:

            return False, "UNSYNCHRONIZED_TELEMETRY"

        if any(
            samples[name]["value"] != 0
            for name in TARGETS
        ):

            return False, "NONZERO_MOTOR_TARGET"

        if any(
            samples[name]["value"] != 0
            for name in SPEEDS
        ):

            return False, "NONZERO_MOTOR_SPEED"

        return True, "ZERO_MOTOR_TELEMETRY"

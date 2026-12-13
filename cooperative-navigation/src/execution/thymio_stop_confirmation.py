"""V409.3 - Consecutive motor stop confirmation.

Software-only validation.
Does not authorize or execute physical movement.
"""

from src.execution.thymio_telemetry import VARIABLES


class StopConfirmation:

    def __init__(
        self,
        telemetry,
        *,
        after_ns,
        required_observations=2,
        timeout_ms=2000,
    ):

        if type(after_ns) is not int or after_ns <= 0:
            raise ValueError("INVALID_STOP_TIMESTAMP")

        if type(required_observations) is not int:
            raise ValueError("INVALID_OBSERVATION_COUNT")

        if required_observations < 2:
            raise ValueError("INSUFFICIENT_OBSERVATION_COUNT")

        if type(timeout_ms) is not int or timeout_ms <= 0:
            raise ValueError("INVALID_TIMEOUT")

        self.telemetry = telemetry
        self.after_ns = after_ns
        self.required = required_observations

        self.deadline_ns = (
            after_ns + timeout_ms * 1_000_000
        )

        self.accepted = []
        self.last_sequences = {}
        self.fault_latched = False
        self.reason = "WAITING"

    def fail(self, reason):

        self.fault_latched = True
        self.reason = reason

        return False, reason

    def observe(self, now_ns):

        if self.fault_latched:
            return False, self.reason

        if type(now_ns) is not int:
            return self.fail("INVALID_CLOCK")

        if now_ns < self.after_ns:
            return self.fail("INVALID_CLOCK")

        if now_ns >= self.deadline_ns:
            return self.fail("STOP_CONFIRMATION_TIMEOUT")

        snapshot = self.telemetry.snapshot()

        # Never accept nonzero telemetry received
        # after the stop-confirmation boundary.

        for name, sample in snapshot.items():

            if sample["received_ns"] > now_ns:
                return self.fail("FUTURE_TELEMETRY")

            if (
                sample["received_ns"] > self.after_ns
                and sample["value"] != 0
            ):

                return self.fail(
                    f"NONZERO_POST_STOP_VARIABLE:{name}"
                )

        if set(snapshot) != set(VARIABLES):
            return False, "WAITING_FOR_VARIABLES"

        timestamps = [
            item["received_ns"]
            for item in snapshot.values()
        ]

        if min(timestamps) <= self.after_ns:
            return False, "WAITING_FOR_POST_STOP_DATA"

        if now_ns - min(timestamps) > 650_000_000:
            self.accepted.clear()
            return False, "STALE_TELEMETRY"

        if max(timestamps) - min(timestamps) > 50_000_000:
            return False, "WAITING_FOR_SYNCHRONIZATION"

        sequences = {
            name: sample["sequence"]
            for name, sample in snapshot.items()
        }

        independent = all(
            sequences[name]
            > self.last_sequences.get(name, 0)
            for name in VARIABLES
        )

        if independent:

            self.last_sequences = sequences

            self.accepted.append({
                "timestamp_ns": now_ns,
                "samples": snapshot,
            })

        if len(self.accepted) >= self.required:

            self.reason = "STOP_TELEMETRY_CONFIRMED"

            return True, self.reason

        return False, "WAITING_FOR_NEW_OBSERVATION"

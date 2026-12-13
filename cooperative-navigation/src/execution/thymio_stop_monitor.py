"""V409.4 - Persistent stop telemetry monitoring.

Software-only component.
No physical motor access.
"""

import threading

from src.execution.thymio_telemetry import (
    MotorTelemetry,
    VARIABLES,
    signed16,
)

from src.execution.thymio_stop_confirmation import (
    StopConfirmation,
)


class StopMonitor:

    def __init__(self, after_ns):

        self.lock = threading.Lock()

        self.telemetry = MotorTelemetry()

        self.confirmation = StopConfirmation(
            self.telemetry,
            after_ns=after_ns,
            required_observations=2,
            timeout_ms=2000,
        )

        self.after_ns = after_ns
        self.last_received_ns = after_ns

        self.messages = 0
        self.anomalies = []

        self.result = (False, "WAITING")

    def ingest(self, values, received_ns):

        with self.lock:

            if self.confirmation.fault_latched:
                return self.result

            if (
                type(received_ns) is not int
                or received_ns <= self.last_received_ns
            ):

                self.result = self.confirmation.fail(
                    "INVALID_MESSAGE_TIMESTAMP"
                )

                return self.result

            self.last_received_ns = received_ns

            try:

                decoded = {
                    name: signed16(value)
                    for name, value in values.items()
                    if name in VARIABLES
                }

                if not decoded:
                    return self.result

                self.messages += 1

                for name, value in decoded.items():

                    if value != 0:

                        self.anomalies.append({
                            "variable": name,
                            "value": value,
                            "received_ns": received_ns,
                        })

                        self.result = self.confirmation.fail(
                            f"NONZERO_POST_STOP_VARIABLE:{name}"
                        )

                        return self.result

                self.telemetry.ingest(
                    decoded,
                    received_ns=received_ns,
                )

                self.result = self.confirmation.observe(
                    received_ns
                )

            except Exception as error:

                self.result = self.confirmation.fail(
                    f"TELEMETRY_ERROR:{error}"
                )

            return self.result

    def status(self, now_ns):

        with self.lock:

            if self.confirmation.fault_latched:
                return self.result

            self.result = self.confirmation.observe(
                now_ns
            )

            return self.result

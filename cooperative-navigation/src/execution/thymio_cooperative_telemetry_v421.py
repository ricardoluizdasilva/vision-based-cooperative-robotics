"""Reusable stop confirmation for cooperative trials."""

import time

from src.execution.thymio_telemetry_capture import (
    TelemetryCapture,
)


class CooperativeTelemetryCapture(TelemetryCapture):

    def __init__(self):

        super().__init__()

        self.confirmations = []
        self.fault_latched = False

    def confirm_stationary(self, after_ns, check):

        if self.fault_latched:
            raise RuntimeError("CAPTURE_FAULT_LATCHED")

        try:

            result = super().confirm_stationary(
                after_ns,
                check,
            )

            with self.bridge.lock:

                if self.bridge.error is not None:
                    raise RuntimeError(self.bridge.error)

                monitor = self.bridge.monitor

                if monitor is None:
                    raise RuntimeError("MONITOR_MISSING")

                confirmed, reason = monitor.status(
                    time.monotonic_ns()
                )

                if (
                    not confirmed
                    or monitor.confirmation.fault_latched
                ):
                    raise RuntimeError(reason)

                result["observations"] = list(
                    monitor.confirmation.accepted
                )

                result["anomalies"] = list(
                    monitor.anomalies
                )

                if result["anomalies"]:
                    raise RuntimeError(
                        "STOP_TELEMETRY_ANOMALIES"
                    )

                self.confirmations.append(result)

                # Retire only a successfully completed
                # confirmation. The next confirmation
                # will require entirely new observations.
                self.bridge.monitor = None

            return result

        except BaseException:

            self.fault_latched = True

            raise

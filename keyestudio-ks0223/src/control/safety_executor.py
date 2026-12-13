"""V404.11.4 - Integrated executor safety protections."""

import time

from src.control.guarded_executor import GuardedExecutor


class SafetyExecutor(GuardedExecutor):
    """Executor with mandatory power and safety supervision."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)

        self._power_monitor = None
        self._safety_supervisor = None
        self._safety_enabled = False
        self._permanent_fault = None
        self._last_safety_cycle = None

    MAX_POWER_AGE_MS = 250
    MAX_SAFETY_AGE_MS = 50

    def _permanent_fault_locked(self, reason):
        """Latch a fault that cannot be reset remotely."""

        if self._permanent_fault is None:
            self._permanent_fault = reason

        self._machine.fault(reason)
        self._signal_cancellation_locked()
        self._condition.notify_all()

    def power_fault(self, reason):
        """Receive a fault from the power monitor."""

        with self._condition:
            self._permanent_fault_locked(reason)

    def supervisor_fault(self):
        """Handle loss of the independent supervisor."""

        with self._condition:
            self._permanent_fault_locked("SAFETY_SUPERVISOR_UNAVAILABLE")

    def enable_safety(
        self,
        power_monitor,
        safety_supervisor,
    ):
        """Enable operation only with healthy protections."""

        with self._condition:
            if self._safety_enabled:
                raise RuntimeError("Safety already enabled")

            if self._permanent_fault is not None:
                raise RuntimeError("Permanent safety fault")

            if not super()._available_locked():
                raise RuntimeError("Executor supervision unavailable")

            self._power_monitor = power_monitor
            self._safety_supervisor = safety_supervisor

            self._safety_enabled = True

            if not self._check_protections_locked():
                raise RuntimeError("Safety protections unavailable")

    def _check_protections_locked(self):
        """Check all mandatory protection components."""

        if self._permanent_fault is not None:
            return False

        if not self._safety_enabled:
            return False

        if not self._supervision_valid_locked():
            return False

        power = self._power_monitor.status()

        if not power["healthy"] or not power["running"]:
            self._permanent_fault_locked(power["fault"] or "POWER_MONITOR_UNAVAILABLE")
            return False

        power_age = power["sample_age_ms"]

        if power_age is None or not 0 <= power_age < self.MAX_POWER_AGE_MS:
            self._permanent_fault_locked("POWER_SUPERVISION_TIMEOUT")
            return False

        supervisor = self._safety_supervisor.status()

        if not supervisor["running"]:
            self._permanent_fault_locked("SAFETY_SUPERVISOR_UNAVAILABLE")
            return False

        safety_age = (
            None
            if self._last_safety_cycle is None
            else (time.monotonic() - self._last_safety_cycle) * 1000
        )

        if safety_age is None or not 0 <= safety_age < self.MAX_SAFETY_AGE_MS:
            self._permanent_fault_locked("SAFETY_SUPERVISION_TIMEOUT")
            return False

        return True

    def watchdog_cycle(self):
        """Primary supervision also checks secondary freshness."""

        super().watchdog_cycle()

        with self._condition:
            if self._safety_enabled and not self._closing:
                self._check_protections_locked()

    def _available_locked(self):
        """Gate operational commands on safety protections."""

        if not super()._available_locked():
            return False

        return self._check_protections_locked()

    def check_safety(self):
        """Independent safety cycle.

        Never refreshes the primary watchdog timestamp.
        """

        with self._condition:
            if self._closing:
                return

            if self._last_safety_cycle is not None:
                age_ms = (time.monotonic() - self._last_safety_cycle) * 1000

                if not 0 <= age_ms < self.MAX_SAFETY_AGE_MS:
                    self._permanent_fault_locked("SAFETY_SUPERVISION_TIMEOUT")
                    return

            self._last_safety_cycle = time.monotonic()

            if self._last_supervision is not None:
                self._supervision_valid_locked()

            if self._safety_enabled:
                self._check_protections_locked()

            self._refresh_locked()

    def stop(self):
        """Identify explicit STOP cancellation."""

        with self._condition:
            previous = self._trace_cancel_source
            self._trace_cancel_source = "EXPLICIT_STOP"

            try:
                return super().stop()
            finally:
                self._trace_cancel_source = previous

    def disconnect(self):
        """Identify cancellation caused by connection loss."""

        with self._condition:
            previous = self._trace_cancel_source
            self._trace_cancel_source = "COMMUNICATION_LOST"

            try:
                return super().disconnect()
            finally:
                self._trace_cancel_source = previous

    def status(self):
        """Expose integrated safety diagnostics."""

        with self._condition:
            if self._safety_enabled:
                self._check_protections_locked()

            result = super().status()

            result.update(
                {
                    "safety_enabled": self._safety_enabled,
                    "permanent_fault": self._permanent_fault,
                }
            )

            if self._power_monitor is not None:
                result["power_monitor"] = self._power_monitor.status()

            if self._safety_supervisor is not None:
                result["safety_supervisor"] = self._safety_supervisor.status()

            return result


class SafetySupervisorAdapter:
    """Adapt the existing Watchdog to independent supervision."""

    def __init__(self, executor):
        self._executor = executor

    def supervise(self):
        self._executor.check_safety()

    def disconnect(self):
        self._executor.supervisor_fault()

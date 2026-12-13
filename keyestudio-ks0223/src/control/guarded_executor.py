"""V404.6.1 - Guarded local executor.

Require fresh watchdog supervision before accepting
movement authorization or recovery commands.

No direct GPIO operations.
"""

import math
import time

from src.control.executor import LocalExecutor


class GuardedExecutor(LocalExecutor):
    """Local executor with mandatory watchdog supervision."""

    DEFAULT_SUPERVISION_TIMEOUT = 0.05

    def __init__(
        self,
        motor_factory,
        clock=time.monotonic,
        watchdog_timeout=0.5,
        supervision_timeout=DEFAULT_SUPERVISION_TIMEOUT,
    ):
        super().__init__(
            motor_factory=motor_factory,
            clock=clock,
            watchdog_timeout=watchdog_timeout,
        )

        if (
            isinstance(supervision_timeout, bool)
            or not isinstance(supervision_timeout, (int, float))
            or not math.isfinite(supervision_timeout)
            or not 0 < supervision_timeout <= 0.05
        ):
            raise ValueError("Invalid supervision timeout")

        self._supervision_clock = clock

        self._supervision_timeout = supervision_timeout

        self._last_supervision = None
        self._watchdog_failed = False
        self._watchdog_error = None

    def _watchdog_fault_locked(self, reason):
        """Latch a permanent supervision fault."""

        if not self._watchdog_failed:
            self._watchdog_error = reason

        self._watchdog_failed = True

        self._machine.fault(reason)

        self._signal_cancellation_locked()

        self._condition.notify_all()

    def watchdog_unavailable(self):
        """Handle watchdog termination or failure."""

        with self._condition:
            self._watchdog_fault_locked("WATCHDOG_UNAVAILABLE")

    def _supervision_valid_locked(self):
        """Verify supervision freshness."""

        if self._watchdog_failed:
            return False

        if self._last_supervision is None:
            return False

        age = self._supervision_clock() - self._last_supervision

        if not 0 <= age < self._supervision_timeout:
            self._watchdog_fault_locked("SUPERVISION_TIMEOUT")
            return False

        return True

    def watchdog_cycle(self):
        """Execute one authorized supervision cycle."""

        with self._condition:
            if self._watchdog_failed:
                return

            if not self._ready or self._closing or self._hardware_fault:
                raise RuntimeError("Executor unavailable for supervision")

            if self._last_supervision is not None:
                if not self._supervision_valid_locked():
                    return

            self._refresh_locked()

            self._last_supervision = self._supervision_clock()

    def _available_locked(self):
        """Require both hardware and supervision readiness."""

        if not super()._available_locked():
            return False

        return self._supervision_valid_locked()

    def stop(self):
        """Allow stop even when supervision is unavailable."""

        with self._condition:
            if not super()._available_locked():
                return False

            self._machine.stop()
            self._machine.stop_pending = True

            self._signal_cancellation_locked()

            self._condition.notify_all()

            return True

    def status(self):
        """Return state and supervision diagnostics."""

        with self._condition:
            valid = self._supervision_valid_locked()

            result = super().status()

            age_ms = None

            if self._last_supervision is not None:
                age_ms = round(
                    (self._supervision_clock() - self._last_supervision) * 1000,
                    3,
                )

            result.update(
                {
                    "supervision_valid": valid,
                    "supervision_age_ms": age_ms,
                    "watchdog_failed": self._watchdog_failed,
                    "watchdog_error": self._watchdog_error,
                }
            )

            return result


class WatchdogAdapter:
    """Connect periodic watchdog to guarded supervision."""

    def __init__(self, executor):
        self._executor = executor

    def supervise(self):
        self._executor.watchdog_cycle()

    def disconnect(self):
        self._executor.watchdog_unavailable()

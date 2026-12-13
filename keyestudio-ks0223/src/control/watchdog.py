"""V404.5 - Periodic executor watchdog.

Independent supervision thread.
No direct access to GPIO or physical motors.
"""

import math
import threading
import time


class Watchdog:
    """Periodically supervise the local executor."""

    DEFAULT_INTERVAL_S = 0.01

    def __init__(
        self,
        executor,
        interval_s=DEFAULT_INTERVAL_S,
    ):
        if (
            isinstance(interval_s, bool)
            or not isinstance(interval_s, (int, float))
            or not math.isfinite(interval_s)
            or interval_s <= 0
            or interval_s > 0.01
        ):
            raise ValueError("Invalid watchdog supervision interval")

        self._executor = executor
        self._interval = interval_s

        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._started_event = threading.Event()

        self._thread = None
        self._running = False
        self._started = False

        self._cycles = 0
        self._overruns = 0
        self._max_cycle_ms = 0.0

        self._last_error = None

    # ==================================================
    # LIFECYCLE
    # ==================================================

    def start(self, timeout=2):
        """Start periodic supervision."""

        with self._lock:
            if self._started:
                raise RuntimeError("Watchdog cannot be restarted")

            self._started = True

            self._thread = threading.Thread(
                target=self._run,
                name="keyestudio-watchdog",
            )

            self._thread.start()

        if not self._started_event.wait(timeout):
            self._stop_event.set()
            self._executor.disconnect()

            raise RuntimeError("Watchdog startup timeout")

        status = self.status()

        if not status["running"]:
            raise RuntimeError(status["last_error"] or "Watchdog startup failed")

    def stop(self, timeout=2):
        """Request safe disconnection and terminate supervision."""

        # Stopping supervision must revoke
        # movement authorization.
        try:
            self._executor.disconnect()

        finally:
            self._stop_event.set()

        with self._lock:
            thread = self._thread

        if thread is not None:
            thread.join(timeout=timeout)

            if thread.is_alive():
                raise RuntimeError("Watchdog thread did not terminate")

    # ==================================================
    # SUPERVISION LOOP
    # ==================================================

    def _run(self):
        """Run periodic deadline supervision."""

        with self._lock:
            self._running = True

        self._started_event.set()

        try:
            while not self._stop_event.is_set():
                cycle_start = time.monotonic()

                # The executor serializes access
                # to its state machine.
                self._executor.supervise()

                elapsed = time.monotonic() - cycle_start

                elapsed_ms = elapsed * 1000

                with self._lock:
                    self._cycles += 1

                    self._max_cycle_ms = max(
                        self._max_cycle_ms,
                        elapsed_ms,
                    )

                    if elapsed > self._interval:
                        self._overruns += 1

                remaining = max(
                    0,
                    self._interval - elapsed,
                )

                self._stop_event.wait(remaining)

        except BaseException as exc:
            with self._lock:
                self._last_error = f"{type(exc).__name__}: {exc}"

            # Fail closed when supervision fails.
            try:
                self._executor.disconnect()

            except BaseException as stop_exc:
                with self._lock:
                    self._last_error += "; disconnect failed: " + str(stop_exc)

        finally:
            with self._lock:
                self._running = False

            self._stop_event.set()

    # ==================================================
    # DIAGNOSTICS
    # ==================================================

    def status(self):
        """Return watchdog diagnostics."""

        with self._lock:
            return {
                "running": self._running,
                "interval_ms": (self._interval * 1000),
                "cycles": self._cycles,
                "overruns": self._overruns,
                "max_cycle_ms": (self._max_cycle_ms),
                "last_error": self._last_error,
            }

    # ==================================================
    # CONTEXT MANAGER
    # ==================================================

    def __enter__(self):
        self.start()
        return self

    def __exit__(
        self,
        exc_type,
        exc_value,
        traceback,
    ):
        self.stop()
        return False

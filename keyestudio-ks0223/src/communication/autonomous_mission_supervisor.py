"""V420.4.2.2.2 - Independent mission supervision.

Diagnostic and simulated integration only.
Physical movement remains disabled.
"""

import math
import threading
import time

from src.communication.autonomous_mission_safety_guard import (
    AutonomousMissionSafetyGuard,
)


class AutonomousMissionSupervisor:

    def __init__(
        self,
        guard,
        *,
        interval_s=0.02,
        heartbeat_timeout_s=0.5,
        clock=time.monotonic,
    ):

        if type(guard) is not AutonomousMissionSafetyGuard:
            raise TypeError("SAFETY_GUARD_REQUIRED")

        if (
            not math.isfinite(interval_s)
            or not math.isfinite(heartbeat_timeout_s)
            or not 0 < interval_s < heartbeat_timeout_s
            or heartbeat_timeout_s > 0.5
        ):
            raise ValueError("INVALID_SUPERVISION_TIMING")

        self.guard = guard
        self.authorization = guard.authorization

        self.interval_s = interval_s
        self.heartbeat_timeout_s = heartbeat_timeout_s
        self.clock = clock

        self.lock = self.authorization.lock
        self.stop_event = threading.Event()

        self.thread = None
        self.running = False
        self.last_heartbeat = None
        self.cycles = 0
        self.fault_reason = None

    def _latch_failure_locked(self, reason):
        """Latch the canonical fault before releasing the model lock."""

        _, reason = self.authorization.fail(str(reason))

        self.fault_reason = reason
        self.running = False
        self.stop_event.set()

        return reason

    def fail(self, reason):

        with self.lock:
            reason = self._latch_failure_locked(reason)

        self.guard.abort(reason)

        return False

    def heartbeat(self):

        failure = None

        with self.lock:

            if self.authorization.completed:
                return False

            if not self.running or self.stop_event.is_set():
                return False

            now = self.clock()

            if not math.isfinite(now):
                failure = "INVALID_CLOCK"

            elif now < self.last_heartbeat:
                failure = "CLOCK_REGRESSION"

            elif (
                now - self.last_heartbeat
                >= self.heartbeat_timeout_s
            ):
                failure = "COMMUNICATION_TIMEOUT"

            else:
                self.last_heartbeat = now
                return True

            failure = self._latch_failure_locked(failure)

        self.guard.abort(failure)

        return False

    def communication_valid(self):

        with self.lock:

            if not self.running or self.stop_event.is_set():
                return False

            now = self.clock()

            if not math.isfinite(now):
                return False

            age = now - self.last_heartbeat

            return 0 <= age < self.heartbeat_timeout_s

    def tick(self):

        if self.stop_event.is_set():
            return False

        accepted, reason = (
            self.authorization.check_deadlines()
        )

        if not accepted:
            return self.fail(
                self.authorization.fault_reason
                or reason
            )

        state = self.guard.inspect()

        if state["fault_reason"] is not None:
            return self.fail(state["fault_reason"])

        if state["executor"]["healthy"] is not True:
            return self.fail("EXECUTOR_UNHEALTHY")

        with self.lock:

            if self.stop_event.is_set():
                return False

            model = self.authorization.status()

            if model["fault_reason"] is not None:

                failure = self._latch_failure_locked(
                    model["fault_reason"]
                )

            elif model["completed"]:

                self.running = False
                self.stop_event.set()

                return False

            elif not self.communication_valid():

                failure = self._latch_failure_locked(
                    "COMMUNICATION_TIMEOUT"
                )

            else:

                self.cycles += 1

                return True

        self.guard.abort(failure)

        return False

    def run(self):

        try:
            while not self.stop_event.is_set():

                if not self.tick():
                    break

                self.stop_event.wait(self.interval_s)

        except Exception:
            self.fail("SUPERVISION_EXCEPTION")
        finally:
            with self.lock:
                self.running = False
                self.stop_event.set()

    def start(self):

        with self.lock:

            if self.thread is not None or self.stop_event.is_set():
                raise RuntimeError(
                    "SUPERVISOR_RESTART_FORBIDDEN"
                )

            now = self.clock()

            if not math.isfinite(now):
                raise RuntimeError("INVALID_CLOCK")

            self.last_heartbeat = now
            self.running = True

            self.thread = threading.Thread(
                target=self.run,
                name="autonomous-mission-supervisor",
                daemon=False,
            )

            try:
                self.thread.start()
            except Exception:
                self.running = False
                self.stop_event.set()
                raise

    def stop(self):

        with self.lock:
            self.running = False
            self.stop_event.set()
            thread = self.thread

        model = self.authorization.status()

        if not model["completed"]:
            self.fail(
                model["fault_reason"]
                or "SUPERVISOR_STOPPED"
            )

        if (
            thread is not None
            and thread is not threading.current_thread()
        ):
            thread.join(timeout=2.0)

            if thread.is_alive():
                self.fail("SUPERVISOR_SHUTDOWN_TIMEOUT")
                raise RuntimeError(
                    "SUPERVISOR_SHUTDOWN_TIMEOUT"
                )

    def status(self):

        with self.lock:

            return {
                "version": "V420.4.4.7b.3",
                "running": self.running,
                "cycles": self.cycles,
                "interval_ms": self.interval_s * 1000,
                "heartbeat_timeout_ms": (
                    self.heartbeat_timeout_s * 1000
                ),
                "communication_valid": (
                    self.communication_valid()
                ),
                "fault_reason": self.fault_reason,
                "physical_motion_enabled": False,
                "navigation_authorized": False,
            }

"""V404.4 - Local robot executor.

Thread-safe command interface.
Single worker owns the motor controller.
Cooperative movement cancellation.

Periodic watchdog integration is implemented separately.
"""

import json
import logging
import math
import threading
import time
from dataclasses import dataclass

from src.control.states import RobotStateMachine
from src.movement_trace import MovementTrace

logger = logging.getLogger("MovementTrace")


@dataclass(frozen=True)
class Movement:
    """Immutable movement request."""

    left: float
    right: float
    duration_ms: int


class LocalExecutor:
    """Coordinate state transitions and motor operations."""

    MAX_DUTY = 30
    MAX_DURATION_MS = 200

    def __init__(
        self,
        motor_factory,
        clock=time.monotonic,
        watchdog_timeout=0.5,
    ):
        self._motor_factory = motor_factory

        self._machine = RobotStateMachine(
            clock=clock,
            watchdog_timeout=watchdog_timeout,
            max_move_duration=(self.MAX_DURATION_MS / 1000),
        )

        self._condition = threading.Condition()

        self._worker = None
        self._started = False
        self._ready = False
        self._closing = False
        self._hardware_fault = False

        self._job = None
        self._cancel_event = None
        self._trace_cancel_source = None

        self._last_error = None

    # ==================================================
    # LIFECYCLE
    # ==================================================

    def start(self, timeout=5):
        """Start the single motor-owner thread."""

        with self._condition:
            if self._started:
                raise RuntimeError("Executor already started")

            if self._closing:
                raise RuntimeError("Executor already closed")

            self._started = True

            self._worker = threading.Thread(
                target=self._worker_loop,
                name="keyestudio-motor-worker",
            )

            self._worker.start()

            completed = self._condition.wait_for(
                lambda: self._ready or self._hardware_fault,
                timeout=timeout,
            )

            if not completed or not self._ready:
                self._closing = True

                self._machine.fault("EXECUTOR_START_FAILED")

                self._signal_cancellation_locked()

                self._condition.notify_all()

                raise RuntimeError(self._last_error or "Executor startup failed")

    def close(self, timeout=5):
        """Request shutdown and wait for worker exit."""

        with self._condition:
            self._closing = True

            self._machine.fault("EXECUTOR_SHUTDOWN")

            self._signal_cancellation_locked()

            self._condition.notify_all()

            worker = self._worker

        if worker is not None:
            worker.join(timeout=timeout)

            if worker.is_alive():
                raise RuntimeError("Motor worker did not terminate")

        if self._hardware_fault:
            raise RuntimeError(self._last_error or "Motor hardware fault")

    # ==================================================
    # INTERNAL STATE SUPERVISION
    # ==================================================

    def _available_locked(self):
        return self._ready and not self._closing and not self._hardware_fault

    def _signal_cancellation_locked(self):
        if self._cancel_event is not None:
            event = self._cancel_event

            reason = (
                self._trace_cancel_source
                or self._machine.fault_reason
                or "SUPERVISION_OR_DEADLINE"
            )

            if isinstance(event, MovementTrace):
                event.request_cancel(reason)
            else:
                event.set()

    def _refresh_locked(self):
        """Evaluate state and propagate stop requests."""

        self._machine.tick()

        if self._machine.stop_requested:
            self._signal_cancellation_locked()

        self._condition.notify_all()

    def supervise(self):
        """Evaluate deadlines explicitly."""

        with self._condition:
            self._refresh_locked()

    def _hardware_failure_locked(self, exc):
        """Latch a non-recoverable executor fault."""

        self._hardware_fault = True
        self._ready = False
        self._last_error = str(exc)

        self._machine.fault("MOTOR_CONTROLLER_FAILURE")

        self._signal_cancellation_locked()

        self._condition.notify_all()

    # ==================================================
    # COMMAND INTERFACE
    # ==================================================

    def heartbeat(self):
        with self._condition:
            if not self._available_locked():
                return False

            accepted = self._machine.heartbeat()

            self._refresh_locked()

            return accepted

    def arm(self):
        with self._condition:
            if not self._available_locked():
                return False

            self._refresh_locked()

            return self._machine.arm()

    def disarm(self):
        with self._condition:
            if not self._available_locked():
                return False

            self._refresh_locked()

            return self._machine.disarm()

    @classmethod
    def _valid_speed(cls, speed):
        return (
            isinstance(speed, (int, float))
            and not isinstance(speed, bool)
            and -cls.MAX_DUTY <= speed <= cls.MAX_DUTY
            and math.isfinite(speed)
        )

    def move(self, left, right, duration_ms=200):
        """Accept one movement without blocking the caller."""

        with self._condition:
            if not self._available_locked():
                return False

            self._refresh_locked()

            if not self._valid_speed(left):
                return False

            if not self._valid_speed(right):
                return False

            if type(duration_ms) is not int or not (
                1 <= duration_ms <= self.MAX_DURATION_MS
            ):
                return False

            if self._job is not None:
                return False

            if not self._machine.move(duration_ms / 1000):
                return False

            self._cancel_event = MovementTrace(
                left,
                right,
                duration_ms,
            )

            self._job = Movement(
                left=left,
                right=right,
                duration_ms=duration_ms,
            )

            self._condition.notify_all()

            return True

    def stop(self):
        """Request motor stop without waiting for completion."""

        with self._condition:
            if not self._available_locked():
                return False

            self._machine.stop()

            # An idle STOP must also be processed
            # by the motor-owner thread.
            self._machine.stop_pending = True

            self._signal_cancellation_locked()

            self._condition.notify_all()

            return True

    def disconnect(self):
        """Latch communication loss."""

        with self._condition:
            self._machine.disconnect()

            self._signal_cancellation_locked()

            self._condition.notify_all()

    def reset(self):
        """Recover from a communication or watchdog fault."""

        with self._condition:
            if not self._available_locked():
                return False

            self._refresh_locked()

            if self._job is not None:
                return False

            return self._machine.reset()

    def status(self):
        """Return a consistent state snapshot."""

        with self._condition:
            self._refresh_locked()

            result = self._machine.snapshot()

            result.update(
                {
                    "executor_ready": (self._available_locked()),
                    "hardware_fault": (self._hardware_fault),
                    "last_error": self._last_error,
                }
            )

            return result

    # ==================================================
    # MOTOR-OWNER THREAD
    # ==================================================

    def _worker_loop(self):
        """Own all motor initialization and operations."""

        controller = None

        try:
            controller = self._motor_factory()

            controller.initialize()

            with self._condition:
                self._ready = not self._closing

                self._condition.notify_all()

            while True:
                with self._condition:
                    self._condition.wait_for(
                        lambda: (
                            self._closing
                            or self._job is not None
                            or self._machine.stop_pending
                        )
                    )

                    if self._closing:
                        break

                    self._refresh_locked()

                    job = self._job
                    event = self._cancel_event

                # GPIO operations occur outside
                # the state lock.
                #
                # This allows other threads to
                # request cancellation.

                if job is not None:
                    if not event.is_set():
                        completed = controller.move(
                            job.left,
                            job.right,
                            job.duration_ms,
                            cancel_event=event,
                        )

                        if not completed and not event.is_set():
                            raise RuntimeError("Unexpected movement abort")

                # Explicit stop request in both
                # movement and idle-stop paths.
                controller.stop()

                with self._condition:
                    self._job = None
                    self._cancel_event = None

                    self._machine.confirm_stopped()

                    if isinstance(event, MovementTrace):
                        event.stop_confirmed_ns = time.monotonic_ns()

                    self._condition.notify_all()

                if isinstance(event, MovementTrace):
                    logger.info(
                        "MOVEMENT_TRACE %s",
                        json.dumps(
                            event.report(),
                            separators=(",", ":"),
                        ),
                    )

        except BaseException as exc:
            with self._condition:
                self._hardware_failure_locked(exc)

        finally:
            if controller is not None:
                try:
                    controller.close()

                except BaseException as exc:
                    with self._condition:
                        self._hardware_failure_locked(exc)

            with self._condition:
                self._ready = False

                self._job = None
                self._cancel_event = None

                if not self._hardware_fault:
                    self._machine.confirm_stopped()

                self._condition.notify_all()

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
        self.close()

        return False

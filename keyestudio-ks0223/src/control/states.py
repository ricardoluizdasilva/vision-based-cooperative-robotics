"""V404.3 - Robot state machine.

Pure control logic.
No GPIO, networking or physical motor operations.

All calls must be serialized by the local executor.
"""

import math
import time
from enum import Enum


class State(Enum):
    """Robot operational states."""

    DISARMED = "DISARMED"
    READY = "READY"
    MOVING = "MOVING"
    FAULT = "FAULT"


class RobotStateMachine:
    """Manage robot authorization and safety transitions."""

    def __init__(
        self,
        clock=time.monotonic,
        watchdog_timeout=0.5,
        max_move_duration=0.2,
    ):
        for value in (watchdog_timeout, max_move_duration):
            if (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
                or value <= 0
            ):
                raise ValueError("Invalid timing configuration")

        self.clock = clock
        self.watchdog_timeout = watchdog_timeout
        self.max_move_duration = max_move_duration

        self.state = State.DISARMED

        self.last_heartbeat = None
        self.move_deadline = None

        self.stop_requested = False
        self.stop_pending = False

        self.fault_reason = None

    def heartbeat_valid(self):
        """Check whether the latest heartbeat is fresh."""

        if self.last_heartbeat is None:
            return False

        age = self.clock() - self.last_heartbeat

        return 0 <= age < self.watchdog_timeout

    def heartbeat(self):
        """Register heartbeat without hiding a timeout."""

        self.tick()

        self.last_heartbeat = self.clock()

        return self.state != State.FAULT

    def arm(self):
        """Authorize future movements."""

        self.tick()

        if self.state != State.DISARMED:
            return False

        if self.stop_pending:
            return False

        if not self.heartbeat_valid():
            return False

        self.stop_requested = False

        self.state = State.READY

        return True

    def disarm(self):
        """Disable movement authorization."""

        self.tick()

        if self.state == State.FAULT:
            return False

        if self.stop_pending:
            return False

        if self.state == State.MOVING:
            return False

        self.state = State.DISARMED
        self.last_heartbeat = None

        return True

    def move(self, duration):
        """Authorize one bounded movement.

        Duration is expressed in seconds.
        """

        self.tick()

        if self.state != State.READY:
            return False

        if self.stop_pending:
            return False

        if not self.heartbeat_valid():
            return False

        if (
            isinstance(duration, bool)
            or not isinstance(duration, (int, float))
            or not math.isfinite(duration)
            or not 0 < duration <= self.max_move_duration
        ):
            return False

        self.move_deadline = self.clock() + duration

        self.stop_requested = False
        self.stop_pending = True

        self.state = State.MOVING

        return True

    def stop(self):
        """Request stop without claiming physical completion."""

        self.tick()

        self.stop_requested = True

        return True

    def confirm_stopped(self):
        """Confirm that executor stop operations completed."""

        self.tick()

        self.stop_pending = False
        self.stop_requested = False

        self.move_deadline = None

        if self.state == State.MOVING:
            self.state = State.READY

        # A stop confirmation must never clear FAULT.
        return True

    def fault(self, reason):
        """Latch a fault and request motor stop."""

        if self.state != State.FAULT:
            self.fault_reason = reason

        self.state = State.FAULT
        self.stop_requested = True
        self.stop_pending = True

        self.move_deadline = None

    def disconnect(self):
        """Handle communication loss."""

        self.last_heartbeat = None

        self.fault("COMMUNICATION_LOST")

    def reset(self):
        """Recover from a fault after stop confirmation."""

        if self.state != State.FAULT:
            return False

        if self.stop_pending:
            return False

        self.state = State.DISARMED

        self.last_heartbeat = None
        self.move_deadline = None

        self.stop_requested = False
        self.fault_reason = None

        return True

    def tick(self):
        """Evaluate heartbeat and movement deadlines."""

        now = self.clock()

        if self.state in (State.READY, State.MOVING):
            if not self.heartbeat_valid():
                self.fault("WATCHDOG_TIMEOUT")
                return

        if (
            self.state == State.MOVING
            and self.move_deadline is not None
            and now >= self.move_deadline
        ):
            self.stop_requested = True

    def snapshot(self):
        """Return serializable state information."""

        self.tick()

        heartbeat_age_ms = None

        if self.last_heartbeat is not None:
            heartbeat_age_ms = round(
                (self.clock() - self.last_heartbeat) * 1000,
                3,
            )

        return {
            "state": self.state.value,
            "heartbeat_valid": self.heartbeat_valid(),
            "heartbeat_age_ms": heartbeat_age_ms,
            "stop_requested": self.stop_requested,
            "stop_pending": self.stop_pending,
            "fault_reason": self.fault_reason,
        }

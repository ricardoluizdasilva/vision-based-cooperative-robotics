"""V418.8.1 - Supervised navigation authorization model.

Standalone authorization model.
No network, GPIO or motor access.
"""

import threading
import time
import math


class NavigationAuthorization:

    ACTIONS = (
        "FORWARD",
        "TURN_LEFT",
        "TURN_RIGHT",
    )

    def __init__(
        self,
        clock=time.monotonic,
        *,
        maximum_pulses=100,
    ):

        if (
            type(maximum_pulses) is not int
            or not 1 <= maximum_pulses <= 100
        ):
            raise ValueError("INVALID_PULSE_LIMIT")

        self.maximum_pulses = maximum_pulses

        self.clock = clock
        self.lock = threading.RLock()

        self.index = 0
        self.pending = None
        self.active = None
        self.terminal = False
        self.used_ids = set()
        self.fault_reason = None

    def fail(self, reason):

        with self.lock:

            self.terminal = True
            self.pending = None

            if self.fault_reason is None:
                self.fault_reason = reason

            return False, reason

    def authorize(
        self,
        command_id,
        action,
        *,
        operator_confirmed,
        ttl_s=2.0,
    ):

        with self.lock:

            if self.terminal:
                return False, "SESSION_TERMINAL"

            if self.pending is not None:
                return self.fail(
                    "AUTHORIZATION_ALREADY_PENDING"
                )

            if self.active is not None:
                return self.fail(
                    "PREVIOUS_STOP_UNCONFIRMED"
                )

            if self.index >= self.maximum_pulses:
                return self.fail("PULSE_LIMIT_REACHED")

            if operator_confirmed is not True:
                return self.fail("LOCAL_AUTHORIZATION_DENIED")

            if (
                not isinstance(command_id, str)
                or not command_id.strip()
                or len(command_id) > 128
                or command_id in self.used_ids
            ):
                return self.fail("INVALID_COMMAND_ID")

            if action not in self.ACTIONS:
                return self.fail("UNEXPECTED_ACTION")

            if (
                type(ttl_s) not in (int, float)
                or not math.isfinite(ttl_s)
                or not 0 < ttl_s <= 2.0
            ):
                return self.fail("INVALID_AUTHORIZATION_TTL")

            self.pending = {
                "command_id": command_id,
                "action": action,
                "expires_at": self.clock() + ttl_s,
            }

            return True, "LOCAL_AUTHORIZATION_CREATED"

    def consume(self, command_id, action):

        with self.lock:

            if self.terminal:
                return False, "SESSION_TERMINAL"

            if self.pending is None:
                return self.fail("NO_LOCAL_AUTHORIZATION")

            if self.clock() >= self.pending["expires_at"]:
                return self.fail("AUTHORIZATION_EXPIRED")

            if (
                command_id != self.pending["command_id"]
                or action != self.pending["action"]
            ):
                return self.fail("AUTHORIZATION_MISMATCH")

            self.used_ids.add(command_id)
            self.active = command_id
            self.pending = None

            return True, "AUTHORIZATION_CONSUMED"

    def confirm_stop(
        self,
        command_id,
        *,
        software_stopped,
        operator_stopped,
    ):

        with self.lock:

            if self.terminal:
                return False, "SESSION_TERMINAL"

            if (
                self.active is None
                or self.active != command_id
            ):
                return self.fail("COMMAND_SEQUENCE_MISMATCH")

            if software_stopped is not True:
                return self.fail("SOFTWARE_STOP_UNCONFIRMED")

            if operator_stopped is not True:
                return self.fail("OPERATOR_STOP_UNCONFIRMED")

            self.active = None
            self.index += 1

            if self.index == self.maximum_pulses:
                self.terminal = True

            return True, "STOP_CONFIRMED"

    def complete(self):

        with self.lock:

            if self.terminal:
                return False, "SESSION_TERMINAL"

            if self.pending is not None:
                return self.fail(
                    "PENDING_AUTHORIZATION"
                )

            if self.active is not None:
                return self.fail(
                    "ACTIVE_MOVEMENT"
                )

            self.terminal = True

            return True, "MISSION_COMPLETED"

    def disconnect(self):

        return self.fail("COMMUNICATION_LOST")

    def status(self):

        with self.lock:

            return {
                "mode": "NAVIGATION_AUTHORIZATION_MODEL_ONLY",
                "completed_pulses": self.index,
                "maximum_pulses": self.maximum_pulses,
                "authorization_pending": (
                    self.pending is not None
                ),
                "active_command": self.active,
                "terminal": self.terminal,
                "fault_reason": self.fault_reason,
                "physical_motion_enabled": False,
                "navigation_authorized": False,
            }

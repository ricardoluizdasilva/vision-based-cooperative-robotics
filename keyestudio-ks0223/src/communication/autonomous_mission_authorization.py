"""V420.4.2.1 - Autonomous mission authorization model.

Offline policy model only.
No network, GPIO or physical actuator access.
"""

import math
import threading
import time


class AutonomousMissionAuthorization:

    LOCAL_AUTHORIZATION_TIMEOUT_S = 30.0
    ACTION_VERIFICATION_TIMEOUT_S = 2.0

    ACTIONS = frozenset({
        "FORWARD",
        "TURN_LEFT",
        "TURN_RIGHT",
    })

    def __init__(
        self,
        *,
        maximum_pulses=10,
        mission_timeout_s=60.0,
        clock=time.monotonic,
    ):

        if (
            type(maximum_pulses) is not int
            or not 1 <= maximum_pulses <= 100
        ):
            raise ValueError("INVALID_PULSE_LIMIT")

        if (
            type(mission_timeout_s) not in (int, float)
            or not math.isfinite(mission_timeout_s)
            or not 0 < mission_timeout_s <= 60
        ):
            raise ValueError("INVALID_MISSION_TIMEOUT")

        self.clock = clock
        self.last_clock = None
        self.lock = threading.RLock()

        self.maximum_pulses = maximum_pulses
        self.mission_timeout_s = mission_timeout_s

        self.mission_id = None
        self.expires_at = None
        self.local_authorization_expires_at = None
        self.active_verification_expires_at = None
        self.completed_pulses = 0

        self.pending = None
        self.active = None
        self.active_action = None
        self.revoked_command = None
        self.post_completion_fault_reason = None
        self.used_ids = set()

        self.terminal = False
        self.completed = False
        self.fault_reason = None

    @staticmethod
    def valid_id(value):

        return (
            isinstance(value, str)
            and bool(value.strip())
            and len(value) <= 128
        )

    def fail(self, reason):

        with self.lock:

            if self.completed:

                if self.post_completion_fault_reason is None:
                    self.post_completion_fault_reason = reason

                return False, self.post_completion_fault_reason

            self.terminal = True
            self.pending = None
            self.local_authorization_expires_at = None
            self.active_verification_expires_at = None

            if self.active is not None:
                self.revoked_command = self.active

            self.active = None
            self.active_action = None

            if self.fault_reason is None:
                self.fault_reason = reason

            return False, self.fault_reason

    def _read_clock(self):
        """Read a valid non-regressive clock under the model lock."""

        with self.lock:
            try:
                now = self.clock()
                valid = (
                    type(now) in (int, float)
                    and math.isfinite(now)
                )
            except Exception:
                self.fail("INVALID_CLOCK")
                return None

            if not valid:
                self.fail("INVALID_CLOCK")
                return None

            if (
                self.last_clock is not None
                and now < self.last_clock
            ):
                self.fail("CLOCK_REGRESSION")
                return None

            self.last_clock = now

            return now

    def register_local_authorization(self):

        with self.lock:

            if self.terminal:
                return False, "SESSION_TERMINAL"

            if self.mission_id is not None:
                return self.fail("MISSION_ALREADY_STARTED")

            if self.local_authorization_expires_at is not None:
                return self.fail(
                    "LOCAL_AUTHORIZATION_ALREADY_USED"
                )

            now = self._read_clock()

            if now is None:
                return False, self.fault_reason

            deadline = now + self.LOCAL_AUTHORIZATION_TIMEOUT_S

            if not math.isfinite(deadline) or deadline <= now:
                return self.fail("INVALID_CLOCK")

            self.local_authorization_expires_at = deadline

            return True, "LOCAL_AUTHORIZATION_REGISTERED"

    def start(
        self,
        mission_id,
        *,
        operator_confirmed,
        healthy,
        disarmed,
    ):

        with self.lock:

            if self.terminal:
                return False, "SESSION_TERMINAL"

            if self.mission_id is not None:
                return self.fail("MISSION_ALREADY_STARTED")

            if operator_confirmed is not True:
                return self.fail("LOCAL_AUTHORIZATION_DENIED")

            if healthy is not True or disarmed is not True:
                return self.fail("UNSAFE_INITIAL_STATE")

            if not self.valid_id(mission_id):
                return self.fail("INVALID_MISSION_ID")

            now = self._read_clock()

            if now is None:
                return False, self.fault_reason

            if (
                self.local_authorization_expires_at is not None
                and now >= self.local_authorization_expires_at
            ):
                return self.fail("LOCAL_AUTHORIZATION_EXPIRED")

            expires_at = now + self.mission_timeout_s

            if not math.isfinite(expires_at):
                return self.fail("INVALID_CLOCK")

            self.mission_id = mission_id
            self.expires_at = expires_at
            self.local_authorization_expires_at = None

            return True, "MISSION_AUTHORIZED_IN_MODEL"

    def check_session(self, mission_id):

        with self.lock:

            if self.terminal:
                return False, "SESSION_TERMINAL"

            if self.mission_id is None:
                return self.fail("MISSION_NOT_STARTED")

            if mission_id != self.mission_id:
                return self.fail("MISSION_ID_MISMATCH")

            now = self._read_clock()

            if now is None:
                return False, self.fault_reason

            if now >= self.expires_at:
                return self.fail("MISSION_EXPIRED")

            return True, "SESSION_VALID"

    def authorize(
        self,
        mission_id,
        command_id,
        action,
        *,
        healthy,
        disarmed,
        perception_valid,
        ttl_s=0.5,
    ):

        with self.lock:

            accepted, reason = self.check_session(
                mission_id
            )

            if not accepted:
                return False, reason

            if self.pending is not None:
                return self.fail("AUTHORIZATION_PENDING")

            if self.active is not None:
                return self.fail("PREVIOUS_STOP_UNCONFIRMED")

            if self.completed_pulses >= self.maximum_pulses:
                return self.fail("PULSE_LIMIT_REACHED")

            if not (
                healthy is True
                and disarmed is True
                and perception_valid is True
            ):
                return self.fail("UNSAFE_AUTHORIZATION_STATE")

            if (
                not self.valid_id(command_id)
                or command_id in self.used_ids
            ):
                return self.fail("INVALID_COMMAND_ID")

            if action not in self.ACTIONS:
                return self.fail("INVALID_ACTION")

            if (
                type(ttl_s) not in (int, float)
                or not math.isfinite(ttl_s)
                or not 0 < ttl_s <= 0.5
            ):
                return self.fail("INVALID_AUTHORIZATION_TTL")

            now = self._read_clock()

            if now is None:
                return False, self.fault_reason

            if now >= self.expires_at:
                return self.fail("MISSION_EXPIRED")

            self.pending = {
                "command_id": command_id,
                "action": action,
                "expires_at": min(
                    now + ttl_s,
                    self.expires_at,
                ),
            }

            return True, "ACTION_AUTHORIZED_IN_MODEL"

    def consume(
        self,
        mission_id,
        command_id,
        action,
        *,
        healthy,
        disarmed,
        perception_valid,
    ):

        with self.lock:

            accepted, reason = self.check_session(
                mission_id
            )

            if not accepted:
                return False, reason

            if not (
                healthy is True
                and disarmed is True
                and perception_valid is True
            ):
                return self.fail("UNSAFE_CONSUMPTION_STATE")

            if self.pending is None:
                return self.fail("NO_ACTION_AUTHORIZATION")

            now = self._read_clock()

            if now is None:
                return False, self.fault_reason

            if now >= self.expires_at:
                return self.fail("MISSION_EXPIRED")

            if now >= self.pending["expires_at"]:
                return self.fail("ACTION_AUTHORIZATION_EXPIRED")

            if (
                command_id != self.pending["command_id"]
                or action != self.pending["action"]
            ):
                return self.fail("AUTHORIZATION_MISMATCH")

            verification_deadline = min(
                now + self.ACTION_VERIFICATION_TIMEOUT_S,
                self.expires_at,
            )

            if verification_deadline <= now:
                return self.fail("ACTION_VERIFICATION_EXPIRED")

            self.used_ids.add(command_id)
            self.active = command_id
            self.active_action = action
            self.active_verification_expires_at = (
                verification_deadline
            )
            self.pending = None

            return True, "AUTHORIZATION_CONSUMED"

    def confirm_stop(
        self,
        mission_id,
        command_id,
        *,
        healthy,
        software_stopped,
        disarmed,
        visual_stop_verified,
    ):

        with self.lock:

            accepted, reason = self.check_session(
                mission_id
            )

            if not accepted:
                return False, reason

            if (
                self.active is None
                or command_id != self.active
            ):
                return self.fail("COMMAND_SEQUENCE_MISMATCH")

            accepted, reason = self.check_deadlines()

            if not accepted:
                return False, reason

            if not (
                healthy is True
                and software_stopped is True
                and disarmed is True
                and visual_stop_verified is True
            ):
                return self.fail("STOP_UNCONFIRMED")

            self.active = None
            self.active_action = None
            self.active_verification_expires_at = None
            self.completed_pulses += 1

            return True, "STOP_CONFIRMED_IN_MODEL"

    def complete(
        self,
        mission_id,
        *,
        healthy,
        disarmed,
        goal_verified,
    ):

        with self.lock:

            accepted, reason = self.check_session(
                mission_id
            )

            if not accepted:
                return False, reason

            if (
                self.active is not None
                or self.pending is not None
            ):
                return self.fail("MOVEMENT_NOT_RESOLVED")

            if not (
                healthy is True
                and disarmed is True
                and goal_verified is True
            ):
                return self.fail("UNSAFE_MISSION_COMPLETION")

            self.completed = True
            self.terminal = True

            return True, "MISSION_COMPLETED_IN_MODEL"

    def disconnect(self):

        return self.fail("COMMUNICATION_LOST")

    def check_deadlines(self):
        """Check model deadlines without incoming commands."""

        with self.lock:

            if self.completed and self.fault_reason is None:
                return True, "MISSION_COMPLETED"

            if self.terminal:
                return False, "SESSION_TERMINAL"

            if self.mission_id is None:

                if self.local_authorization_expires_at is not None:

                    now = self._read_clock()

                    if now is None:
                        return False, self.fault_reason

                    if now >= self.local_authorization_expires_at:
                        return self.fail(
                            "LOCAL_AUTHORIZATION_EXPIRED"
                        )

                return True, "MISSION_NOT_STARTED"

            now = self._read_clock()

            if now is None:
                return False, self.fault_reason

            if now >= self.expires_at:
                return self.fail("MISSION_EXPIRED")

            if (
                self.pending is not None
                and now >= self.pending["expires_at"]
            ):
                return self.fail("ACTION_AUTHORIZATION_EXPIRED")

            if self.active is not None:

                if self.active_verification_expires_at is None:
                    return self.fail(
                        "MISSING_ACTION_VERIFICATION_DEADLINE"
                    )

                if now >= self.active_verification_expires_at:
                    return self.fail(
                        "ACTION_VERIFICATION_EXPIRED"
                    )

            return True, "DEADLINES_VALID"

    def status(self):

        with self.lock:

            return {
                "version": "V420.4.4.7b.4",
                "mode": "AUTONOMOUS_AUTHORIZATION_MODEL_ONLY",
                "mission_id": self.mission_id,
                "maximum_pulses": self.maximum_pulses,
                "completed_pulses": self.completed_pulses,
                "authorization_pending": self.pending is not None,
                "active_command": self.active,
                "active_action": self.active_action,
                "local_authorization_expires_at": (
                    self.local_authorization_expires_at
                ),
                "active_verification_expires_at": (
                    self.active_verification_expires_at
                ),
                "revoked_command": self.revoked_command,
                "post_completion_fault_reason": (
                    self.post_completion_fault_reason
                ),
                "terminal": self.terminal,
                "completed": self.completed,
                "fault_reason": self.fault_reason,
                "physical_motion_enabled": False,
                "navigation_authorized": False,
            }

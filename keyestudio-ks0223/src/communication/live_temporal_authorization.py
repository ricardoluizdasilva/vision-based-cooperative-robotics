"""V420.4.5b - Experimental temporal authorization.

Logical validation only.
No GPIO, network or motor access.
"""

import threading
import time
import uuid


class LiveTemporalAuthorization:

    VERSION = "V420.4.5b"

    MAX_TTL_NS = 500_000_000

    ACTIONS = frozenset({
        "FORWARD",
        "TURN_LEFT",
        "TURN_RIGHT",
    })

    def __init__(self, clock=time.monotonic_ns):

        self.clock = clock
        self.lock = threading.RLock()

        self.last_clock = None
        self.pending = None
        self.consumed = None
        self.terminal = False
        self.fault_reason = None

    def fail(self, reason):

        with self.lock:

            self.terminal = True
            self.pending = None

            if self.fault_reason is None:
                self.fault_reason = reason

            return False, self.fault_reason

    def read_clock(self):

        try:
            now = self.clock()
        except Exception:
            self.fail("CLOCK_FAILURE")
            return None

        if type(now) is not int or now < 0:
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

    @staticmethod
    def valid_identifier(value):

        return (
            isinstance(value, str)
            and bool(value.strip())
            and len(value) <= 128
        )

    def issue(
        self,
        *,
        mission_id,
        action=None,
        allowed_actions=None,
        operator_confirmed,
        healthy,
        disarmed,
    ):

        with self.lock:

            if self.terminal:
                return False, "SESSION_TERMINAL"

            if (
                self.pending is not None
                or self.consumed is not None
            ):
                return self.fail(
                    "AUTHORIZATION_ALREADY_ISSUED"
                )

            if not self.valid_identifier(mission_id):
                return self.fail("INVALID_MISSION_ID")

            if allowed_actions is None:

                if (
                    not isinstance(action, str)
                    or action not in self.ACTIONS
                ):
                    return self.fail("INVALID_ACTION")

                scope = frozenset({action})

            else:

                if action is not None:
                    return self.fail(
                        "AMBIGUOUS_ACTION_SCOPE"
                    )

                if (
                    type(allowed_actions)
                    not in (tuple, list, frozenset)
                    or not allowed_actions
                    or any(
                        type(value) is not str
                        or value not in self.ACTIONS
                        for value in allowed_actions
                    )
                ):
                    return self.fail(
                        "INVALID_ACTION_SCOPE"
                    )

                scope = frozenset(allowed_actions)

            if operator_confirmed is not True:
                return self.fail(
                    "LOCAL_AUTHORIZATION_DENIED"
                )

            if healthy is not True or disarmed is not True:
                return self.fail(
                    "UNSAFE_AUTHORIZATION_STATE"
                )

            nonce = uuid.uuid4().hex

            now = self.read_clock()

            if now is None:
                return False, self.fault_reason

            self.pending = {
                "mission_id": mission_id,
                "action": action,
                "allowed_actions": sorted(scope),
                "nonce": nonce,
                "issued_ns": now,
                "expires_ns": now + self.MAX_TTL_NS,
            }

            return True, {
                "mission_id": mission_id,
                "action": action,
                "allowed_actions": sorted(scope),
                "nonce": nonce,
                "ttl_ms": 500,
                "physical_motion_enabled": False,
            }

    def consume(
        self,
        *,
        mission_id,
        action,
        nonce,
        command_id,
        visual_session,
        frame_id,
        simulated_perception_valid,
        healthy,
        disarmed,
    ):

        with self.lock:

            if self.terminal:
                return False, "SESSION_TERMINAL"

            if self.pending is None:
                return self.fail("NO_PENDING_AUTHORIZATION")

            if (
                healthy is not True
                or disarmed is not True
            ):
                return self.fail("UNSAFE_EXECUTOR_STATE")

            if simulated_perception_valid is not True:
                return self.fail("INVALID_PERCEPTION")

            if (
                mission_id != self.pending["mission_id"]
                or type(action) is not str
                or action not in self.pending["allowed_actions"]
                or nonce != self.pending["nonce"]
            ):
                return self.fail(
                    "AUTHORIZATION_MISMATCH"
                )

            if not self.valid_identifier(command_id):
                return self.fail("INVALID_COMMAND_ID")

            if not self.valid_identifier(visual_session):
                return self.fail("INVALID_VISUAL_SESSION")

            if type(frame_id) is not int or frame_id < 1:
                return self.fail("INVALID_FRAME_ID")

            now = self.read_clock()

            if now is None:
                return False, self.fault_reason

            if now >= self.pending["expires_ns"]:
                return self.fail("AUTHORIZATION_EXPIRED")

            age = now - self.pending["issued_ns"]

            self.consumed = {
                **self.pending,
                "action": action,
                "command_id": command_id,
                "visual_session": visual_session,
                "frame_id": frame_id,
                "consumed_ns": now,
                "elapsed_ns": age,
            }

            self.pending = None
            self.terminal = True

            return True, "SIMULATED_AUTHORIZATION_CONSUMED"

    def check_deadline(self):

        with self.lock:

            if self.terminal:
                return False, "SESSION_TERMINAL"

            if self.pending is None:
                return False, "NO_PENDING_AUTHORIZATION"

            now = self.read_clock()

            if now is None:
                return False, self.fault_reason

            if now >= self.pending["expires_ns"]:
                return self.fail("AUTHORIZATION_EXPIRED")

            return True, "AUTHORIZATION_CURRENT"

    def disconnect(self):

        return self.fail("COMMUNICATION_LOST")

    def status(self):

        with self.lock:

            return {
                "version": self.VERSION,
                "mode": "TEMPORAL_AUTHORIZATION_MODEL_ONLY",
                "authorization_pending": (
                    self.pending is not None
                ),
                "authorization_consumed": (
                    self.consumed is not None
                ),
                "terminal": self.terminal,
                "fault_reason": self.fault_reason,
                "physical_commands_sent": 0,
                "physical_motion_enabled": False,
                "navigation_authorized": False,
            }

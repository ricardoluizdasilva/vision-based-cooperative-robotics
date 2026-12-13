"""V421 cooperative temporal authorization.

Policy only. No GPIO or physical actuator access.
"""

import threading
import time
import uuid


class CooperativeAuthorization:

    ACTIONS = frozenset({
        "FORWARD",
        "TURN_LEFT",
        "TURN_RIGHT",
    })

    TTL_NS = 500_000_000
    VERIFY_TIMEOUT_NS = 2_000_000_000
    MISSION_TIMEOUT_NS = 180_000_000_000

    def __init__(
        self,
        *,
        mission_id,
        maximum_pulses=100,
        clock=time.monotonic_ns,
    ):

        if not isinstance(mission_id, str) or not mission_id:
            raise ValueError("INVALID_MISSION_ID")

        if type(maximum_pulses) is not int:
            raise ValueError("INVALID_PULSE_LIMIT")

        if not 1 <= maximum_pulses <= 100:
            raise ValueError("INVALID_PULSE_LIMIT")

        self.mission_id = mission_id
        self.maximum_pulses = maximum_pulses
        self.clock = clock
        self.lock = threading.RLock()

        self.state = "DISARMED"
        self.pending = None
        self.active = None
        self.completed_pulses = 0

        self.last_frame = 0
        self.visual_session = None
        self.used_ids = set()

        self.last_clock = None
        self.mission_deadline = None
        self.fault_reason = None

    def fail(self, reason):

        with self.lock:
            self.state = "FAULT"
            self.pending = None
            self.active = None

            if self.fault_reason is None:
                self.fault_reason = str(reason)

            raise RuntimeError(self.fault_reason)

    def now(self):

        value = self.clock()

        if type(value) is not int or value < 0:
            self.fail("INVALID_CLOCK")

        if (
            self.last_clock is not None
            and value < self.last_clock
        ):
            self.fail("CLOCK_REGRESSION")

        self.last_clock = value

        return value

    def check_deadlines(self):

        with self.lock:

            if self.state == "FAULT":
                raise RuntimeError(self.fault_reason)

            now = self.now()

            if self.state == "COMPLETED":
                return

            if (
                self.mission_deadline is not None
                and now >= self.mission_deadline
            ):
                self.fail("MISSION_EXPIRED")

            if (
                self.pending is not None
                and now >= self.pending["expires_ns"]
            ):
                self.fail("AUTHORIZATION_EXPIRED")

            if (
                self.active is not None
                and now >= self.active["verify_deadline_ns"]
            ):
                self.fail("STOP_VERIFICATION_EXPIRED")

    def start(
        self,
        *,
        operator_confirmed,
        healthy,
        disarmed,
    ):

        with self.lock:

            if self.state != "DISARMED":
                self.fail("MISSION_ALREADY_STARTED")

            if not all(
                value is True
                for value in (
                    operator_confirmed,
                    healthy,
                    disarmed,
                )
            ):
                self.fail("UNSAFE_INITIAL_STATE")

            self.mission_deadline = (
                self.now() + self.MISSION_TIMEOUT_NS
            )

            self.state = "READY"

    def issue(
        self,
        *,
        healthy,
        disarmed,
        stopped,
    ):

        with self.lock:

            self.check_deadlines()

            if self.state != "READY":
                self.fail("AUTHORIZATION_NOT_ALLOWED")

            if self.completed_pulses >= self.maximum_pulses:
                self.fail("PULSE_LIMIT_REACHED")

            if not all(
                value is True
                for value in (
                    healthy,
                    disarmed,
                    stopped,
                )
            ):
                self.fail("UNSAFE_EXECUTOR_STATE")

            now = self.now()

            self.pending = {
                "nonce": uuid.uuid4().hex,
                "issued_ns": now,
                "expires_ns": min(
                    now + self.TTL_NS,
                    self.mission_deadline,
                ),
            }

            self.state = "AUTHORIZED"

            return dict(self.pending)

    def consume(
        self,
        *,
        nonce,
        command_id,
        action,
        visual_session,
        frame_id,
        perception_valid,
        healthy,
        disarmed,
    ):

        with self.lock:

            self.check_deadlines()

            if self.state != "AUTHORIZED":
                self.fail("NO_AUTHORIZATION")

            if nonce != self.pending["nonce"]:
                self.fail("NONCE_MISMATCH")

            if (
                not isinstance(command_id, str)
                or not command_id
                or command_id in self.used_ids
            ):
                self.fail("INVALID_COMMAND_ID")

            if action not in self.ACTIONS:
                self.fail("INVALID_ACTION")

            if not isinstance(visual_session, str):
                self.fail("INVALID_VISUAL_SESSION")

            if not visual_session:
                self.fail("INVALID_VISUAL_SESSION")

            if (
                self.visual_session is not None
                and visual_session != self.visual_session
            ):
                self.fail("VISUAL_SESSION_CHANGED")

            if (
                type(frame_id) is not int
                or frame_id <= self.last_frame
            ):
                self.fail("FRAME_NOT_NEW")

            if not all(
                value is True
                for value in (
                    perception_valid,
                    healthy,
                    disarmed,
                )
            ):
                self.fail("UNSAFE_CONSUMPTION_STATE")

            now = self.now()

            if now >= self.pending["expires_ns"]:
                self.fail("AUTHORIZATION_EXPIRED")

            self.active = {
                "command_id": command_id,
                "action": action,
                "frame_id": frame_id,
                "dispatch_deadline_ns":
                    self.pending["expires_ns"],
                "verify_deadline_ns": min(
                    now + self.VERIFY_TIMEOUT_NS,
                    self.mission_deadline,
                ),
            }

            self.used_ids.add(command_id)
            self.visual_session = visual_session
            self.last_frame = frame_id

            self.pending = None
            self.state = "ACTIVE"

            return dict(self.active)

    def confirm_stop(
        self,
        *,
        command_id,
        visual_session,
        frame_id,
        healthy,
        disarmed,
        software_stopped,
        visual_stop_verified,
    ):

        with self.lock:

            self.check_deadlines()

            if self.state != "ACTIVE":
                self.fail("NO_ACTIVE_COMMAND")

            if command_id != self.active["command_id"]:
                self.fail("COMMAND_MISMATCH")

            if visual_session != self.visual_session:
                self.fail("VISUAL_SESSION_CHANGED")

            if (
                type(frame_id) is not int
                or frame_id <= self.last_frame
            ):
                self.fail("POST_STOP_FRAME_NOT_NEW")

            if not all(
                value is True
                for value in (
                    healthy,
                    disarmed,
                    software_stopped,
                    visual_stop_verified,
                )
            ):
                self.fail("STOP_UNCONFIRMED")

            self.completed_pulses += 1
            self.last_frame = frame_id
            self.active = None
            self.state = "READY"

    def complete(
        self,
        *,
        healthy,
        disarmed,
        stopped,
        goal_verified,
    ):

        with self.lock:

            self.check_deadlines()

            if self.state != "READY":
                self.fail("UNSAFE_COMPLETION_STATE")

            if self.completed_pulses < 1:
                self.fail("NO_COMPLETED_ACTION")

            if not all(
                value is True
                for value in (
                    healthy,
                    disarmed,
                    stopped,
                    goal_verified,
                )
            ):
                self.fail("COMPLETION_UNCONFIRMED")

            self.state = "COMPLETED"

    def status(self):

        with self.lock:

            return {
                "mission_id": self.mission_id,
                "state": self.state,
                "completed_pulses": self.completed_pulses,
                "maximum_pulses": self.maximum_pulses,
                "last_frame": self.last_frame,
                "fault_reason": self.fault_reason,
                "physical_commands_sent": 0,
                "navigation_authorized": False,
            }

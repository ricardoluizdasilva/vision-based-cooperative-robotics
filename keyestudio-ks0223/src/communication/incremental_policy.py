"""V411.1 - Incremental command policy.

Standalone simulation policy.
No hardware, GPIO or network access.
"""

import threading


class IncrementalPolicy:

    ACTIONS = {
        "FORWARD": (30, 30, 100),
        "TURN_LEFT": (-30, 30, 100),
        "TURN_RIGHT": (30, -30, 100),
    }

    def __init__(self, max_pulses=10):

        if type(max_pulses) is not int:
            raise ValueError("INVALID_PULSE_LIMIT")

        if not 1 <= max_pulses <= 100:
            raise ValueError("INVALID_PULSE_LIMIT")

        self.lock = threading.RLock()

        self.max_pulses = max_pulses
        self.pulses = 0

        self.armed = False
        self.terminal = False

        self.pending_command = None
        self.completed_commands = set()
        self.command_ids = set()

        self.fault_reason = None

    def fail(self, reason):

        with self.lock:

            self.terminal = True
            self.armed = False

            if self.fault_reason is None:
                self.fault_reason = reason

            return False, self.fault_reason

    def arm(self, *, stopped, healthy):

        with self.lock:

            if self.terminal:
                return False, "SESSION_TERMINAL"

            if self.armed:
                return self.fail("REARM_FORBIDDEN")

            if stopped is not True:
                return self.fail("INITIAL_STOP_UNCONFIRMED")

            if healthy is not True:
                return self.fail("EXECUTOR_UNHEALTHY")

            self.armed = True

            return True, "ARMED_SIMULATION"

    def request(
        self,
        command_id,
        left,
        right,
        duration_ms,
        *,
        stopped,
        healthy,
    ):

        with self.lock:

            if self.terminal:
                return False, "SESSION_TERMINAL"

            if not self.armed:
                return self.fail("NOT_ARMED")

            if healthy is not True:
                return self.fail("EXECUTOR_UNHEALTHY")

            if self.pending_command is not None:
                return self.fail("PREVIOUS_PULSE_UNCONFIRMED")

            if stopped is not True:
                return self.fail("STOP_UNCONFIRMED")

            if (
                not isinstance(command_id, str)
                or not command_id.strip()
                or len(command_id) > 128
            ):
                return self.fail("INVALID_COMMAND_ID")

            if command_id in self.command_ids:
                return self.fail("DUPLICATE_COMMAND")

            if any(
                type(value) is not int
                for value in (left, right, duration_ms)
            ):
                return self.fail("INVALID_COMMAND_VALUES")

            if (
                left,
                right,
                duration_ms,
            ) not in self.ACTIONS.values():

                return self.fail("ACTION_NOT_CHARACTERIZED")

            if self.pulses >= self.max_pulses:
                return self.fail("PULSE_LIMIT_REACHED")

            self.command_ids.add(command_id)
            self.pending_command = command_id
            self.pulses += 1

            return True, "SIMULATED_PULSE_AUTHORIZED"

    def confirm_stop(
        self,
        command_id,
        *,
        stopped,
        healthy,
    ):

        with self.lock:

            if self.terminal:
                return False, "SESSION_TERMINAL"

            if self.pending_command != command_id:
                return self.fail("COMMAND_SEQUENCE_MISMATCH")

            if self.pending_command is None:
                return self.fail("NO_PENDING_COMMAND")

            if healthy is not True:
                return self.fail("EXECUTOR_UNHEALTHY")

            if stopped is not True:
                return self.fail("STOP_UNCONFIRMED")

            self.completed_commands.add(command_id)
            self.pending_command = None

            return True, "SIMULATED_STOP_CONFIRMED"

    def stop(self):

        with self.lock:

            self.terminal = True
            self.armed = False

            return True, "SESSION_TERMINATED"

    def disconnect(self):

        return self.fail("COMMUNICATION_LOST")

    def status(self):

        with self.lock:

            return {
                "mode": "SIMULATION_ONLY",
                "armed": self.armed,
                "terminal": self.terminal,
                "pulses": self.pulses,
                "max_pulses": self.max_pulses,
                "pending_command": self.pending_command,
                "completed_commands": len(
                    self.completed_commands
                ),
                "fault_reason": self.fault_reason,
                "physical_motion_enabled": False,
                "navigation_authorized": False,
            }

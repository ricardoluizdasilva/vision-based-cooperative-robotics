"""EXP64A sequential mission budget. No actuator or network access."""

RIDS = ("0", "1")


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


class MissionBudget:

    def __init__(self, maximum_pulses=2):

        require(
            type(maximum_pulses) is int
            and 1 <= maximum_pulses <= 25,
            "INVALID_PULSE_LIMIT",
        )

        self.maximum_pulses = maximum_pulses
        self.attempts = dict.fromkeys(RIDS, 0)
        self.completed = dict.fromkeys(RIDS, 0)
        self.blocked = {}
        self.pending = None
        self.fault = None
        self.state = "READY"

    def start(self):

        require(self.state == "READY", "INVALID_START")
        self.state = "RUNNING"

    def available(self, rid):

        require(rid in RIDS, "INVALID_ROBOT")

        return (
            self.state == "RUNNING"
            and self.pending is None
            and rid not in self.blocked
            and self.attempts[rid] < self.maximum_pulses
        )

    def claim(self, rid):

        require(self.available(rid), "PULSE_NOT_ALLOWED")

        require(
            self.attempts == self.completed,
            "UNVERIFIED_PREVIOUS_PULSE",
        )

        self.attempts[rid] += 1
        self.pending = rid

    def confirm(self, rid):

        require(
            self.state == "RUNNING"
            and self.pending == rid,
            "INVALID_CONFIRMATION",
        )

        require(
            self.attempts[rid] == self.completed[rid] + 1,
            "COUNTER_MISMATCH",
        )

        self.completed[rid] += 1
        self.pending = None

    def block(self, rid, reason):

        require(
            self.state == "RUNNING"
            and self.pending is None
            and rid in RIDS
            and isinstance(reason, str)
            and bool(reason),
            "INVALID_CONSERVATIVE_STOP",
        )

        self.blocked[rid] = reason

    def abort(self, reason):

        self.fault = str(reason)
        self.state = "FAULT_ABORT"

    def finish(self):

        require(
            self.state == "RUNNING"
            and self.pending is None
            and self.attempts == self.completed,
            "UNSAFE_COMPLETION",
        )

        require(
            not any(self.available(r) for r in RIDS),
            "MISSION_STILL_HAS_AVAILABLE_ACTIONS",
        )

        self.state = (
            "CONSERVATIVE_STOP"
            if self.blocked
            else "PARTIAL_PROGRESS"
        )

        return self.state

    def status(self):

        return {
            "state": self.state,
            "maximum_pulses": self.maximum_pulses,
            "attempts": dict(self.attempts),
            "completed": dict(self.completed),
            "pending": self.pending,
            "blocked": dict(self.blocked),
            "fault": self.fault,
            "navigation_authorized": False,
        }

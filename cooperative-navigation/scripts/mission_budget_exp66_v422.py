"""Independent robot budgets for EXP66.

No hardware access.
No physical authorization.
"""

RIDS = ("0", "1")


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


class MissionBudget:

    def __init__(self, maximum=25):
        require(
            type(maximum) is int and 1 <= maximum <= 25,
            "INVALID_BUDGET",
        )

        self.maximum = maximum
        self.attempts = dict.fromkeys(RIDS, 0)
        self.completed = dict.fromkeys(RIDS, 0)
        self.goals = dict.fromkeys(RIDS, False)
        self.pending = None
        self.fault = False

    def claim(self, rid, action):

        require(not self.fault, "MISSION_FAULT")
        require(rid in RIDS, "INVALID_ROBOT")
        require(
            action in ("FORWARD", "TURN_LEFT", "TURN_RIGHT"),
            "INVALID_ACTION",
        )
        require(self.pending is None, "UNVERIFIED_ACTION")
        require(not self.goals[rid], "GOAL_ALREADY_REACHED")
        require(
            self.attempts[rid] < self.maximum,
            "PULSE_BUDGET",
        )
        require(
            self.attempts == self.completed,
            "UNVERIFIED_ACTION",
        )

        self.attempts[rid] += 1
        self.pending = (rid, action)

    def confirm(self, rid, action):

        require(not self.fault, "MISSION_FAULT")
        require(
            self.pending == (rid, action),
            "CONFIRMATION_BINDING_MISMATCH",
        )
        require(
            self.attempts[rid] == self.completed[rid] + 1,
            "INVALID_CONFIRMATION_COUNTER",
        )

        self.completed[rid] += 1
        self.pending = None

    def set_goal(self, rid):

        require(not self.fault, "MISSION_FAULT")
        require(rid in RIDS, "INVALID_ROBOT")
        require(self.pending is None, "UNVERIFIED_ACTION")

        self.goals[rid] = True

    def abort(self):
        self.fault = True

    def status(self):

        if self.fault:
            state = "FAILED"

        elif self.pending is not None:
            state = "ACTION_PENDING"

        elif all(self.goals.values()):
            state = "BOTH_ESTIMATED_GOALS_REACHED"

        elif all(
            self.goals[r]
            or self.completed[r] >= self.maximum
            for r in RIDS
        ):
            state = "SEGMENT_COMPLETED"

        else:
            state = "IN_PROGRESS"

        return {
            "state": state,
            "attempts": dict(self.attempts),
            "completed": dict(self.completed),
            "estimated_goals": dict(self.goals),
            "pending": self.pending,
            "physical_motion_authorized": False,
            "navigation_authorized": False,
            "mission_goal_verified": False,
        }

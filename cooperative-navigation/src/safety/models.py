"""Data models for safety decisions."""

from dataclasses import dataclass, asdict


@dataclass(frozen=True)
class SafetyDecision:

    state: str
    reason: str

    simulated_motion_authorized: bool = False
    navigation_authorized: bool = False

    stop_required: bool = False

    robot_id: str | None = None

    frame_id: int | None = None
    session: str | None = None

    def to_dict(self):

        return asdict(self)


@dataclass(frozen=True)
class MotionRequest:

    robot_id: str

    goal_x_cm: float
    goal_y_cm: float

    duration_ms: int

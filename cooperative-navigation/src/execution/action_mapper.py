"""V409.1 - Robot-specific action mapping.

Command preparation only.
No communication or physical motor access.
"""

import uuid

from src.execution.models import MotorCommand
from src.navigation.incremental_controller import Action


ACTION_MAP = {
    "0": {
        Action.FORWARD: (100, 100, 500),
        Action.TURN_LEFT: (-100, 100, 500),
        Action.TURN_RIGHT: (100, -100, 500),
    },
    "1": {
        Action.FORWARD: (30, 30, 100),
        Action.TURN_LEFT: (-30, 30, 100),
        Action.TURN_RIGHT: (30, -30, 100),
    },
}


def prepare_command(robot_id, action):

    if robot_id not in ACTION_MAP:
        raise ValueError("UNKNOWN_ROBOT")

    if not isinstance(action, Action):
        raise ValueError("INVALID_ACTION")

    if action not in ACTION_MAP[robot_id]:
        raise ValueError("NON_MOTION_ACTION")

    left, right, duration_ms = ACTION_MAP[
        robot_id
    ][action]

    return MotorCommand(
        command_id=uuid.uuid4().hex,
        robot_id=robot_id,
        left=left,
        right=right,
        duration_ms=duration_ms,
    )

"""Common executor models for V407.1.3."""

from dataclasses import dataclass
from enum import Enum


class ExecutorState(str, Enum):

    DISCONNECTED = "DISCONNECTED"
    DISARMED = "DISARMED"
    READY = "READY"
    MOVING = "MOVING"
    FAULT = "FAULT"


@dataclass(frozen=True)
class MotorCommand:

    command_id: str
    robot_id: str
    left: int
    right: int
    duration_ms: int


@dataclass(frozen=True)
class ExecutorStatus:

    robot_id: str
    state: str
    connected: bool

    stopped: bool
    stop_pending: bool

    fault_reason: str | None

    last_command_id: str | None

    simulated: bool = True
    physical_motion_authorized: bool = False


def validate_command(command, robot_config):

    if not isinstance(command, MotorCommand):
        raise ValueError("INVALID_COMMAND_SCHEMA")

    if (
        not isinstance(command.command_id, str)
        or not command.command_id
    ):
        raise ValueError("INVALID_COMMAND_ID")

    if (
        type(command.left) is not int
        or type(command.right) is not int
    ):
        raise ValueError("INVALID_MOTOR_VALUES")

    if (
        type(command.duration_ms) is not int
        or command.duration_ms <= 0
    ):
        raise ValueError("INVALID_DURATION")

    if robot_config["protocol"] == "ASEBA":

        if command.duration_ms != robot_config[
            "fixed_duration_ms"
        ]:
            raise ValueError("THYMIO_FIXED_DURATION")

        pair = [command.left, command.right]

        if pair not in robot_config[
            "allowed_motor_pairs"
        ]:
            raise ValueError("THYMIO_UNSUPPORTED_COMMAND")

    elif robot_config["protocol"] == "KRCP_V1":

        if command.duration_ms > robot_config[
            "max_duration_ms"
        ]:
            raise ValueError("KEYESTUDIO_DURATION_LIMIT")

        limit = robot_config["max_absolute_duty"]

        if (
            abs(command.left) > limit
            or abs(command.right) > limit
        ):
            raise ValueError("KEYESTUDIO_DUTY_LIMIT")

        if command.left == command.right == 0:
            raise ValueError("USE_STOP_INSTEAD")

    else:

        raise ValueError("UNKNOWN_PROTOCOL")

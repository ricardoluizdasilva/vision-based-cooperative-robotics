"""Central safety supervisor states."""

from enum import Enum


class SafetyState(str, Enum):

    INITIALIZING = "INITIALIZING"
    DISARMED = "DISARMED"
    READY = "READY"
    EXECUTING_THYMIO = "EXECUTING_THYMIO"
    EXECUTING_KEYESTUDIO = "EXECUTING_KEYESTUDIO"
    STOPPING = "STOPPING"
    FAULT = "FAULT"
    COMPLETED = "COMPLETED"

"""V411.10 - Explicit execution mode contract."""

from dataclasses import dataclass
from enum import Enum


class ExecutionMode(str, Enum):

    SIMULATION_ONLY = "SIMULATION_ONLY"

    PHYSICAL_BENCH_DIAGNOSTIC = (
        "PHYSICAL_BENCH_DIAGNOSTIC"
    )

    PHYSICAL_BENCH_ONLY = "PHYSICAL_BENCH_ONLY"


@dataclass(frozen=True)
class ExecutionContract:

    mode: ExecutionMode

    def __post_init__(self):

        if type(self.mode) is not ExecutionMode:
            raise TypeError("INVALID_EXECUTION_MODE")

        if self.mode is ExecutionMode.PHYSICAL_BENCH_ONLY:
            raise ValueError(
                "PHYSICAL_ACTUATION_NOT_VALIDATED"
            )

    @property
    def simulated(self):

        return self.mode is ExecutionMode.SIMULATION_ONLY

    @property
    def physical_motion_enabled(self):

        return False

    @property
    def navigation_authorized(self):

        return False

    def status(self):

        return {
            "mode": self.mode.value,
            "simulated": self.simulated,
            "physical_motion_enabled": (
                self.physical_motion_enabled
            ),
            "navigation_authorized": (
                self.navigation_authorized
            ),
        }

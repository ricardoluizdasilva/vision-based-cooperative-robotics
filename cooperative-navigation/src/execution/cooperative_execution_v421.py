"""V421 cooperative execution integration.

Simulation only. No hardware or network access.
"""

from src.execution.coordinator import ExecutionCoordinator
from src.execution.models import MotorCommand
from src.execution.simulated import SimulatedExecutor
from src.safety.models import MotionRequest


class SimulationClock:
    """Deterministic clock for execution contract testing."""

    def __init__(self, initial_ns=1_000_000_000):
        self.now_ns = initial_ns

    def __call__(self):
        return self.now_ns

    def advance_ms(self, milliseconds):

        if type(milliseconds) is not int or milliseconds <= 0:
            raise ValueError("INVALID_CLOCK_INCREMENT")

        self.now_ns += milliseconds * 1_000_000


def simulation_executor_config():
    """Synthetic executor configuration for integration tests.

    Not a validated physical actuator configuration.
    """

    return {
        "mode": "SIMULATION_ONLY",
        "physical_motion_enabled": False,
        "robots": {
            "0": {
                "protocol": "ASEBA",
                "fixed_duration_ms": 500,
                "allowed_motor_pairs": [
                    [100, 100],
                    [-100, 100],
                    [100, -100],
                ],
            },
            "1": {
                "protocol": "KRCP_V1",
                "max_duration_ms": 100,
                "max_absolute_duty": 30,
                "watchdog_timeout_ms": 500,
            },
        },
    }


class CooperativeExecution:
    """Coordinate exactly two simulated robot executors."""

    def __init__(self, supervisor, clock):

        self.clock = clock

        config = simulation_executor_config()

        self.executors = {
            rid: SimulatedExecutor(
                robot_id=rid,
                config=config,
                clock=clock,
            )
            for rid in ("0", "1")
        }

        self.coordinator = ExecutionCoordinator(
            supervisor=supervisor,
            executors=self.executors,
            clock=clock,
        )

        self.command_counter = 0

    def initialize(self, perception):

        if not self.coordinator.initialize():
            return False

        return self.coordinator.arm_supervisor(
            perception
        )

    def request(self, rid, action, predicted,
                duration_ms, perception, obstacles):

        if rid not in self.executors:
            return self.coordinator.emergency_stop(
                "UNKNOWN_ROBOT"
            )

        amplitude = 100 if rid == "0" else 30

        pairs = {
            "FORWARD": (amplitude, amplitude),
            "TURN_LEFT": (-amplitude, amplitude),
            "TURN_RIGHT": (amplitude, -amplitude),
        }

        name = action.value

        if name not in pairs:
            return self.coordinator.emergency_stop(
                "UNSUPPORTED_SIMULATED_ACTION"
            )

        left, right = pairs[name]

        self.command_counter += 1

        command = MotorCommand(
            command_id=f"V421-SIM-{self.command_counter:06d}",
            robot_id=rid,
            left=left,
            right=right,
            duration_ms=duration_ms,
        )

        request = MotionRequest(
            robot_id=rid,
            goal_x_cm=predicted.x_cm,
            goal_y_cm=predicted.y_cm,
            duration_ms=duration_ms,
        )

        return self.coordinator.request_motion(
            request,
            command,
            perception,
            obstacles,
        )

    def tick(self, perception):

        return self.coordinator.tick(perception)

    def complete(self):

        return self.coordinator.complete()

    def emergency_stop(self, reason):

        return self.coordinator.emergency_stop(reason)

    def statuses(self):

        return self.coordinator.statuses()

    def close(self):

        for executor in self.executors.values():
            executor.close()

"""V411.9.8 - Physical bench adapter contract.

Diagnostic integration only.
Physical movement remains disabled.
"""

from src.control.safety_executor import SafetyExecutor

from src.communication.execution_mode import (
    ExecutionMode,
    ExecutionContract,
)


class PhysicalBenchAdapter:

    def __init__(self, executor):

        if type(executor) is not SafetyExecutor:
            raise TypeError("SAFETY_EXECUTOR_REQUIRED")

        self.executor = executor

        self.contract = ExecutionContract(
            ExecutionMode.PHYSICAL_BENCH_DIAGNOSTIC
        )

    @property
    def healthy(self):

        return self.status()["healthy"]

    def status(self):

        state = self.executor.status()

        power = state.get("power_monitor", {})
        secondary = state.get("safety_supervisor", {})

        age = power.get("sample_age_ms")

        healthy = (
            state.get("executor_ready") is True
            and state.get("safety_enabled") is True
            and state.get("supervision_valid") is True
            and state.get("watchdog_failed") is False
            and state.get("hardware_fault") is False
            and "permanent_fault" in state
            and state["permanent_fault"] is None
            and state.get("state") in {
                "DISARMED", "READY", "MOVING"
            }
            and secondary.get("running") is True
            and power.get("running") is True
            and power.get("healthy") is True
            and power.get("last_flags") == "0x0"
            and type(age) in (int, float)
            and 0 <= age < 250
        )

        return {
            **state,

            "healthy": healthy,
            "stopped": (
                state.get("state") in {
                    "READY", "DISARMED"
                }
                and state.get("stop_pending") is False
            ),
            **self.contract.status(),
        }

    def arm(self):
        return False

    def move(self, left, right, duration_ms):
        return False

    def heartbeat(self):
        return False

    def reset(self):
        return False

    def stop(self):
        return self.executor.stop()

    def disarm(self):
        return self.executor.disarm()

    def disconnect(self):
        return self.executor.disconnect()

"""V411.4 - Incremental protocol with guarded simulation.

Restricted to a simulated motor backend.
No physical navigation authorization.
"""

import threading

from src.communication.incremental_protocol import (
    IncrementalProtocol,
    IncrementalSimulatedExecutor,
)

from src.control.safety_executor import SafetyExecutor


class GuardedSimulationAdapter(
    IncrementalSimulatedExecutor
):

    def __init__(self, executor):

        if type(executor) is not SafetyExecutor:
            raise TypeError("SAFETY_EXECUTOR_REQUIRED")

        self.executor = executor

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
            and state.get("state") != "FAULT"
            and secondary.get("running") is True
            and power.get("running") is True
            and power.get("healthy") is True
            and isinstance(age, (int, float))
            and 0 <= age < 250
        )

        return {
            **state,
            "healthy": healthy,
            "stopped": (
                state["state"] in {"READY", "DISARMED"}
                and state.get("stop_pending") is False
            ),
            "simulated": True,
            "physical_motion_enabled": False,
        }

    def heartbeat(self):
        return self.executor.heartbeat()

    def arm(self):
        return self.executor.arm()

    def move(self, left, right, duration_ms):
        return self.executor.move(
            left,
            right,
            duration_ms,
        )

    def stop(self):
        return self.executor.stop()

    def disarm(self):
        return self.executor.disarm()

    def reset(self):
        return False

    def disconnect(self):
        return self.executor.disconnect()


class GuardedSimulationProtocol(IncrementalProtocol):

    def __init__(self, adapter, max_pulses=10):

        if type(adapter) is not GuardedSimulationAdapter:
            raise TypeError("GUARDED_SIMULATION_REQUIRED")

        # Initialize using the existing simulation contract.
        super().__init__(
            IncrementalSimulatedExecutor(),
            max_pulses=max_pulses,
        )

        self.executor = adapter

    def _dispatch(self, command_id, command, payload):

        # STOP must remain available, including after faults.
        if command == "STOP":

            self.policy.stop()

            accepted = self.executor.stop()

            if not accepted:
                self.fail_session("STOP_UNCONFIRMED")

                return self.error(
                    command_id,
                    "STOP_UNCONFIRMED",
                    "Executor rejected stop",
                )

            return self.ack(
                command_id,
                {"accepted": True},
            )

        return super()._dispatch(
            command_id,
            command,
            payload,
        )

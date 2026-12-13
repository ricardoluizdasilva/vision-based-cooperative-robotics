"""V414.9 - Restricted bench adapter validation.

Simulation only.
Physical GPIO operation is not authorized.
"""

from src.communication.incremental_safety_protocol import (
    GuardedSimulationAdapter,
)


class RestrictedBenchAdapter:

    ACTIONS = frozenset({
        (30, 30, 100),
        (-30, 30, 100),
        (30, -30, 100),
    })

    def __init__(self, adapter):

        if type(adapter) is not GuardedSimulationAdapter:
            raise TypeError(
                "SIMULATION_ADAPTER_REQUIRED"
            )

        self.adapter = adapter

        self.fault_latched = False
        self.fault_reason = None

    def fail(self, reason):

        self.fault_latched = True

        if self.fault_reason is None:
            self.fault_reason = reason

        try:
            self.adapter.stop()
        finally:
            self.adapter.disconnect()

        return False

    def status(self):

        state = self.adapter.status()

        return {
            **state,
            "mode": "RESTRICTED_BENCH_SIMULATION",
            "healthy": (
                state["healthy"] is True
                and not self.fault_latched
            ),
            "adapter_fault_latched": (
                self.fault_latched
            ),
            "adapter_fault_reason": (
                self.fault_reason
            ),
            "simulated": True,
            "physical_motion_enabled": False,
            "navigation_authorized": False,
        }

    @property
    def healthy(self):

        return self.status()["healthy"]

    def heartbeat(self):

        if not self.healthy:
            return self.fail(
                "UNHEALTHY_HEARTBEAT"
            )

        return self.adapter.heartbeat()

    def arm(self):

        state = self.status()

        if not (
            state["healthy"] is True
            and state["state"] == "DISARMED"
            and state["stopped"] is True
            and state["stop_pending"] is False
        ):

            return self.fail(
                "UNSAFE_ARM_STATE"
            )

        if not self.adapter.arm():
            return self.fail("ARM_REJECTED")

        return True

    def move(self, left, right, duration_ms):

        if any(
            type(value) is not int
            for value in (left, right, duration_ms)
        ):

            return self.fail(
                "INVALID_COMMAND_TYPE"
            )

        if (
            left,
            right,
            duration_ms,
        ) not in self.ACTIONS:

            return self.fail(
                "UNCHARACTERIZED_MOVEMENT"
            )

        state = self.status()

        if not (
            state["healthy"] is True
            and state["state"] == "READY"
            and state["stopped"] is True
            and state["stop_pending"] is False
        ):

            return self.fail(
                "UNSAFE_MOVEMENT_STATE"
            )

        if not self.adapter.move(
            left,
            right,
            duration_ms,
        ):

            return self.fail("MOVE_REJECTED")

        return True

    def stop(self):

        return self.adapter.stop()

    def disarm(self):

        if not self.adapter.disarm():
            return self.fail("DISARM_REJECTED")

        return True

    def reset(self):

        return self.fail("RESET_FORBIDDEN")

    def disconnect(self):

        return self.fail("COMMUNICATION_LOST")

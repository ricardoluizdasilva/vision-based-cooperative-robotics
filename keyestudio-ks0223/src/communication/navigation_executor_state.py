"""V418.10.1 - Navigation executor state integration.

Read-only executor state.
No physical movement authorization.
"""

from src.communication.navigation_safety_bridge import (
    NavigationSafetyBridge,
)


class NavigationExecutorState:

    def __init__(self, bridge):

        if type(bridge) is not NavigationSafetyBridge:
            raise TypeError("SAFETY_BRIDGE_REQUIRED")

        self.bridge = bridge

    def read(self):

        state = self.bridge.status()

        healthy = (
            state.get("healthy") is True
            and state.get("permanent_fault") is None
            and state.get("navigation_fault_latched") is False
        )

        stopped = (
            state.get("stopped") is True
            and state.get("stop_pending") is False
        )

        return {
            "healthy": healthy,
            "state": state["state"],
            "stopped": stopped,
            "disarmed": (
                healthy
                and stopped
                and state["state"] == "DISARMED"
            ),
            "ready": (
                healthy
                and stopped
                and state["state"] == "READY"
            ),
            "moving": (
                healthy
                and state["state"] == "MOVING"
            ),
            "fault_reason": (
                state.get("navigation_fault_reason")
                or state.get("permanent_fault")
                or state.get("fault_reason")
            ),
            "physical_motion_enabled": False,
            "navigation_authorized": False,
        }

    def require_disarmed(self):

        state = self.read()

        if not state["disarmed"]:

            self.bridge.revoke(
                "EXECUTOR_NOT_SAFELY_DISARMED"
            )

            raise RuntimeError(
                "EXECUTOR_NOT_SAFELY_DISARMED"
            )

        return state

"""V418.9.3 - Navigation policy safety integration.

Permanent fault propagation.
Physical actuation remains disabled.
"""

from src.communication.navigation_policy import (
    NavigationPolicy,
)

from src.communication.navigation_safety_bridge import (
    NavigationSafetyBridge,
)


class GuardedNavigationPolicy(NavigationPolicy):

    def __init__(
        self,
        bridge,
        clock=None,
        *,
        maximum_pulses=100,
    ):

        if type(bridge) is not NavigationSafetyBridge:
            raise TypeError("NAVIGATION_SAFETY_BRIDGE_REQUIRED")

        self.bridge = bridge

        super().__init__(
            clock=clock,
            maximum_pulses=maximum_pulses,
        )

    def fail(self, reason):

        # Revoke executor authorization before
        # completing the logical fault transition.

        try:
            self.bridge.revoke(reason)

        finally:
            result = super().fail(reason)

        return result

    def status(self):

        state = super().status()

        return {
            **state,
            "safety_bridge": self.bridge.status(),
            "physical_motion_enabled": False,
            "navigation_authorized": False,
        }

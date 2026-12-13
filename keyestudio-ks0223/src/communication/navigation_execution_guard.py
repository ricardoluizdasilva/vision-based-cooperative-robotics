"""V418.10.2 - Observed navigation execution guard.

Executor state supervision and permanent revocation.
Physical movement authorization remains disabled.
"""

from src.communication.navigation_executor_state import (
    NavigationExecutorState,
)

from src.communication.navigation_guarded_policy import (
    GuardedNavigationPolicy,
)


class NavigationExecutionGuard:

    def __init__(self, policy, executor_state):

        if type(policy) is not GuardedNavigationPolicy:
            raise TypeError("GUARDED_POLICY_REQUIRED")

        if type(executor_state) is not NavigationExecutorState:
            raise TypeError("EXECUTOR_STATE_REQUIRED")

        if policy.bridge is not executor_state.bridge:
            raise ValueError("SAFETY_BRIDGE_MISMATCH")

        self.policy = policy
        self.executor_state = executor_state

    def inspect(self):

        state = self.executor_state.read()

        if not state["healthy"]:

            self.policy.fail(
                state["fault_reason"]
                or "EXECUTOR_UNHEALTHY"
            )

        return {
            "executor": state,
            "policy": self.policy.status(),
            "physical_motion_enabled": False,
            "navigation_authorized": False,
        }

    def require_disarmed(self):

        state = self.inspect()

        if not state["executor"]["disarmed"]:

            self.policy.fail(
                "EXECUTOR_NOT_SAFELY_DISARMED"
            )

            raise RuntimeError(
                "EXECUTOR_NOT_SAFELY_DISARMED"
            )

        if state["policy"]["state"] != "DISARMED":

            self.policy.fail(
                "INVALID_NAVIGATION_POLICY_STATE"
            )

            raise RuntimeError(
                "INVALID_NAVIGATION_POLICY_STATE"
            )

        return state

    def abort(self, reason):

        return self.policy.fail(reason)

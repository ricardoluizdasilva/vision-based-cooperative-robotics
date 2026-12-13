"""V420.4.2.2.1 - Autonomous mission safety guard.

Safety observation and permanent fault propagation.
Physical movement remains disabled.
"""

import threading

from src.communication.autonomous_mission_authorization import (
    AutonomousMissionAuthorization,
)
from src.communication.navigation_executor_state import (
    NavigationExecutorState,
)
from src.communication.navigation_safety_bridge import (
    NavigationSafetyBridge,
)


class AutonomousMissionSafetyGuard:

    def __init__(self, authorization, executor_state, bridge):

        if type(authorization) is not AutonomousMissionAuthorization:
            raise TypeError("AUTONOMOUS_AUTHORIZATION_REQUIRED")

        if type(executor_state) is not NavigationExecutorState:
            raise TypeError("EXECUTOR_STATE_REQUIRED")

        if type(bridge) is not NavigationSafetyBridge:
            raise TypeError("SAFETY_BRIDGE_REQUIRED")

        if executor_state.bridge is not bridge:
            raise ValueError("SAFETY_BRIDGE_MISMATCH")

        self.authorization = authorization
        self.executor_state = executor_state
        self.bridge = bridge

        self.lock = threading.RLock()
        self.fault_reason = None

    def abort(self, reason):

        _, canonical_reason = self.authorization.fail(
            str(reason)
        )

        with self.lock:
            self.fault_reason = canonical_reason

        self.bridge.revoke(canonical_reason)

        return False, canonical_reason

    def inspect(self):

        try:
            state = self.executor_state.read()
        except Exception:
            self.abort("EXECUTOR_OBSERVATION_FAILED")
            raise

        model = self.authorization.status()

        if model["fault_reason"] is not None:
            self.abort(model["fault_reason"])

        elif state["healthy"] is not True:
            self.abort(
                state["fault_reason"]
                or "EXECUTOR_UNHEALTHY"
            )

        return {
            "version": "V420.4.2.2.1",
            "authorization": self.authorization.status(),
            "executor": self.executor_state.read(),
            "fault_reason": self.fault_reason,
            "physical_motion_enabled": False,
            "navigation_authorized": False,
        }

    def disconnect(self):

        return self.abort("COMMUNICATION_LOST")

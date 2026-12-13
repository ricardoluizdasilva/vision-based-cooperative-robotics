"""V418.9.1 - Navigation safety bridge.

Physical executor safety diagnostics and revocation.
No ARM, MOVE or RESET authorization.
"""

import threading

from src.control.safety_executor import SafetyExecutor

from src.communication.physical_bench_adapter import (
    PhysicalBenchAdapter,
)


class NavigationSafetyBridge:

    def __init__(self, executor):

        if type(executor) is not SafetyExecutor:
            raise TypeError("SAFETY_EXECUTOR_REQUIRED")

        self.executor = executor
        self.diagnostics = PhysicalBenchAdapter(executor)

        self.lock = threading.RLock()

        self.fault_latched = False
        self.fault_reason = None

    def revoke(self, reason):

        with self.lock:

            self.fault_latched = True

            if self.fault_reason is None:
                self.fault_reason = str(reason)

        self.executor.supervisor_fault()

        return False

    def status(self):

        state = self.diagnostics.status()

        with self.lock:

            return {
                **state,
                "healthy": (
                    state["healthy"] is True
                    and not self.fault_latched
                ),
                "navigation_fault_latched": (
                    self.fault_latched
                ),
                "navigation_fault_reason": (
                    self.fault_reason
                ),
                "physical_motion_enabled": False,
                "navigation_authorized": False,
            }

    @property
    def healthy(self):

        return self.status()["healthy"]

    def stop(self):

        return self.revoke("NAVIGATION_STOP")

    def disconnect(self):

        return self.revoke("COMMUNICATION_LOST")

    def arm(self):

        return False

    def move(self, left, right, duration_ms):

        return False

    def reset(self):

        return False

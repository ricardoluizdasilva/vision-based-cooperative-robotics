"""V420.4.2.3.1b - Supervised mission simulation.

Logical actions only.
Physical movement remains disabled.
"""

import threading

from src.communication.autonomous_mission_coordinator import (
    AutonomousMissionCoordinator,
)
from src.communication.autonomous_mission_supervisor import (
    AutonomousMissionSupervisor,
)


class SupervisedAutonomousMission:

    def __init__(self, coordinator, supervisor):

        if type(coordinator) is not AutonomousMissionCoordinator:
            raise TypeError("MISSION_COORDINATOR_REQUIRED")

        if type(supervisor) is not AutonomousMissionSupervisor:
            raise TypeError("MISSION_SUPERVISOR_REQUIRED")

        if coordinator.authorization is not supervisor.authorization:
            raise ValueError("AUTHORIZATION_MODEL_MISMATCH")

        self.coordinator = coordinator
        self.supervisor = supervisor
        self.guard = supervisor.guard
        self.lock = threading.RLock()

    def fail(self, reason):

        _, original_reason = self.coordinator.fail(reason)

        self.supervisor.fail(original_reason)

        return False, original_reason

    def check_safety(self):

        try:
            state = self.guard.inspect()

            if state["fault_reason"] is not None:
                return self.fail(state["fault_reason"])

            observed = state["executor"]

            if observed["healthy"] is not True:
                return self.fail("EXECUTOR_UNHEALTHY")

            if observed["disarmed"] is not True:
                return self.fail("EXECUTOR_NOT_DISARMED")

            if observed["stopped"] is not True:
                return self.fail("EXECUTOR_NOT_STOPPED")

            return True, "SAFE_SIMULATION_STATE"

        except Exception:
            return self.fail("SAFETY_OBSERVATION_FAILED")

    def check_active_session(self):

        if not self.supervisor.communication_valid():
            return self.fail("COMMUNICATION_NOT_VALID")

        accepted, reason = self.coordinator.check_deadlines()

        if not accepted:
            return self.fail(reason)

        return self.check_safety()

    def _guarded_transition(self, operation, *args, **kwargs):
        """Serialize final communication check and logical transition."""

        with self.coordinator.authorization.lock:

            if not self.supervisor.communication_valid():

                reason = self.supervisor._latch_failure_locked(
                    "COMMUNICATION_TIMEOUT"
                )

                accepted = False

            else:

                accepted, reason = operation(*args, **kwargs)

                if not accepted:

                    reason = self.supervisor._latch_failure_locked(
                        reason
                    )

        if not accepted:
            return self.fail(reason)

        return True, reason

    def authorize_local(
        self,
        mission_id,
        *,
        operator_confirmed,
    ):

        with self.lock:
            accepted, reason = self.check_safety()

            if not accepted:
                return False, reason

            accepted, reason = self.coordinator.authorize_local(
                mission_id,
                operator_confirmed=operator_confirmed,
            )

            if not accepted:
                return self.fail(reason)

            return True, reason

    def start_mission(self, mission_id):

        with self.lock:
            accepted, reason = self.check_active_session()

            if not accepted:
                return False, reason

            accepted, reason = self._guarded_transition(
                self.coordinator.start_mission,
                mission_id
            )

            if not accepted:
                return self.fail(reason)

            return True, reason

    def request_action(
        self,
        mission_id,
        command_id,
        action,
        *,
        simulated_perception_valid,
    ):

        with self.lock:
            accepted, reason = self.check_active_session()

            if not accepted:
                return False, reason

            accepted, reason = self._guarded_transition(
                self.coordinator.request_action,
                mission_id,
                command_id,
                action,
                simulated_perception_valid=(
                    simulated_perception_valid
                ),
            )

            if not accepted:
                return self.fail(reason)

            return True, reason

    def verify_action(
        self,
        mission_id,
        command_id,
        *,
        simulated_stop_verified,
    ):

        with self.lock:
            accepted, reason = self.check_active_session()

            if not accepted:
                return False, reason

            accepted, reason = self._guarded_transition(
                self.coordinator.verify_action,
                mission_id,
                command_id,
                simulated_stop_verified=(
                    simulated_stop_verified
                ),
            )

            if not accepted:
                return self.fail(reason)

            return True, reason

    def complete_mission(
        self,
        mission_id,
        *,
        simulated_goal_verified,
    ):

        with self.lock:
            accepted, reason = self.check_active_session()

            if not accepted:
                return False, reason

            accepted, reason = self._guarded_transition(
                self.coordinator.complete_mission,
                mission_id,
                simulated_goal_verified=(
                    simulated_goal_verified
                ),
            )

            if not accepted:
                return self.fail(reason)

            return True, reason

    def heartbeat(self):

        if not self.supervisor.heartbeat():
            return False

        return True

    def disconnect(self):

        with self.lock:
            accepted, reason = self.coordinator.disconnect()

            if not accepted:
                return self.fail(reason)

            return True, reason

    def status(self):

        with self.lock:
            return {
                "version": "V420.4.4.7b.3",
                "mode": "SUPERVISED_MISSION_SIMULATION",
                "coordinator": self.coordinator.status(),
                "supervisor": self.supervisor.status(),
                "simulated": True,
                "physical_commands_sent": 0,
                "physical_motion_enabled": False,
                "navigation_authorized": False,
            }

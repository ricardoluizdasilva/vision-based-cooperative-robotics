"""V420.4.2.3.1a - Offline mission coordination.

Model-only simulation.
No network, GPIO or physical actuator access.
"""

from src.communication.autonomous_mission_authorization import (
    AutonomousMissionAuthorization,
)


class AutonomousMissionCoordinator:

    def __init__(self, authorization):

        if type(authorization) is not AutonomousMissionAuthorization:
            raise TypeError("AUTONOMOUS_AUTHORIZATION_REQUIRED")

        self.authorization = authorization
        self.lock = authorization.lock

        self.local_mission_id = None

    @property
    def simulated_action(self):

        with self.lock:
            return self.authorization.active_action

    def fail(self, reason):

        with self.lock:
            self.local_mission_id = None

            return self.authorization.fail(reason)

    def check_deadlines(self):

        with self.lock:
            accepted, reason = self.authorization.check_deadlines()

            if not accepted:
                return self.fail(
                    self.authorization.fault_reason or reason
                )

            return True, reason

    def authorize_local(
        self,
        mission_id,
        *,
        operator_confirmed,
    ):

        with self.lock:

            if self.authorization.terminal:
                return False, "SESSION_TERMINAL"

            if (
                self.local_mission_id is not None
                or self.authorization.mission_id is not None
            ):
                return self.fail("LOCAL_AUTHORIZATION_ALREADY_USED")

            if operator_confirmed is not True:
                return self.fail("LOCAL_AUTHORIZATION_DENIED")

            if not self.authorization.valid_id(mission_id):
                return self.fail("INVALID_MISSION_ID")

            accepted, reason = (
                self.authorization.register_local_authorization()
            )

            if not accepted:
                return self.fail(reason)

            self.local_mission_id = mission_id

            return True, "LOCAL_SIMULATION_AUTHORIZED"

    def start_mission(self, mission_id):

        with self.lock:

            if self.authorization.terminal:
                return False, "SESSION_TERMINAL"

            if self.local_mission_id is None:
                return self.fail("LOCAL_AUTHORIZATION_REQUIRED")

            if mission_id != self.local_mission_id:
                return self.fail("MISSION_ID_MISMATCH")

            self.local_mission_id = None

            accepted, reason = self.authorization.start(
                mission_id,
                operator_confirmed=True,
                healthy=True,
                disarmed=True,
            )

            if not accepted:
                return self.fail(reason)

            return True, "SIMULATED_MISSION_STARTED"

    def request_action(
        self,
        mission_id,
        command_id,
        action,
        *,
        simulated_perception_valid,
    ):

        with self.lock:

            accepted, reason = self.check_deadlines()

            if not accepted:
                return False, reason

            if (
                not isinstance(action, str)
                or action not in self.authorization.ACTIONS
            ):
                return self.fail("INVALID_ACTION")

            accepted, reason = self.authorization.authorize(
                mission_id,
                command_id,
                action,
                healthy=True,
                disarmed=True,
                perception_valid=simulated_perception_valid,
            )

            if not accepted:
                return self.fail(reason)

            accepted, reason = self.authorization.consume(
                mission_id,
                command_id,
                action,
                healthy=True,
                disarmed=True,
                perception_valid=simulated_perception_valid,
            )

            if not accepted:
                return self.fail(reason)


            return True, "SIMULATED_ACTION_ACCEPTED"

    def verify_action(
        self,
        mission_id,
        command_id,
        *,
        simulated_stop_verified,
    ):

        with self.lock:

            accepted, reason = self.check_deadlines()

            if not accepted:
                return False, reason

            accepted, reason = self.authorization.confirm_stop(
                mission_id,
                command_id,
                healthy=True,
                software_stopped=True,
                disarmed=True,
                visual_stop_verified=simulated_stop_verified,
            )

            if not accepted:
                return self.fail(reason)


            return True, "SIMULATED_ACTION_VERIFIED"

    def complete_mission(
        self,
        mission_id,
        *,
        simulated_goal_verified,
    ):

        with self.lock:

            accepted, reason = self.check_deadlines()

            if not accepted:
                return False, reason

            accepted, reason = self.authorization.complete(
                mission_id,
                healthy=True,
                disarmed=True,
                goal_verified=simulated_goal_verified,
            )

            if not accepted:
                return self.fail(reason)

            return True, "SIMULATED_MISSION_COMPLETED"

    def disconnect(self):

        with self.lock:

            model = self.authorization.status()

            if model["completed"] and model["fault_reason"] is None:
                return True, "COMPLETED_SESSION_CLOSED"

            return self.fail("COMMUNICATION_LOST")

    def status(self):

        with self.lock:

            model = self.authorization.status()

            return {
                "version": "V420.4.4.7b.4",
                "mode": "AUTONOMOUS_MISSION_SIMULATION",
                "simulated": True,
                "local_authorization_pending": (
                    self.local_mission_id is not None
                    and not model["terminal"]
                ),
                "simulated_action": self.simulated_action,
                "authorization": model,
                "physical_commands_sent": 0,
                "physical_motion_enabled": False,
                "navigation_authorized": False,
            }

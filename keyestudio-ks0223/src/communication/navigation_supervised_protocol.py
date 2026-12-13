"""V413.9 - Independently supervised KRCP simulation.

Mock motor backend only.
Physical operation forbidden.
"""

from src.communication.navigation_lifecycle_protocol import (
    NavigationLifecycleProtocol,
)

from src.communication.navigation_lifecycle_supervisor import (
    NavigationLifecycleSupervisor,
)


class SupervisedNavigationProtocol(NavigationLifecycleProtocol):

    def __init__(self, manager, supervisor):

        if type(supervisor) is not NavigationLifecycleSupervisor:
            raise TypeError("INVALID_SUPERVISOR")

        if supervisor.manager is not manager:
            raise ValueError("SUPERVISOR_MANAGER_MISMATCH")

        super().__init__(manager)

        self.lifecycle_supervisor = supervisor

        self.manager.communication_guard = (
            supervisor.communication_valid
        )

    def _dispatch(self, command_id, command, payload):

        if command in {"STOP", "PING", "STATUS"}:

            response = super()._dispatch(
                command_id,
                command,
                payload,
            )

            if (
                command == "STATUS"
                and response["status"] == "ACK"
            ):

                response["payload"]["supervisor"] = (
                    self.lifecycle_supervisor.status()
                )

            return response

        if not self.lifecycle_supervisor.status()["running"]:

            return self.reject(
                command_id,
                "LIFECYCLE_SUPERVISOR_UNAVAILABLE",
            )

        if command == "MOVE":

            if not self.lifecycle_supervisor.communication_valid():

                return self.reject(
                    command_id,
                    "COMMUNICATION_NOT_VALID",
                )

        if command == "HEARTBEAT":

            if command_id in self.seen_ids:

                return self.reject(
                    command_id,
                    "DUPLICATE_COMMAND_ID",
                )

            self.seen_ids.add(command_id)

            if not self.lifecycle_supervisor.heartbeat():

                return self.reject(
                    command_id,
                    "COMMUNICATION_HEARTBEAT_REJECTED",
                )

            return self.ack(
                command_id,
                {
                    "accepted": True,
                    "supervision": "INDEPENDENT",
                    "simulated": True,
                    "physical_motion_enabled": False,
                    "navigation_authorized": False,
                },
            )

        return super()._dispatch(
            command_id,
            command,
            payload,
        )

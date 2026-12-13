"""V420.4.2.3.2 - Autonomous mission KRCP protocol.

Logical simulation only.
Physical movement is forbidden.
"""

import threading

from src.communication.protocol import (
    KRCPProtocol,
    ProtocolError,
)
from src.communication.supervised_autonomous_mission import (
    SupervisedAutonomousMission,
)


class AutonomousMissionProtocol(KRCPProtocol):

    PAYLOAD_FIELDS = {
        "PING": frozenset(),
        "STATUS": frozenset(),
        "HEARTBEAT": frozenset(),
        "STOP": frozenset(),
        "MISSION_START": frozenset({
            "mission_id",
        }),
        "MISSION_ACTION": frozenset({
            "mission_id",
            "action",
            "simulated_perception_valid",
        }),
        "MISSION_VERIFY": frozenset({
            "mission_id",
            "action_command_id",
            "simulated_stop_verified",
        }),
        "MISSION_COMPLETE": frozenset({
            "mission_id",
            "simulated_goal_verified",
        }),
    }

    COMMANDS = frozenset(PAYLOAD_FIELDS)

    MAX_SEEN_IDS = 100_000

    def __init__(self, mission):

        if type(mission) is not SupervisedAutonomousMission:
            raise TypeError("SUPERVISED_MISSION_REQUIRED")

        super().__init__(mission)

        self.mission = mission
        self.lock = threading.RLock()
        self.seen_ids = set()

    def _validate_request(self, request):

        required = {
            "protocol_version",
            "robot_id",
            "command_id",
            "command",
        }

        allowed = required | {"payload"}

        if (
            not required.issubset(request)
            or not set(request).issubset(allowed)
        ):
            raise ProtocolError("Invalid request fields")

        if not self._valid_command_id(
            request["command_id"]
        ):
            raise ProtocolError("Invalid command_id")

        version = request["protocol_version"]

        if type(version) is not int or version != self.VERSION:
            raise ProtocolError("Unsupported protocol version")

        if request["robot_id"] != self.ROBOT_ID:
            raise ProtocolError("Invalid robot identifier")

        command = request["command"]

        if (
            not isinstance(command, str)
            or command not in self.COMMANDS
        ):
            raise ProtocolError("Unsupported command")

        payload = request.get("payload", {})

        if not isinstance(payload, dict):
            raise ProtocolError("Invalid payload")

        if set(payload) != self.PAYLOAD_FIELDS[command]:
            raise ProtocolError("Invalid payload fields")

        for key in ("mission_id", "action_command_id"):

            if key in payload and not self._valid_command_id(
                payload[key]
            ):
                raise ProtocolError(f"Invalid {key}")

        if command == "MISSION_ACTION":

            action = payload["action"]

            if (
                not isinstance(action, str)
                or action not in {
                    "FORWARD",
                    "TURN_LEFT",
                    "TURN_RIGHT",
                }
            ):
                raise ProtocolError("Invalid simulated action")

        for key in (
            "simulated_perception_valid",
            "simulated_stop_verified",
            "simulated_goal_verified",
        ):

            if key in payload and type(payload[key]) is not bool:
                raise ProtocolError(f"Invalid {key}")

        return command, payload

    def simulation_ack(self, command_id, reason):

        return self.ack(
            command_id,
            {
                "accepted": True,
                "reason": reason,
                "simulated": True,
                "physical_commands_sent": 0,
                "physical_motion_enabled": False,
                "navigation_authorized": False,
            },
        )

    def fail_session(self, reason):

        return self.mission.fail(reason)

    def invalidate_session(self):

        with self.lock:
            return self.mission.disconnect()

    def reject(self, command_id, reason):

        _, original_reason = self.fail_session(reason)

        return self.error(
            command_id,
            "MISSION_COMMAND_REJECTED",
            original_reason,
        )

    def _dispatch(self, command_id, command, payload):

        if command == "STOP":

            self.fail_session("REMOTE_STOP")

            return self.simulation_ack(
                command_id,
                "SESSION_REVOKED",
            )

        if command_id in self.seen_ids:
            return self.reject(
                command_id,
                "DUPLICATE_COMMAND_ID",
            )

        if len(self.seen_ids) >= self.MAX_SEEN_IDS:
            return self.reject(
                command_id,
                "COMMAND_HISTORY_FULL",
            )

        self.seen_ids.add(command_id)

        if command == "PING":

            return self.ack(
                command_id,
                {
                    "response": "PONG",
                    "simulated": True,
                    "physical_motion_enabled": False,
                    "navigation_authorized": False,
                },
            )

        if command == "STATUS":

            return self.ack(
                command_id,
                self.mission.status(),
            )

        if command == "HEARTBEAT":

            if not self.mission.heartbeat():
                return self.reject(
                    command_id,
                    "HEARTBEAT_REJECTED",
                )

            return self.simulation_ack(
                command_id,
                "HEARTBEAT_ACCEPTED",
            )

        return self._dispatch_mission(
            command_id,
            command,
            payload,
        )

    def _dispatch_mission(
        self,
        command_id,
        command,
        payload,
    ):

        mission_id = payload["mission_id"]

        if command == "MISSION_START":

            accepted, reason = self.mission.start_mission(
                mission_id
            )

        elif command == "MISSION_ACTION":

            accepted, reason = self.mission.request_action(
                mission_id,
                command_id,
                payload["action"],
                simulated_perception_valid=payload[
                    "simulated_perception_valid"
                ],
            )

        elif command == "MISSION_VERIFY":

            accepted, reason = self.mission.verify_action(
                mission_id,
                payload["action_command_id"],
                simulated_stop_verified=payload[
                    "simulated_stop_verified"
                ],
            )

        elif command == "MISSION_COMPLETE":

            accepted, reason = self.mission.complete_mission(
                mission_id,
                simulated_goal_verified=payload[
                    "simulated_goal_verified"
                ],
            )

        else:

            return self.reject(
                command_id,
                "UNSUPPORTED_MISSION_COMMAND",
            )

        if not accepted:
            return self.reject(command_id, reason)

        return self.simulation_ack(command_id, reason)

    def process_message(self, raw):

        with self.lock:

            response = super().process_message(raw)

            if response["status"] == "ERROR":

                self.fail_session(
                    response["payload"].get(
                        "code",
                        "PROTOCOL_ERROR",
                    )
                )

            return response

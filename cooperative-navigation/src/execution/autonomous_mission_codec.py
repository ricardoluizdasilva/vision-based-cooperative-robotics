"""V420.4.3.1 - Autonomous mission KRCP codec.

Simulation messages only.
No network or physical actuator access.
"""

import json
import uuid
from types import MappingProxyType

from src.execution.krcp_transport import KRCPMessageCodec


class AutonomousMissionCodec(KRCPMessageCodec):

    PAYLOAD_FIELDS = MappingProxyType({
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
    })

    ALLOWED_COMMANDS = frozenset(PAYLOAD_FIELDS)

    ACTIONS = frozenset({
        "FORWARD",
        "TURN_LEFT",
        "TURN_RIGHT",
    })

    @staticmethod
    def valid_id(value):

        return (
            isinstance(value, str)
            and bool(value.strip())
            and len(value) <= 128
        )

    def validate_payload(self, command, payload):

        if (
            not isinstance(command, str)
            or command not in self.ALLOWED_COMMANDS
        ):
            raise RuntimeError("COMMAND_NOT_ALLOWED")

        if not isinstance(payload, dict):
            raise RuntimeError("INVALID_PAYLOAD")  # noqa: TRY004

        if set(payload) != self.PAYLOAD_FIELDS[command]:
            raise RuntimeError("INVALID_PAYLOAD_FIELDS")

        for key in ("mission_id", "action_command_id"):

            if key in payload and not self.valid_id(
                payload[key]
            ):
                raise RuntimeError(f"INVALID_IDENTIFIER: {key}")

        if command == "MISSION_ACTION":

            action = payload["action"]

            if (
                not isinstance(action, str)
                or action not in self.ACTIONS
            ):
                raise RuntimeError("INVALID_ACTION")

        for key in (
            "simulated_perception_valid",
            "simulated_stop_verified",
            "simulated_goal_verified",
        ):

            if key in payload and type(payload[key]) is not bool:
                raise RuntimeError(f"INVALID_BOOLEAN: {key}")

    def prepare_request(
        self,
        command,
        payload=None,
        *,
        command_id=None,
    ):

        if payload is None:
            payload = {}

        self.validate_payload(command, payload)

        if command_id is None:
            command_id = uuid.uuid4().hex

        if not self.valid_id(command_id):
            raise RuntimeError("INVALID_COMMAND_ID")

        request = {
            "protocol_version": self.PROTOCOL_VERSION,
            "robot_id": self.ROBOT_ID,
            "command_id": command_id,
            "command": command,
            "payload": dict(payload),
        }

        encoded = (
            json.dumps(
                request,
                allow_nan=False,
                separators=(",", ":"),
            ) + "\n"
        ).encode("utf-8")

        if len(encoded) > self.MAX_MESSAGE_SIZE:
            raise RuntimeError("MESSAGE_TOO_LARGE")

        return request, encoded

    @staticmethod
    def unique_object(pairs):

        result = {}

        for key, value in pairs:

            if key in result:
                raise RuntimeError("DUPLICATE_JSON_KEY")

            result[key] = value

        return result

    @staticmethod
    def reject_constant(value):

        raise RuntimeError(f"INVALID_JSON_CONSTANT: {value}")

    def validate_response(self, raw, request):

        if (
            not isinstance(raw, bytes)
            or not raw
            or len(raw) > self.MAX_MESSAGE_SIZE
            or not raw.endswith(b"\n")
            or raw.count(b"\n") != 1
        ):
            raise RuntimeError("INVALID_RESPONSE_FRAMING")

        response = json.loads(
            raw.decode("utf-8"),
            object_pairs_hook=self.unique_object,
            parse_constant=self.reject_constant,
        )

        if not isinstance(response, dict):
            raise RuntimeError("INVALID_RESPONSE_SCHEMA")  # noqa: TRY004

        if set(response) != {
            "protocol_version",
            "robot_id",
            "command_id",
            "status",
            "payload",
        }:
            raise RuntimeError("INVALID_RESPONSE_FIELDS")

        if type(response["protocol_version"]) is not int:
            raise RuntimeError("INVALID_PROTOCOL_VERSION")

        for key in (
            "protocol_version",
            "robot_id",
            "command_id",
        ):

            if response[key] != request[key]:
                raise RuntimeError(
                    f"RESPONSE_MISMATCH: {key}"
                )

        if response["status"] != "ACK":
            raise RuntimeError("COMMAND_REJECTED")

        payload = response["payload"]

        if not isinstance(payload, dict):
            raise RuntimeError("INVALID_RESPONSE_PAYLOAD")  # noqa: TRY004

        if payload.get("simulated") is not True:
            raise RuntimeError("SIMULATION_NOT_CONFIRMED")

        if payload.get("physical_motion_enabled") is not False:
            raise RuntimeError("PHYSICAL_MOTION_NOT_DISABLED")

        if payload.get("navigation_authorized") is not False:
            raise RuntimeError("UNEXPECTED_NAVIGATION_AUTHORIZATION")

        if request["command"] != "PING":

            count = payload.get("physical_commands_sent")

            if type(count) is not int or count != 0:
                raise RuntimeError("INVALID_PHYSICAL_COMMAND_COUNT")

        if request["command"] == "PING":

            if payload.get("response") != "PONG":
                raise RuntimeError("INVALID_PING_RESPONSE")

        elif request["command"] != "STATUS":

            if payload.get("accepted") is not True:
                raise RuntimeError("COMMAND_NOT_ACCEPTED")

            expected = {
                "HEARTBEAT": "HEARTBEAT_ACCEPTED",
                "STOP": "SESSION_REVOKED",
                "MISSION_START": "SIMULATED_MISSION_STARTED",
                "MISSION_ACTION": "SIMULATED_ACTION_ACCEPTED",
                "MISSION_VERIFY": "SIMULATED_ACTION_VERIFIED",
                "MISSION_COMPLETE": "SIMULATED_MISSION_COMPLETED",
            }

            if payload.get("reason") != expected[request["command"]]:
                raise RuntimeError("UNEXPECTED_RESPONSE_REASON")

        return response

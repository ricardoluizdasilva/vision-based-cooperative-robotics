"""V420.4.5b - Temporal KRCP codec.

Simulation messages only.
No physical actuator access.
"""

import re
from types import MappingProxyType

from src.execution.autonomous_mission_codec import (
    AutonomousMissionCodec,
)


class LiveTemporalCodec(AutonomousMissionCodec):

    PAYLOAD_FIELDS = MappingProxyType({
        **AutonomousMissionCodec.PAYLOAD_FIELDS,
        "MISSION_CHALLENGE": frozenset({
            "mission_id",
        }),
        "MISSION_ACTION_LIVE": frozenset({
            "mission_id",
            "action",
            "nonce",
            "visual_session",
            "frame_id",
            "simulated_perception_valid",
        }),
    })

    ALLOWED_COMMANDS = frozenset(PAYLOAD_FIELDS) - {
        "MISSION_ACTION",
    }

    @staticmethod
    def valid_nonce(value):

        return (
            type(value) is str
            and re.fullmatch(r"[0-9a-f]{32}", value)
            is not None
        )

    def validate_payload(self, command, payload):

        super().validate_payload(command, payload)

        if command != "MISSION_ACTION_LIVE":
            return

        if (
            type(payload["action"]) is not str
            or payload["action"] not in self.ACTIONS
        ):
            raise RuntimeError("INVALID_ACTION")

        if not self.valid_nonce(payload["nonce"]):
            raise RuntimeError("INVALID_NONCE")

        if not self.valid_id(payload["visual_session"]):
            raise RuntimeError("INVALID_VISUAL_SESSION")

        if (
            type(payload["frame_id"]) is not int
            or payload["frame_id"] < 1
        ):
            raise RuntimeError("INVALID_FRAME_ID")

        if payload["simulated_perception_valid"] is not True:
            raise RuntimeError("INVALID_PERCEPTION")

    def validate_response(self, raw, request):

        command = request["command"]

        if command not in {
            "MISSION_CHALLENGE",
            "MISSION_ACTION_LIVE",
        }:
            return super().validate_response(
                raw, request
            )

        # Reuse the original envelope, identity,
        # framing and simulation safety checks.
        response = super().validate_response(
            raw,
            {**request, "command": "STATUS"},
        )

        payload = response["payload"]

        if payload.get("accepted") is not True:
            raise RuntimeError("COMMAND_NOT_ACCEPTED")

        if command == "MISSION_ACTION_LIVE":

            if payload.get("reason") != (
                "SIMULATED_LIVE_ACTION_ACCEPTED"
            ):
                raise RuntimeError(
                    "UNEXPECTED_RESPONSE_REASON"
                )

            return response

        if payload.get("reason") != (
            "TEMPORAL_CHALLENGE_ISSUED"
        ):
            raise RuntimeError(
                "UNEXPECTED_RESPONSE_REASON"
            )

        if payload.get("mission_id") != (
            request["payload"]["mission_id"]
        ):
            raise RuntimeError("MISSION_ID_MISMATCH")

        if not self.valid_nonce(payload.get("nonce")):
            raise RuntimeError("INVALID_NONCE")

        if (
            type(payload.get("ttl_ms")) is not int
            or payload["ttl_ms"] != 500
        ):
            raise RuntimeError("INVALID_CHALLENGE_TTL")

        scope = payload.get("allowed_actions")

        if (
            type(scope) is not list
            or not scope
            or any(
                type(action) is not str
                or action not in self.ACTIONS
                for action in scope
            )
            or len(scope) != len(set(scope))
        ):
            raise RuntimeError("INVALID_ACTION_SCOPE")

        return response

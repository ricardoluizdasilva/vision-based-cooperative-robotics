"""V417.5.1 - KRCP message codec.

Offline protocol preparation and response validation.
No network connection or physical motor access.
"""

import json
import uuid


class KRCPMessageCodec:

    PROTOCOL_VERSION = 1
    ROBOT_ID = "keyestudio"
    MAX_MESSAGE_SIZE = 4096

    ALLOWED_COMMANDS = frozenset({
        "PING",
        "STATUS",
    })

    def prepare_request(self, command):

        if command not in self.ALLOWED_COMMANDS:
            raise RuntimeError(
                "PHYSICAL_COMMAND_NOT_AUTHORIZED"
            )

        request = {
            "protocol_version": self.PROTOCOL_VERSION,
            "robot_id": self.ROBOT_ID,
            "command_id": uuid.uuid4().hex,
            "command": command,
            "payload": {},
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

    def validate_response(self, raw, request):

        if (
            not raw
            or len(raw) > self.MAX_MESSAGE_SIZE
            or not raw.endswith(b"\n")
        ):
            raise RuntimeError(
                "INVALID_RESPONSE_FRAMING"
            )

        response = json.loads(raw)

        if not isinstance(response, dict):
            raise RuntimeError("INVALID_RESPONSE_SCHEMA")

        for key in (
            "protocol_version",
            "robot_id",
            "command_id",
        ):

            if response.get(key) != request[key]:
                raise RuntimeError(
                    f"RESPONSE_MISMATCH: {key}"
                )

        if response.get("status") != "ACK":
            raise RuntimeError("COMMAND_REJECTED")

        if not isinstance(
            response.get("payload"), dict
        ):
            raise RuntimeError(
                "INVALID_RESPONSE_PAYLOAD"
            )

        return response

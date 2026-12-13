"""V404.7 - Keyestudio Robot Communication Protocol.

KRCP v1.0.
JSON command validation and dispatch.
Independent of TCP transport and physical GPIO.
"""

import json
import math
import time


class ProtocolError(ValueError):
    """Invalid KRCP request."""


class KRCPProtocol:
    """Validate and dispatch KRCP commands."""

    VERSION = 1
    ROBOT_ID = "keyestudio"

    MAX_MESSAGE_SIZE = 4096
    MAX_COMMAND_ID_LENGTH = 128

    MAX_DUTY = 30
    MAX_DURATION_MS = 200

    COMMANDS = frozenset(
        {
            "PING",
            "STATUS",
            "HEARTBEAT",
            "ARM",
            "DISARM",
            "MOVE",
            "STOP",
            "RESET",
        }
    )

    def __init__(self, executor):
        self.executor = executor
        self.started_at = time.monotonic()

    # ==================================================
    # RESPONSE GENERATION
    # ==================================================

    def make_response(
        self,
        command_id,
        status,
        payload,
    ):
        """Preserve the KRCP V402 response envelope."""

        return {
            "protocol_version": self.VERSION,
            "command_id": command_id,
            "robot_id": self.ROBOT_ID,
            "status": status,
            "payload": payload,
        }

    def ack(self, command_id, payload):
        return self.make_response(
            command_id,
            "ACK",
            payload,
        )

    def error(self, command_id, code, message):
        return self.make_response(
            command_id,
            "ERROR",
            {
                "code": code,
                "message": message,
            },
        )

    # ==================================================
    # JSON VALIDATION
    # ==================================================

    @staticmethod
    def _reject_json_constant(value):
        """Reject non-standard JSON numeric constants."""

        raise ProtocolError(f"Invalid JSON constant: {value}")

    @staticmethod
    def _unique_object(pairs):
        """Reject duplicate JSON object keys."""

        result = {}

        for key, value in pairs:
            if key in result:
                raise ProtocolError(f"Duplicate JSON key: {key}")

            result[key] = value

        return result

    def _decode(self, raw):
        """Decode a bounded UTF-8 JSON request."""

        if not isinstance(raw, bytes):
            raise ProtocolError("Expected bytes")

        if not raw:
            raise ProtocolError("Empty message")

        if len(raw) > self.MAX_MESSAGE_SIZE:
            raise ProtocolError("Message exceeds size limit")

        try:
            request = json.loads(
                raw.decode("utf-8"),
                parse_constant=(self._reject_json_constant),
                object_pairs_hook=(self._unique_object),
            )

        except (
            UnicodeError,
            json.JSONDecodeError,
            RecursionError,
        ) as exc:
            raise ProtocolError("Invalid JSON or UTF-8") from exc

        if not isinstance(request, dict):
            raise ProtocolError("Request must be a JSON object")

        return request

    # ==================================================
    # REQUEST VALIDATION
    # ==================================================

    @classmethod
    def _valid_command_id(cls, value):
        return (
            isinstance(value, str)
            and bool(value.strip())
            and len(value) <= cls.MAX_COMMAND_ID_LENGTH
        )

    def _validate_request(self, request):
        """Validate the KRCP request envelope."""

        command_id = request.get("command_id")

        if not self._valid_command_id(command_id):
            raise ProtocolError("Invalid command_id")

        version = request.get("protocol_version")

        if type(version) is not int or version != self.VERSION:
            raise ProtocolError("Unsupported protocol version")

        if request.get("robot_id") != self.ROBOT_ID:
            raise ProtocolError("Invalid robot identifier")

        command = request.get("command")

        if not isinstance(command, str) or command not in self.COMMANDS:
            raise ProtocolError("Unsupported command")

        payload = request.get("payload", {})

        if not isinstance(payload, dict):
            raise ProtocolError("Payload must be a JSON object")

        if command == "MOVE":
            self._validate_movement(payload)

        elif payload:
            raise ProtocolError("Command does not accept a payload")

        return command, payload

    @classmethod
    def _valid_speed(cls, value):
        return (
            isinstance(value, (int, float))
            and not isinstance(value, bool)
            and -cls.MAX_DUTY <= value <= cls.MAX_DUTY
            and math.isfinite(value)
        )

    def _validate_movement(self, payload):
        """Validate signed differential PWM commands."""

        expected = {
            "left",
            "right",
            "duration_ms",
        }

        if set(payload) != expected:
            raise ProtocolError("MOVE requires left, right and duration_ms")

        if not self._valid_speed(payload["left"]):
            raise ProtocolError("Invalid left motor speed")

        if not self._valid_speed(payload["right"]):
            raise ProtocolError("Invalid right motor speed")

        duration = payload["duration_ms"]

        if type(duration) is not int or not 1 <= duration <= self.MAX_DURATION_MS:
            raise ProtocolError("Invalid movement duration")

    # ==================================================
    # COMMAND DISPATCH
    # ==================================================

    def _dispatch(
        self,
        command_id,
        command,
        payload,
    ):
        """Dispatch a validated request."""

        if command == "PING":
            return self.ack(
                command_id,
                {"response": "PONG"},
            )

        if command == "STATUS":
            status = self.executor.status()

            status = dict(status)

            status["uptime_seconds"] = round(
                time.monotonic() - self.started_at,
                3,
            )

            return self.ack(
                command_id,
                status,
            )

        if command == "HEARTBEAT":
            accepted = self.executor.heartbeat()

            if not accepted:
                return self.error(
                    command_id,
                    "COMMAND_REJECTED",
                    "Heartbeat not accepted",
                )

            return self.ack(
                command_id,
                {"response": "ALIVE"},
            )

        if command == "MOVE":
            accepted = self.executor.move(
                payload["left"],
                payload["right"],
                payload["duration_ms"],
            )

        else:
            handlers = {
                "ARM": self.executor.arm,
                "DISARM": self.executor.disarm,
                "STOP": self.executor.stop,
                "RESET": self.executor.reset,
            }

            accepted = handlers[command]()

        if not accepted:
            return self.error(
                command_id,
                "COMMAND_REJECTED",
                f"{command} rejected by executor",
            )

        return self.ack(
            command_id,
            {"accepted": True},
        )

    # ==================================================
    # PUBLIC MESSAGE INTERFACE
    # ==================================================

    def process_message(self, raw):
        """Validate and process one JSON message."""

        command_id = None

        try:
            request = self._decode(raw)

            candidate = request.get("command_id")

            if self._valid_command_id(candidate):
                command_id = candidate

            command, payload = self._validate_request(request)

        except ProtocolError as exc:
            return self.error(
                command_id,
                "INVALID_REQUEST",
                str(exc),
            )

        try:
            return self._dispatch(
                command_id,
                command,
                payload,
            )

        except Exception:
            # An unexpected executor error must
            # revoke movement authorization.
            try:
                self.executor.disconnect()

            except Exception:
                return self.error(
                    command_id,
                    "STOP_UNCONFIRMED",
                    "Executor failure; disconnect failed",
                )

            return self.error(
                command_id,
                "INTERNAL_ERROR",
                "Executor failure; disconnect requested",
            )

    @staticmethod
    def encode_response(response):
        """Encode a JSON response as UTF-8 NDJSON."""

        return (
            json.dumps(
                response,
                separators=(",", ":"),
                ensure_ascii=True,
                allow_nan=False,
            )
            + "\n"
        ).encode("utf-8")

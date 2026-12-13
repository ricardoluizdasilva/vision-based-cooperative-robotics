"""V420.4.5b - Temporal mission protocol.

Simulation only.
No physical motor or GPIO access.
"""

from src.communication.autonomous_mission_protocol import (
    AutonomousMissionProtocol,
)
from src.communication.live_temporal_authorization import (
    LiveTemporalAuthorization,
)
from src.communication.protocol import ProtocolError


class LiveTemporalProtocol(AutonomousMissionProtocol):

    PAYLOAD_FIELDS = {
        **AutonomousMissionProtocol.PAYLOAD_FIELDS,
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
    }

    COMMANDS = frozenset(PAYLOAD_FIELDS)

    def __init__(
        self,
        mission,
        *,
        mission_id,
        operator_confirmed,
        clock=None,
    ):

        super().__init__(mission)

        if operator_confirmed is not True:
            raise RuntimeError(
                "LOCAL_CONFIRMATION_REQUIRED"
            )

        if not self._valid_command_id(mission_id):
            raise ValueError("INVALID_MISSION_ID")

        self.expected_mission_id = mission_id

        self.temporal = (
            LiveTemporalAuthorization()
            if clock is None
            else LiveTemporalAuthorization(clock=clock)
        )

        self.started = False

    def _validate_request(self, request):

        command, payload = super()._validate_request(
            request
        )

        if command == "MISSION_ACTION_LIVE":

            for key in ("nonce", "visual_session"):

                if not self._valid_command_id(
                    payload[key]
                ):
                    raise ProtocolError(
                        f"Invalid {key}"
                    )

            if (
                type(payload["frame_id"]) is not int
                or payload["frame_id"] < 1
            ):
                raise ProtocolError("Invalid frame_id")

            action = payload["action"]

            if (
                type(action) is not str
                or action not in self.temporal.ACTIONS
            ):
                raise ProtocolError("Invalid action")

        return command, payload

    def fail_session(self, reason):

        self.temporal.fail(reason)

        return super().fail_session(reason)

    def invalidate_session(self):

        with self.lock:

            self.temporal.disconnect()

            return super().invalidate_session()

    def _dispatch(self, command_id, command, payload):

        if (
            command not in {"STOP", "STATUS", "PING"}
            and self.temporal.pending is not None
        ):

            accepted, reason = (
                self.temporal.check_deadline()
            )

            if not accepted:
                return self.reject(command_id, reason)

        return super()._dispatch(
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

        if mission_id != self.expected_mission_id:
            return self.reject(
                command_id,
                "MISSION_ID_MISMATCH",
            )

        if command == "MISSION_ACTION":
            return self.reject(
                command_id,
                "TEMPORAL_AUTHORIZATION_REQUIRED",
            )

        if command == "MISSION_START":

            if self.started:
                return self.reject(
                    command_id,
                    "MISSION_ALREADY_STARTED",
                )

            response = super()._dispatch_mission(
                command_id,
                command,
                payload,
            )

            self.started = response["status"] == "ACK"

            return response

        if not self.started:
            return self.reject(
                command_id,
                "MISSION_NOT_STARTED",
            )

        if command == "MISSION_CHALLENGE":

            accepted, reason = (
                self.mission.check_active_session()
            )

            if not accepted:
                return self.reject(command_id, reason)

            accepted, grant = self.temporal.issue(
                mission_id=mission_id,
                allowed_actions=(
                    "FORWARD",
                    "TURN_LEFT",
                    "TURN_RIGHT",
                ),
                operator_confirmed=True,
                healthy=True,
                disarmed=True,
            )

            if not accepted:
                return self.reject(command_id, grant)

            return self.ack(
                command_id,
                {
                    "accepted": True,
                    "reason": "TEMPORAL_CHALLENGE_ISSUED",
                    "mission_id": mission_id,
                    "nonce": grant["nonce"],
                    "ttl_ms": grant["ttl_ms"],
                    "allowed_actions": (
                        grant["allowed_actions"]
                    ),
                    "simulated": True,
                    "physical_commands_sent": 0,
                    "physical_motion_enabled": False,
                    "navigation_authorized": False,
                },
            )

        if command == "MISSION_ACTION_LIVE":

            accepted, reason = (
                self.mission.check_active_session()
            )

            if not accepted:
                return self.reject(command_id, reason)

            accepted, reason = self.temporal.consume(
                mission_id=mission_id,
                action=payload["action"],
                nonce=payload["nonce"],
                command_id=command_id,
                visual_session=payload["visual_session"],
                frame_id=payload["frame_id"],
                simulated_perception_valid=payload[
                    "simulated_perception_valid"
                ],
                healthy=True,
                disarmed=True,
            )

            if not accepted:
                return self.reject(command_id, reason)

            accepted, reason = self.mission.request_action(
                mission_id,
                command_id,
                payload["action"],
                simulated_perception_valid=True,
            )

            if not accepted:
                return self.reject(command_id, reason)

            return self.simulation_ack(
                command_id,
                "SIMULATED_LIVE_ACTION_ACCEPTED",
            )

        if (
            command in {
                "MISSION_VERIFY",
                "MISSION_COMPLETE",
            }
            and self.temporal.consumed is None
        ):
            return self.reject(
                command_id,
                "TEMPORAL_ACTION_REQUIRED",
            )

        return super()._dispatch_mission(
            command_id,
            command,
            payload,
        )

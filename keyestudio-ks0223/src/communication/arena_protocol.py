"""Experimental single-pulse policy for KRCP.

Contract validation only.
Does not initialize physical hardware.
"""

import threading

from src.communication.protocol import (
    KRCPProtocol,
    ProtocolError,
)


class ArenaProtocol(KRCPProtocol):

    MAX_DURATION_MS = 100

    ACTIONS = {
        "FORWARD": (30, 30, 100),
        "TURN_LEFT": (-30, 30, 100),
        "TURN_RIGHT": (30, -30, 100),
    }

    def __init__(self, executor, *, action, physical=False):

        super().__init__(executor)

        if action not in self.ACTIONS:
            raise ValueError("INVALID_EXPERIMENT_ACTION")

        if type(physical) is not bool:
            raise ValueError("INVALID_PHYSICAL_MODE")

        self.physical = physical
        self.action = action
        self.expected_command = self.ACTIONS[action]

        self.arm_consumed = False
        self.pulse_consumed = False
        self.terminal = False
        self.disconnect_requested = False

        self.policy_lock = threading.RLock()

    def _validate_movement(self, payload):

        super()._validate_movement(payload)

        if type(payload["left"]) is not int:
            raise ProtocolError("Integer motor value required")

        if type(payload["right"]) is not int:
            raise ProtocolError("Integer motor value required")

        actual = (
            payload["left"],
            payload["right"],
            payload["duration_ms"],
        )

        if actual != self.expected_command:
            raise ProtocolError(
                "MOVE does not match the authorized action"
            )

    def _dispatch(self, command_id, command, payload):

        with self.policy_lock:

            if command == "STATUS":

                response = super()._dispatch(
                    command_id, command, payload
                )

                response["payload"]["arena_policy"] = {
                    "action": self.action,
                    "mode": (
                        "PHYSICAL_CHARACTERIZATION"
                        if self.physical
                        else "SIMULATION_ONLY"
                    ),
                    "physical_motion_enabled": (
                        self.physical
                    ),
                    "navigation_authorized": False,
                    "arm_consumed": self.arm_consumed,
                    "pulse_consumed": self.pulse_consumed,
                    "terminal": self.terminal,
                }

                return response

            if command == "RESET":

                return self.error(
                    command_id,
                    "RESET_FORBIDDEN",
                    "Restart requires local intervention",
                )

            if command in {"STOP", "DISARM"}:

                self.terminal = True

                return super()._dispatch(
                    command_id, command, payload
                )

            if command == "ARM":

                if self.terminal or self.arm_consumed:

                    return self.error(
                        command_id,
                        "ARM_ALREADY_CONSUMED",
                        "Only one ARM attempt is allowed",
                    )

                self.arm_consumed = True

                response = super()._dispatch(
                    command_id, command, payload
                )

                if response["status"] != "ACK":
                    self.terminal = True

                return response

            if command == "MOVE":

                if (
                    self.terminal
                    or not self.arm_consumed
                    or self.pulse_consumed
                ):

                    return self.error(
                        command_id,
                        "MOVE_FORBIDDEN",
                        "Single-pulse authorization unavailable",
                    )

                self.pulse_consumed = True

                response = super()._dispatch(
                    command_id, command, payload
                )

                if response["status"] != "ACK":
                    self.terminal = True

                return response

            return super()._dispatch(
                command_id, command, payload
            )

    def process_message(self, raw):

        with self.policy_lock:

            response = super().process_message(raw)

            if response["status"] == "ERROR":

                self.terminal = True

                try:
                    self.invalidate_session()

                except Exception:

                    return self.error(
                        response["command_id"],
                        "STOP_UNCONFIRMED",
                        "Cancellation could not be confirmed",
                    )

            return response

    def invalidate_session(self):

        with self.policy_lock:

            self.terminal = True

            if not self.disconnect_requested:

                self.executor.disconnect()

                self.disconnect_requested = True

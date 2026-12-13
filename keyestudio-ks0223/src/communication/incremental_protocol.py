"""V411.2 - Incremental KRCP simulation protocol.

No GPIO access.
No physical motor authorization.
"""

import threading
import time

from src.communication.protocol import (
    KRCPProtocol,
    ProtocolError,
)

from src.communication.incremental_policy import (
    IncrementalPolicy,
)


class IncrementalSimulatedExecutor:

    def __init__(self, clock=time.monotonic):

        self.clock = clock
        self.state = "DISARMED"

        self.deadline = None
        self.last_heartbeat = None

        self.healthy = True
        self.moves = []

    def advance(self):

        now = self.clock()

        if self.state in {"READY", "MOVING"}:

            if (
                self.last_heartbeat is None
                or now - self.last_heartbeat >= 0.5
            ):

                self.disconnect()
                return

        if (
            self.state == "MOVING"
            and now >= self.deadline
        ):

            self.state = "READY"
            self.deadline = None

    def status(self):

        self.advance()

        return {
            "state": self.state,
            "stopped": self.state in {
                "READY",
                "DISARMED",
            },
            "stop_pending": self.state == "MOVING",
            "healthy": self.healthy,
            "simulated": True,
            "physical_motion_enabled": False,
        }

    def heartbeat(self):

        self.advance()

        if not self.healthy:
            return False

        self.last_heartbeat = self.clock()

        return True

    def arm(self):

        if self.state != "DISARMED":
            return False

        if not self.healthy:
            return False

        if (
            self.last_heartbeat is None
            or self.clock() - self.last_heartbeat >= 0.5
        ):
            return False

        self.state = "READY"

        return True

    def move(self, left, right, duration_ms):

        self.advance()

        if self.state != "READY":
            return False

        if not self.healthy:
            return False

        if (
            left,
            right,
            duration_ms,
        ) not in IncrementalPolicy.ACTIONS.values():

            return False

        self.moves.append(
            (left, right, duration_ms)
        )

        self.deadline = (
            self.clock() + duration_ms / 1000
        )

        self.state = "MOVING"

        return True

    def stop(self):

        self.state = "DISARMED"
        self.deadline = None

        return True

    def disarm(self):

        return self.stop()

    def reset(self):

        return False

    def disconnect(self):

        self.healthy = False
        self.state = "FAULT"
        self.deadline = None


class IncrementalProtocol(KRCPProtocol):

    MAX_DURATION_MS = 100

    def __init__(self, executor, max_pulses=10):

        if type(executor) is not IncrementalSimulatedExecutor:

            raise TypeError(
                "SIMULATED_EXECUTOR_REQUIRED"
            )

        super().__init__(executor)

        self.policy = IncrementalPolicy(
            max_pulses=max_pulses
        )

        self.lock = threading.RLock()
        self.seen_ids = set()

    def fail_session(self, reason):

        self.policy.fail(reason)
        self.executor.disconnect()

    def _validate_movement(self, payload):

        super()._validate_movement(payload)

        values = (
            payload["left"],
            payload["right"],
            payload["duration_ms"],
        )

        if any(type(value) is not int for value in values):

            raise ProtocolError(
                "INTEGER_COMMAND_REQUIRED"
            )

        if values not in self.policy.ACTIONS.values():

            raise ProtocolError(
                "ACTION_NOT_CHARACTERIZED"
            )

    def _dispatch(self, command_id, command, payload):

        state = self.executor.status()

        if not state["healthy"]:

            self.fail_session("EXECUTOR_UNHEALTHY")

        if command == "STATUS":

            pending = self.policy.pending_command

            if (
                pending is not None
                and not self.policy.terminal
                and state["state"] == "READY"
                and state["stopped"]
                and not state["stop_pending"]
            ):

                accepted, reason = (
                    self.policy.confirm_stop(
                        pending,
                        stopped=True,
                        healthy=state["healthy"],
                    )
                )

                if not accepted:

                    self.fail_session(reason)

            response = super()._dispatch(
                command_id,
                command,
                payload,
            )

            response["payload"][
                "incremental_policy"
            ] = self.policy.status()

            return response

        if command in {"STOP", "DISARM"}:

            self.policy.stop()

            if not self.executor.healthy:

                return self.error(
                    command_id,
                    "SESSION_FAULT",
                    "Authorization revoked",
                )

            return super()._dispatch(
                command_id,
                command,
                payload,
            )

        if command == "PING":

            return super()._dispatch(
                command_id,
                command,
                payload,
            )

        if self.policy.terminal:

            return self.error(
                command_id,
                "SESSION_TERMINAL",
                "Authorization revoked",
            )

        if command == "RESET":

            self.fail_session("RESET_FORBIDDEN")

            return self.error(
                command_id,
                "RESET_FORBIDDEN",
                "Remote reset is disabled",
            )

        if command == "ARM":

            accepted, reason = self.policy.arm(
                stopped=state["stopped"],
                healthy=state["healthy"],
            )

        elif command == "MOVE":

            accepted, reason = self.policy.request(
                command_id,
                payload["left"],
                payload["right"],
                payload["duration_ms"],
                stopped=state["stopped"],
                healthy=state["healthy"],
            )

        else:

            accepted = True
            reason = "ALLOWED"

        if not accepted:

            self.fail_session(reason)

            return self.error(
                command_id,
                "COMMAND_REJECTED",
                reason,
            )

        return super()._dispatch(
            command_id,
            command,
            payload,
        )

    def process_message(self, raw):

        with self.lock:

            command_id = None

            try:

                request = self._decode(raw)

                candidate = request.get("command_id")

                if self._valid_command_id(candidate):
                    command_id = candidate

                command, _ = self._validate_request(
                    request
                )

                command_id = request["command_id"]

                if command not in {"STOP", "DISARM"}:

                    if command_id in self.seen_ids:

                        self.fail_session(
                            "DUPLICATE_COMMAND"
                        )

                        return self.error(
                            command_id,
                            "DUPLICATE_COMMAND",
                            "Session terminated",
                        )

                    self.seen_ids.add(command_id)

                response = super().process_message(raw)

                if response["status"] == "ERROR":

                    self.fail_session(
                        response["payload"].get(
                            "code",
                            "PROTOCOL_ERROR",
                        )
                    )

                return response

            except Exception as error:

                self.fail_session(
                    "INVALID_REQUEST"
                )

                return self.error(
                    command_id,
                    "INVALID_REQUEST",
                    str(error),
                )

    def invalidate_session(self):

        with self.lock:

            self.fail_session(
                "COMMUNICATION_LOST"
            )

"""V411.9.1 - Bench authorization protocol simulation.

No physical GPIO or motor access.
Local authorization is independent of TCP requests.
"""

from src.communication.incremental_protocol import (
    IncrementalProtocol,
    IncrementalSimulatedExecutor,
)

from src.communication.bench_authorization import (
    BenchAuthorization,
)


class BenchSimulationProtocol(IncrementalProtocol):

    ACTION_MAP = {
        (30, 30, 100): "FORWARD",
        (-30, 30, 100): "TURN_LEFT",
        (30, -30, 100): "TURN_RIGHT",
    }

    def __init__(self, executor, clock=None):

        if type(executor) is not IncrementalSimulatedExecutor:
            raise TypeError("SIMULATED_EXECUTOR_REQUIRED")

        super().__init__(
            executor,
            max_pulses=3,
        )

        self.authorization = (
            BenchAuthorization()
            if clock is None
            else BenchAuthorization(clock=clock)
        )

    def fail_session(self, reason):

        self.authorization.fail(reason)

        super().fail_session(reason)

    def authorize_local(
        self,
        command_id,
        action,
        *,
        operator_confirmed,
    ):

        with self.lock:

            state = self.executor.status()

            if (
                self.policy.terminal
                or self.authorization.terminal
                or state["healthy"] is not True
                or state["state"] != "READY"
                or state["stopped"] is not True
                or state["stop_pending"] is not False
                or self.policy.pending_command is not None
            ):

                self.fail_session("UNSAFE_AUTHORIZATION_STATE")

                return False, "UNSAFE_AUTHORIZATION_STATE"

            accepted, reason = self.authorization.authorize(
                command_id,
                action,
                operator_confirmed=operator_confirmed,
            )

            if not accepted:
                self.fail_session(reason)

            return accepted, reason

    def confirm_local_stop(
        self,
        command_id,
        *,
        operator_stopped,
    ):

        with self.lock:

            state = self.executor.status()

            stopped = (
                state["healthy"] is True
                and state["state"] == "READY"
                and state["stopped"] is True
                and state["stop_pending"] is False
                and self.policy.pending_command is None
                and command_id in self.policy.completed_commands
            )

            accepted, reason = self.authorization.confirm_stop(
                command_id,
                software_stopped=stopped,
                operator_stopped=operator_stopped,
            )

            if not accepted:
                self.fail_session(reason)

            return accepted, reason

    def _dispatch(self, command_id, command, payload):

        if command in {"STOP", "DISARM"}:

            self.authorization.fail("SESSION_TERMINATED")

            return super()._dispatch(
                command_id, command, payload
            )

        if command == "MOVE":

            action = self.ACTION_MAP.get((
                payload["left"],
                payload["right"],
                payload["duration_ms"],
            ))

            if action is None:

                self.fail_session("INVALID_ACTION")

                return self.error(
                    command_id,
                    "INVALID_ACTION",
                    "Action not characterized",
                )

            accepted, reason = self.authorization.consume(
                command_id,
                action,
            )

            if not accepted:

                self.fail_session(reason)

                return self.error(
                    command_id,
                    "AUTHORIZATION_REJECTED",
                    reason,
                )

        response = super()._dispatch(
            command_id,
            command,
            payload,
        )

        if command == "STATUS" and response["status"] == "ACK":

            response["payload"]["bench_authorization"] = (
                self.authorization.status()
            )

        return response

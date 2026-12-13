"""V413.7 - Bench lifecycle KRCP integration.

Simulation only.
No physical GPIO initialization.
"""

import threading

from src.communication.protocol import KRCPProtocol

from src.communication.bench_lifecycle_guarded_simulation import (
    GuardedBenchLifecycleSimulation,
)

from src.communication.physical_bench_policy import (
    BenchState,
)


class BenchLifecycleProtocol(KRCPProtocol):

    ACTION_MAP = {
        (30, 30, 100): "FORWARD",
        (-30, 30, 100): "TURN_LEFT",
        (30, -30, 100): "TURN_RIGHT",
    }

    def __init__(self, manager):

        if type(manager) is not GuardedBenchLifecycleSimulation:

            raise TypeError(
                "GUARDED_SIMULATION_MANAGER_REQUIRED"
            )

        super().__init__(manager.executor)

        self.manager = manager

        self.lock = threading.RLock()

        self.seen_ids = set()

    def invalidate_session(self):

        with self.lock:

            return self.manager.disconnect()

    def reject(self, command_id, reason):

        self.manager.fail(reason)

        return self.error(
            command_id,
            "BENCH_COMMAND_REJECTED",
            reason,
        )

    def authorize_local(
        self,
        command_id,
        action,
        *,
        operator_confirmed,
    ):

        with self.lock:

            return self.manager.authorize_local(
                command_id,
                action,
                operator_confirmed=operator_confirmed,
            )

    def verify_local_stop(
        self,
        command_id,
        *,
        operator_stopped,
    ):

        with self.lock:

            return self.manager.verify_local_stop(
                command_id,
                operator_stopped=operator_stopped,
            )

    def _dispatch(
        self,
        command_id,
        command,
        payload,
    ):

        if command == "STOP":

            self.manager.fail("REMOTE_STOP")

            return self.ack(
                command_id,
                {
                    "accepted": True,
                    "session_terminal": True,
                },
            )

        if command_id in self.seen_ids:

            return self.reject(
                command_id,
                "DUPLICATE_COMMAND_ID",
            )

        self.seen_ids.add(command_id)

        if command == "PING":

            return super()._dispatch(
                command_id,
                command,
                payload,
            )

        if command == "STATUS":

            return self.ack(
                command_id,
                self.manager.status(),
            )

        if command in {
            "ARM",
            "DISARM",
            "RESET",
        }:

            return self.reject(
                command_id,
                "REMOTE_STATE_TRANSITION_FORBIDDEN",
            )

        if self.manager.policy.state == BenchState.FAULT:

            return self.reject(
                command_id,
                "SESSION_FAULT",
            )

        if command == "HEARTBEAT":

            accepted, reason = self.manager.tick()

            if not accepted:

                return self.reject(
                    command_id,
                    reason,
                )

            return self.ack(
                command_id,
                {
                    "accepted": True,
                    "policy_state": (
                        self.manager.policy.state.value
                    ),
                },
            )

        if command == "MOVE":

            action = self.ACTION_MAP.get((
                payload["left"],
                payload["right"],
                payload["duration_ms"],
            ))

            if action is None:

                return self.reject(
                    command_id,
                    "INVALID_BENCH_ACTION",
                )

            accepted, reason = (
                self.manager.execute_authorized(
                    command_id,
                    action,
                )
            )

            if not accepted:

                return self.reject(
                    command_id,
                    reason,
                )

            return self.ack(
                command_id,
                {
                    "accepted": True,
                    "simulated": True,
                    "action": action,
                    "navigation_authorized": False,
                },
            )

        return self.reject(
            command_id,
            "UNSUPPORTED_BENCH_COMMAND",
        )

    def process_message(self, raw):

        with self.lock:

            response = super().process_message(raw)

            if response["status"] == "ERROR":

                self.manager.fail(
                    "PROTOCOL_ERROR"
                )

            return response

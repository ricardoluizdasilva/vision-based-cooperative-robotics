"""V413.5 - Bench lifecycle integration simulation.

No physical GPIO or motor access.
"""

import threading
import time

from src.communication.physical_bench_policy import (
    PhysicalBenchPolicy,
    BenchState,
)

from src.communication.incremental_protocol import (
    IncrementalSimulatedExecutor,
)


class BenchLifecycleSimulation:

    ACTIONS = {
        "FORWARD": (30, 30, 100),
        "TURN_LEFT": (-30, 30, 100),
        "TURN_RIGHT": (30, -30, 100),
    }

    def __init__(self, executor, clock=None):

        if type(executor) is not IncrementalSimulatedExecutor:
            raise TypeError("SIMULATED_EXECUTOR_REQUIRED")

        self.executor = executor
        self.clock = clock or time.monotonic

        self.policy = PhysicalBenchPolicy(
            clock=self.clock
        )

        self.lock = threading.RLock()

        self.authorization_deadline = None
        self.active_action = None
        self.movement_deadline = None

        self.communication_guard = None

    def fail(self, reason):

        with self.lock:

            self.policy.fail(reason)

            try:
                self.executor.stop()
            finally:
                self.executor.disconnect()

            return False, reason

    def require(self, condition, reason):

        if not condition:
            raise RuntimeError(reason)

    def state(self):

        state = self.executor.status()

        self.require(
            state.get("simulated") is True
            and state.get(
                "physical_motion_enabled"
            ) is False,
            "NON_SIMULATED_EXECUTOR",
        )

        return state

    def authorize_local(
        self,
        command_id,
        action,
        *,
        operator_confirmed,
    ):

        with self.lock:

            try:

                state = self.state()

                accepted, reason = self.policy.authorize(
                    command_id,
                    action,
                    operator_confirmed=operator_confirmed,
                    healthy=state["healthy"],
                    disarmed=(
                        state["state"] == "DISARMED"
                        and state["stopped"] is True
                        and state["stop_pending"] is False
                    ),
                )

                self.require(accepted, reason)

                self.authorization_deadline = (
                    self.policy.authorization.pending[
                        "expires_at"
                    ]
                )

                self.active_action = action

                return True, reason

            except Exception as error:

                return self.fail(str(error))

    def execute_authorized(self, command_id, action):

        with self.lock:

            try:

                self.require(
                    action in self.ACTIONS,
                    "INVALID_ACTION",
                )

                state = self.state()

                accepted, reason = self.policy.request_arm(
                    command_id,
                    action,
                    healthy=state["healthy"],
                    disarmed=(
                        state["state"] == "DISARMED"
                        and state["stopped"] is True
                        and state["stop_pending"] is False
                    ),
                )

                self.require(accepted, reason)

                self.require(
                    self.executor.heartbeat(),
                    "HEARTBEAT_REJECTED",
                )

                self.require(
                    self.executor.arm(),
                    "ARM_REJECTED",
                )

                state = self.state()

                accepted, reason = self.policy.confirm_arm(
                    command_id,
                    healthy=state["healthy"],
                    ready=state["state"] == "READY",
                    stopped=(
                        state["stopped"] is True
                        and state["stop_pending"] is False
                    ),
                )

                self.require(accepted, reason)

                self.require(
                    self.clock()
                    < self.authorization_deadline,
                    "AUTHORIZATION_EXPIRED_BEFORE_MOVE",
                )

                self.require(
                    action == self.active_action,
                    "ACTION_MISMATCH",
                )

                left, right, duration = self.ACTIONS[action]

                if self.communication_guard is not None:

                    self.require(
                        self.communication_guard() is True,
                        "COMMUNICATION_EXPIRED_BEFORE_MOVE",
                    )

                accepted = self.executor.move(
                    left,
                    right,
                    duration,
                )

                accepted, reason = (
                    self.policy.record_movement(
                        command_id,
                        accepted=accepted,
                    )
                )

                self.require(accepted, reason)

                self.movement_deadline = (
                    self.clock() + 0.4
                )

                return True, "SIMULATED_MOVEMENT_ACCEPTED"

            except Exception as error:

                return self.fail(str(error))

    def tick(self):

        with self.lock:

            try:

                if self.policy.state == BenchState.FAULT:

                    return False, "SESSION_FAULT"

                if self.policy.state == BenchState.COMPLETED:

                    return True, "COMPLETED"

                state = self.state()

                self.require(
                    state["healthy"] is True,
                    "EXECUTOR_UNHEALTHY",
                )

                if self.policy.state == BenchState.AUTHORIZED:

                    self.require(
                        self.clock()
                        < self.authorization_deadline,
                        "AUTHORIZATION_EXPIRED",
                    )

                if self.policy.state != BenchState.MOVING:

                    self.require(
                        state["state"] == "DISARMED"
                        and state["stopped"] is True
                        and state["stop_pending"] is False,
                        "UNEXPECTED_EXECUTOR_STATE",
                    )

                    return True, self.policy.state.value

                self.require(
                    self.clock() < self.movement_deadline,
                    "STOP_CONFIRMATION_TIMEOUT",
                )

                self.require(
                    self.executor.heartbeat(),
                    "HEARTBEAT_REJECTED",
                )

                if state["state"] == "MOVING":

                    return True, "MOVING"

                cid = self.policy.active_command

                accepted, reason = (
                    self.policy.confirm_software_stop(
                        cid,
                        healthy=state["healthy"],
                        stopped=(
                            state["state"] == "READY"
                            and state["stopped"] is True
                            and state["stop_pending"] is False
                        ),
                    )
                )

                self.require(accepted, reason)

                self.require(
                    self.executor.disarm(),
                    "DISARM_REJECTED",
                )

                state = self.state()

                accepted, reason = (
                    self.policy.confirm_disarm(
                        cid,
                        healthy=state["healthy"],
                        disarmed=(
                            state["state"] == "DISARMED"
                            and state["stopped"] is True
                            and state["stop_pending"] is False
                        ),
                    )
                )

                self.require(accepted, reason)

                return True, "VERIFY_PENDING"

            except Exception as error:

                return self.fail(str(error))

    def verify_local_stop(
        self,
        command_id,
        *,
        operator_stopped,
    ):

        with self.lock:

            try:

                state = self.state()

                accepted, reason = (
                    self.policy.verify_local_stop(
                        command_id,
                        operator_stopped=operator_stopped,
                        healthy=state["healthy"],
                        disarmed=(
                            state["state"] == "DISARMED"
                            and state["stopped"] is True
                            and state["stop_pending"] is False
                        ),
                    )
                )

                self.require(accepted, reason)

                self.active_action = None
                self.authorization_deadline = None
                self.movement_deadline = None

                return True, reason

            except Exception as error:

                return self.fail(str(error))

    def disconnect(self):

        return self.fail("COMMUNICATION_LOST")

    def status(self):

        with self.lock:

            return {
                "executor": self.state(),
                "policy": self.policy.status(),
                "simulated": True,
                "physical_motion_enabled": False,
                "navigation_authorized": False,
            }

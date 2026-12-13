"""Simulation-only execution coordinator."""

from src.execution.models import (
    MotorCommand,
    validate_command,
)
from src.execution.simulated import SimulatedExecutor
from src.safety.models import MotionRequest


class ExecutionCoordinator:

    def __init__(
        self,
        supervisor,
        executors,
        clock,
    ):

        if set(executors) != {"0", "1"}:
            raise ValueError("TWO_EXECUTORS_REQUIRED")

        if not all(
            type(executor) is SimulatedExecutor
            for executor in executors.values()
        ):
            raise ValueError("SIMULATED_EXECUTORS_ONLY")

        if any(
            key != executor.robot_id
            for key, executor in executors.items()
        ):
            raise ValueError("EXECUTOR_ID_MISMATCH")

        self.supervisor = supervisor
        self.executors = executors
        self.clock = clock

        self.active_robot = None
        self.fault_latched = False

        self.events = []

    def record(self, event, **details):

        self.events.append({
            "event": event,
            "timestamp_ns": self.clock(),
            **details,
        })

    def emergency_stop(self, reason):

        self.fault_latched = True

        self.supervisor.fault(reason)

        for executor in self.executors.values():
            executor.stop()

        self.active_robot = None

        self.record(
            "EMERGENCY_STOP_ALL",
            reason=reason,
        )

        return False

    def statuses(self):

        return {
            robot_id: executor.poll()
            for robot_id, executor
            in self.executors.items()
        }

    def communication_ok(self, statuses):

        return all(
            status.connected
            and status.state != "FAULT"
            for status in statuses.values()
        )

    def both_stopped(self, statuses):

        return all(
            status.stopped
            and not status.stop_pending
            for status in statuses.values()
        )

    def initialize(self):

        if self.fault_latched:
            return False

        try:

            for executor in self.executors.values():

                executor.connect()
                executor.heartbeat()
                executor.arm()

            self.record("EXECUTORS_INITIALIZED")

            return True

        except Exception as error:

            return self.emergency_stop(
                str(error)
            )

    def arm_supervisor(self, perception):

        if self.fault_latched:
            return False

        statuses = self.statuses()

        decision = self.supervisor.arm(
            perception,
            communication_ok=self.communication_ok(
                statuses
            ),
            both_stopped=self.both_stopped(
                statuses
            ),
            now_ns=self.clock(),
        )

        self.record(
            "SUPERVISOR_ARM",
            decision=decision.to_dict(),
        )

        if decision.state != "READY":

            return self.emergency_stop(
                decision.reason
            )

        return True

    def request_motion(
        self,
        request,
        command,
        perception,
        obstacles,
    ):

        if self.fault_latched:
            return False

        if self.active_robot is not None:

            return self.emergency_stop(
                "CONCURRENT_EXECUTION_REQUEST"
            )

        try:

            if not isinstance(request, MotionRequest):
                raise ValueError("INVALID_MOTION_REQUEST")

            if not isinstance(command, MotorCommand):
                raise ValueError("INVALID_MOTOR_COMMAND")

            if request.robot_id != command.robot_id:
                raise ValueError("ROBOT_ID_MISMATCH")

            if request.duration_ms != command.duration_ms:
                raise ValueError("DURATION_MISMATCH")

            executor = self.executors[
                command.robot_id
            ]

            validate_command(
                command,
                executor.robot_config,
            )

            statuses = self.statuses()

            if not all(
                status.state == "READY"
                for status in statuses.values()
            ):
                raise RuntimeError("EXECUTORS_NOT_READY")

            decision = self.supervisor.request_motion(
                request,
                perception,
                obstacles,
                communication_ok=self.communication_ok(
                    statuses
                ),
                both_stopped=self.both_stopped(
                    statuses
                ),
                now_ns=self.clock(),
            )

            self.record(
                "SUPERVISOR_DECISION",
                decision=decision.to_dict(),
            )

            if decision.navigation_authorized:
                raise RuntimeError(
                    "PHYSICAL_AUTHORIZATION_FORBIDDEN"
                )

            if not decision.simulated_motion_authorized:

                return self.emergency_stop(
                    decision.reason
                )

            result = executor.move(command)

            if result.state != "MOVING":
                raise RuntimeError(
                    "EXECUTOR_DID_NOT_ACCEPT_MOVEMENT"
                )

            self.active_robot = command.robot_id

            self.record(
                "SIMULATED_COMMAND_ACCEPTED",
                robot_id=command.robot_id,
                command_id=command.command_id,
                duration_ms=command.duration_ms,
            )

            return True

        except Exception as error:

            return self.emergency_stop(
                str(error)
            )

    def tick(self, perception):

        if self.fault_latched:
            return False

        try:

            statuses = self.statuses()

            if not self.communication_ok(statuses):

                return self.emergency_stop(
                    "EXECUTOR_FAULT_OR_DISCONNECTED"
                )

            # Refresh only after confirming that the
            # simulated watchdog has not expired.
            for executor in self.executors.values():
                executor.heartbeat()

            statuses = self.statuses()

            moving = [
                robot_id
                for robot_id, status
                in statuses.items()
                if status.state == "MOVING"
            ]

            if len(moving) > 1:

                return self.emergency_stop(
                    "MULTIPLE_EXECUTORS_MOVING"
                )

            if moving and moving[0] != self.active_robot:

                return self.emergency_stop(
                    "UNAUTHORIZED_EXECUTOR_MOVEMENT"
                )

            decision = self.supervisor.tick(
                perception,
                communication_ok=True,
                now_ns=self.clock(),
            )

            if decision.state == "FAULT":

                return self.emergency_stop(
                    decision.reason
                )

            if decision.state == "STOPPING":

                if self.both_stopped(statuses):

                    result = self.supervisor.confirm_stop(
                        both_stopped=True,
                        now_ns=self.clock(),
                    )

                    if result.state != "READY":

                        return self.emergency_stop(
                            result.reason
                        )

                    self.record(
                        "SIMULATED_STOP_CONFIRMED",
                        robot_id=self.active_robot,
                    )

                    self.active_robot = None

            return True

        except Exception as error:

            return self.emergency_stop(
                str(error)
            )

    def complete(self):

        if self.fault_latched:
            return False

        try:

            statuses = self.statuses()

            if not self.communication_ok(statuses):
                raise RuntimeError("COMMUNICATION_LOST")

            if (
                self.active_robot is not None
                or not self.both_stopped(statuses)
            ):
                raise RuntimeError("UNSAFE_COMPLETION")

            for executor in self.executors.values():
                executor.disarm()

            decision = self.supervisor.complete(
                both_stopped=True
            )

            if decision.state != "COMPLETED":
                raise RuntimeError(decision.reason)

            self.record("SIMULATION_COMPLETED")

            return True

        except Exception as error:

            return self.emergency_stop(
                str(error)
            )

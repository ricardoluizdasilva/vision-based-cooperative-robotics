"""Simulation-only executor for contract validation."""

import time

from src.execution.interface import RobotExecutor

from src.execution.models import (
    ExecutorState,
    ExecutorStatus,
    validate_command,
)


class SimulatedExecutor(RobotExecutor):

    def __init__(
        self,
        robot_id,
        config,
        clock=None,
    ):

        if (
            config.get("mode") != "SIMULATION_ONLY"
            or config.get(
                "physical_motion_enabled"
            ) is not False
        ):
            raise ValueError(
                "PHYSICAL_OPERATION_NOT_SUPPORTED"
            )

        self.robot_id = robot_id

        self.robot_config = config[
            "robots"
        ][robot_id]

        self.clock = (
            time.monotonic_ns
            if clock is None else clock
        )

        self.state = ExecutorState.DISCONNECTED

        self.connected = False
        self.stopped = True

        self.fault_reason = None

        self.move_deadline_ns = None

        self.last_command_id = None
        self.used_command_ids = set()

        self.last_heartbeat_ns = None

    def status(self):

        return ExecutorStatus(
            robot_id=self.robot_id,
            state=self.state.value,
            connected=self.connected,
            stopped=self.stopped,
            stop_pending=False,
            fault_reason=self.fault_reason,
            last_command_id=self.last_command_id,
        )

    def connect(self):

        if self.state != ExecutorState.DISCONNECTED:
            raise RuntimeError(
                "CONNECTION_ALREADY_INITIALIZED"
            )

        self.connected = True

        self.state = ExecutorState.DISARMED

        return self.status()

    def heartbeat(self):

        if not self.connected:
            raise RuntimeError("NOT_CONNECTED")

        self.poll()

        if self.state == ExecutorState.FAULT:
            raise RuntimeError("FAULT_LATCHED")

        self.last_heartbeat_ns = self.clock()

        return self.status()

    def heartbeat_valid(self):

        if self.robot_config["protocol"] != "KRCP_V1":
            return True

        if self.last_heartbeat_ns is None:
            return False

        age_ms = (
            self.clock() - self.last_heartbeat_ns
        ) / 1e6

        return (
            0 <= age_ms <
            self.robot_config["watchdog_timeout_ms"]
        )

    def arm(self):

        if self.state != ExecutorState.DISARMED:
            raise RuntimeError("ARM_NOT_ALLOWED")

        if not self.connected or not self.stopped:
            raise RuntimeError("EXECUTOR_NOT_SAFE")

        if not self.heartbeat_valid():
            raise RuntimeError("HEARTBEAT_REQUIRED")

        self.state = ExecutorState.READY

        return self.status()

    def move(self, command):

        self.poll()

        if self.state != ExecutorState.READY:
            raise RuntimeError("EXECUTOR_NOT_READY")

        if command.robot_id != self.robot_id:
            raise ValueError("ROBOT_ID_MISMATCH")

        if command.command_id in self.used_command_ids:
            raise RuntimeError("DUPLICATE_COMMAND")

        validate_command(
            command,
            self.robot_config,
        )

        self.used_command_ids.add(
            command.command_id
        )

        self.last_command_id = command.command_id

        self.move_deadline_ns = (
            self.clock()
            + command.duration_ms * 1_000_000
        )

        self.stopped = False

        self.state = ExecutorState.MOVING

        return self.status()

    def poll(self):

        if self.state in {
            ExecutorState.READY,
            ExecutorState.MOVING,
        }:

            if not self.heartbeat_valid():

                return self.fault(
                    "WATCHDOG_TIMEOUT"
                )

        if self.state == ExecutorState.MOVING:

            if self.clock() >= self.move_deadline_ns:

                self.stopped = True
                self.move_deadline_ns = None

                self.state = ExecutorState.READY

        return self.status()

    def fault(self, reason):

        self.stopped = True

        self.move_deadline_ns = None

        self.state = ExecutorState.FAULT

        self.fault_reason = reason

        return self.status()

    def stop(self):

        return self.fault(
            "EMERGENCY_STOP"
        )

    def disarm(self):

        if self.state != ExecutorState.READY:
            raise RuntimeError("DISARM_NOT_ALLOWED")

        if not self.stopped:
            raise RuntimeError("STOP_NOT_CONFIRMED")

        self.state = ExecutorState.DISARMED

        return self.status()

    def simulate_disconnect(self):

        self.connected = False

        return self.fault(
            "COMMUNICATION_LOST"
        )

    def close(self):

        self.stopped = True
        self.connected = False
        self.move_deadline_ns = None

        # Preserve a latched fault until explicit
        # construction of a new simulated session.

        if self.state != ExecutorState.FAULT:

            self.state = ExecutorState.DISCONNECTED

        return self.status()

"""V407.2 - Keyestudio physical diagnostics only."""

import socket
import time
from src.execution.krcp_transport import KRCPMessageCodec


class KeyestudioPhysicalAdapter:

    HOST = "127.0.0.1"
    PORT = 18765

    MAX_MESSAGE_SIZE = 4096

    ALLOWED_COMMANDS = frozenset({
        "PING",
        "STATUS",
    })

    def __init__(self):

        self.codec = KRCPMessageCodec()
        self.connection = None
        self.stream = None

        self.connected = False
        self.fault_latched = False

        self.requests = []
        self.navigation_authorized = False

    def connect(self):

        if self.fault_latched:
            raise RuntimeError("FAULT_LATCHED")

        if self.connection is not None:
            raise RuntimeError("SESSION_ALREADY_CREATED")

        try:

            self.connection = socket.create_connection(
                (self.HOST, self.PORT),
                timeout=1.0,
            )

            self.connection.settimeout(1.0)

            self.connection.setsockopt(
                socket.IPPROTO_TCP,
                socket.TCP_NODELAY,
                1,
            )

            self.stream = self.connection.makefile("rb")

            self.connected = True

            response = self.request("PING")

            if response["payload"].get("response") != "PONG":
                raise RuntimeError("INVALID_PING_RESPONSE")

            return self.status()

        except BaseException:

            self.fault_latched = True
            self.close()
            raise

    def request(self, command):

        if command not in self.ALLOWED_COMMANDS:
            raise RuntimeError("COMMAND_NOT_ALLOWED")

        if not self.connected:
            raise RuntimeError("NOT_CONNECTED")

        if self.fault_latched:
            raise RuntimeError("FAULT_LATCHED")

        request, encoded = self.codec.prepare_request(command)
        command_id = request["command_id"]

        start = time.monotonic_ns()

        try:

            self.connection.sendall(encoded)

            raw = self.stream.readline(
                self.MAX_MESSAGE_SIZE + 1
            )

            elapsed_ms = (
                time.monotonic_ns() - start
            ) / 1e6

            response = self.codec.validate_response(
                raw,
                request,
            )

            self.requests.append({
                "command": command,
                "command_id": command_id,
                "rtt_ms": elapsed_ms,
            })

            return response

        except BaseException:

            self.fault_latched = True
            raise

    def status(self):

        try:

            state = self.request("STATUS")["payload"]

            checks = {
                "disarmed": (
                    state.get("state") == "DISARMED"
                ),
                "stop_not_pending": (
                    state.get("stop_pending") is False
                ),
                "executor_ready": (
                    state.get("executor_ready") is True
                ),
                "safety_enabled": (
                    state.get("safety_enabled") is True
                ),
                "supervision_valid": (
                    state.get("supervision_valid") is True
                ),
                "watchdog_healthy": (
                    state.get("watchdog_failed") is False
                ),
                "hardware_healthy": (
                    state.get("hardware_fault") is False
                ),
                "no_permanent_fault": (
                    "permanent_fault" in state
                    and state["permanent_fault"] is None
                ),
                "secondary_supervisor": (
                    state["safety_supervisor"]["running"]
                    is True
                ),
                "power_monitor_running": (
                    state["power_monitor"]["running"]
                    is True
                ),
                "power_monitor_healthy": (
                    state["power_monitor"]["healthy"]
                    is True
                ),
                "power_flags_normal": (
                    state["power_monitor"]["last_flags"]
                    == "0x0"
                ),
                "power_sample_fresh": (
                    0 <= state["power_monitor"][
                        "sample_age_ms"
                    ] < 250
                ),
            }

            failed = [
                name
                for name, result in checks.items()
                if not result
            ]

            if failed:
                raise RuntimeError(
                    f"SAFETY_STATUS_INVALID: {failed}; "
                    f"state={state}"
                )

            return {
                "robot_id": "1",
                "robot_name": "Keyestudio",
                "baseline": "V404",
                "connected": True,
                "state": state["state"],
                "stopped_reported": True,
                "checks": checks,
                "raw_status": state,
                "timestamp_boottime_ns": (
                    time.clock_gettime_ns(
                        time.CLOCK_BOOTTIME
                    )
                ),
                "navigation_authorized": False,
            }

        except BaseException:

            self.fault_latched = True
            raise

    def arm(self):

        raise RuntimeError("PHYSICAL_ARM_DISABLED")

    def move(self, command):

        raise RuntimeError("PHYSICAL_MOVEMENT_DISABLED")

    def close(self):

        self.fault_latched = True

        try:

            if self.stream is not None:
                self.stream.close()

        finally:

            try:

                if self.connection is not None:
                    self.connection.close()

            finally:

                self.connected = False

"""V420.4.3.2 - Persistent autonomous mission TCP client.

Loopback simulation only.
Physical movement is forbidden.
"""

import math
import socket
import threading
import time
from collections import deque

from src.execution.autonomous_mission_codec import (
    AutonomousMissionCodec,
)


class AutonomousMissionClient:

    MAX_MESSAGE_SIZE = 4096

    def __init__(
        self,
        *,
        host="127.0.0.1",
        port,
        timeout_s=0.2,
    ):

        if host != "127.0.0.1":
            raise ValueError("LOOPBACK_REQUIRED")

        if type(port) is not int or not 1 <= port <= 65535:
            raise ValueError("INVALID_PORT")

        if (
            type(timeout_s) not in (int, float)
            or not math.isfinite(timeout_s)
            or not 0 < timeout_s <= 0.2
        ):
            raise ValueError("INVALID_TIMEOUT")

        self.host = host
        self.port = port
        self.timeout_s = timeout_s

        self.codec = AutonomousMissionCodec()
        self.lock = threading.RLock()

        self.connection = None
        self.connected = False
        self.session_created = False
        self.fault_latched = False
        self.fault_reason = None

        self.buffer = bytearray()

        self.requests = deque(maxlen=1000)
        self.total_requests = 0

    def _close_socket(self):

        connection = self.connection

        self.connection = None
        self.connected = False

        self.buffer.clear()

        if connection is not None:

            try:
                connection.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass

            try:
                connection.close()
            except OSError:
                pass

    def _fail(self, reason):

        with self.lock:

            self.fault_latched = True

            if self.fault_reason is None:
                self.fault_reason = str(reason)

            self._close_socket()

    def close(self):

        with self.lock:

            self.session_created = True
            self._close_socket()

    def connect(self):

        with self.lock:

            if self.fault_latched:
                raise RuntimeError("FAULT_LATCHED")

            if self.session_created:
                raise RuntimeError("SESSION_REUSE_FORBIDDEN")

            self.session_created = True

            try:

                self.connection = socket.create_connection(
                    (self.host, self.port),
                    timeout=self.timeout_s,
                )

                self.connection.setsockopt(
                    socket.IPPROTO_TCP,
                    socket.TCP_NODELAY,
                    1,
                )

                self.connected = True

                self.request("PING")

                return self.request("STATUS")

            except BaseException as exc:

                self._fail(
                    f"CONNECTION_FAILED: {exc}"
                )

                raise

    def _remaining(self, deadline):

        remaining = deadline - time.monotonic()

        if remaining <= 0:
            raise TimeoutError("REQUEST_DEADLINE_EXPIRED")

        return remaining

    def _read_frame(self, deadline):

        while True:

            newline = self.buffer.find(b"\n")

            if newline >= 0:

                size = newline + 1

                if size > self.MAX_MESSAGE_SIZE:
                    raise RuntimeError("RESPONSE_TOO_LARGE")

                frame = bytes(self.buffer[:size])

                del self.buffer[:size]

                if self.buffer:
                    raise RuntimeError(
                        "UNEXPECTED_RESPONSE_DATA"
                    )

                self._remaining(deadline)

                return frame

            if len(self.buffer) >= self.MAX_MESSAGE_SIZE:
                raise RuntimeError("RESPONSE_TOO_LARGE")

            self.connection.settimeout(
                self._remaining(deadline)
            )

            chunk = self.connection.recv(
                self.MAX_MESSAGE_SIZE + 1
                - len(self.buffer)
            )

            if not chunk:
                raise ConnectionError("REMOTE_DISCONNECTED")

            self.buffer.extend(chunk)

    def request(self, command, payload=None):

        with self.lock:

            if self.fault_latched:
                raise RuntimeError("FAULT_LATCHED")

            if not self.connected:
                raise RuntimeError("NOT_CONNECTED")

            try:

                request, encoded = (
                    self.codec.prepare_request(
                        command,
                        payload,
                    )
                )

                start_ns = time.monotonic_ns()

                deadline = (
                    time.monotonic() + self.timeout_s
                )

                self.connection.settimeout(
                    self._remaining(deadline)
                )

                self.connection.sendall(encoded)

                raw = self._read_frame(deadline)

                response = self.codec.validate_response(
                    raw,
                    request,
                )

                self._remaining(deadline)

                rtt_ms = (
                    time.monotonic_ns() - start_ns
                ) / 1e6

                self.total_requests += 1

                self.requests.append({
                    "command": command,
                    "command_id": request["command_id"],
                    "rtt_ms": rtt_ms,
                })

                if command == "STOP":
                    self.close()

                return response

            except BaseException as exc:

                self._fail(
                    f"REQUEST_FAILED: {exc}"
                )

                raise

    def status(self):

        with self.lock:

            return {
                "version": "V420.4.3.2",
                "mode": "AUTONOMOUS_CLIENT_SIMULATION",
                "host": self.host,
                "port": self.port,
                "connected": self.connected,
                "session_created": self.session_created,
                "fault_latched": self.fault_latched,
                "fault_reason": self.fault_reason,
                "total_requests": self.total_requests,
                "requests": list(self.requests),
                "physical_commands_sent": 0,
                "physical_motion_enabled": False,
                "navigation_authorized": False,
            }

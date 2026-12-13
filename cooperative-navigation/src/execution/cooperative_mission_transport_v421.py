"""Serialized cooperative transport with independent heartbeat."""

import json
import socket
import threading
import uuid


class CooperativeTransport:

    def __init__(self, port=18772):

        self.port = port
        self.connection = None
        self.stream = None

        self.lock = threading.Lock()
        self.shutdown = threading.Event()
        self.thread = None
        self.fault = None
        self.completed = False

        self.physical_attempts = 0

    def connect(self):

        if self.connection is not None:
            raise RuntimeError("SESSION_ALREADY_CREATED")

        self.connection = socket.create_connection(
            ("127.0.0.1", self.port),
            timeout=1,
        )

        self.connection.settimeout(0.35)

        self.stream = self.connection.makefile("rb")

        self.send("HEARTBEAT")

        self.thread = threading.Thread(
            target=self.heartbeat_loop,
            name="keyestudio-heartbeat",
            daemon=False,
        )

        self.thread.start()

    def check_health(self):

        if self.fault is not None:
            raise RuntimeError(self.fault)

        if self.shutdown.is_set():
            raise RuntimeError("TRANSPORT_CLOSED")

    def send(self, command, **payload):

        with self.lock:

            if command != "STOP":
                self.check_health()

            try:

                request_id = uuid.uuid4().hex

                request = {
                    "command": command,
                    "request_id": request_id,
                    **payload,
                }

                self.connection.sendall(
                    (
                        json.dumps(
                            request,
                            allow_nan=False,
                        )
                        + "\n"
                    ).encode()
                )

                raw = self.stream.readline(4097)

                if (
                    not raw
                    or len(raw) > 4096
                    or not raw.endswith(b"\n")
                ):
                    raise RuntimeError("INVALID_RESPONSE")

                response = json.loads(raw)

                if (
                    response["status"] != "ACK"
                    or response["request_id"] != request_id
                    or response["navigation_authorized"]
                    is not False
                ):
                    raise RuntimeError("RESPONSE_REJECTED")

                attempts = response["physical_move_attempts"]

                expected = self.physical_attempts + (
                    1 if command == "ACTION" else 0
                )

                if (
                    type(attempts) is not int
                    or attempts != expected
                    or attempts > 25
                ):
                    raise RuntimeError(
                        "PHYSICAL_COUNTER_MISMATCH"
                    )

                self.physical_attempts = attempts

                if command == "COMPLETE":
                    self.completed = True
                    self.shutdown.set()

                return response["payload"]

            except BaseException as error:

                self.fault = str(error)

                raise

    def heartbeat_loop(self):

        while not self.shutdown.wait(0.075):

            try:

                with self.lock:

                    if self.shutdown.is_set():
                        return

                result = self.send("HEARTBEAT")

                if result.get("healthy") is not True:
                    raise RuntimeError(
                        "REMOTE_HEALTH_INVALID"
                    )

            except Exception as error:  # noqa: BLE001  # noqa: BLE001

                if not self.completed:
                    self.fault = str(error)

                self.shutdown.set()

                return

    def close(self):

        self.shutdown.set()

        if self.thread is not None:

            self.thread.join(timeout=1)

            if self.thread.is_alive():

                self.connection.shutdown(
                    socket.SHUT_RDWR
                )

                self.thread.join(timeout=1)

        try:

            if (
                self.connection is not None
                and not self.completed
                and self.fault is None
            ):
                self.send("STOP")

        finally:

            try:

                if self.stream is not None:
                    self.stream.close()

            finally:

                if self.connection is not None:
                    self.connection.close()

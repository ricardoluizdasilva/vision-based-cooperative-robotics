"""V404.8 - KRCP TCP server.

Persistent TCP sessions.
Bounded NDJSON framing.
Single authorized client.
Session-level duplicate command protection.
Disconnect notification on session termination.
"""

import logging
import socket
import threading
import time

logger = logging.getLogger("KRCP")


class KRCPServer:
    """Transport layer for the KRCP protocol."""

    MAX_MESSAGE_SIZE = 4096
    MAX_SESSION_COMMANDS = 100_000
    MAX_MOVE_HISTORY = 100_000

    def __init__(
        self,
        protocol,
        host="192.168.1.184",
        port=8765,
        allowed_client="192.168.1.129",
        client_timeout=10,
    ):
        self.protocol = protocol

        self.host = host
        self.port = port
        self.allowed_client = allowed_client
        self.client_timeout = client_timeout

        self._stop_event = threading.Event()
        self._listening_event = threading.Event()

        self._lock = threading.Lock()

        self._listener = None
        self._connection = None

        self._bound_address = None

        # Preserve MOVE identifiers across TCP sessions.
        # History is retained for the process lifetime.
        self._move_history = set()

    @property
    def bound_address(self):
        with self._lock:
            return self._bound_address

    def wait_until_listening(self, timeout=2):
        return self._listening_event.wait(timeout)

    # ==================================================
    # MESSAGE PROCESSING
    # ==================================================

    def _process_frame(self, frame, history):
        """Process NDJSON with STOP priority and replay checks."""

        try:
            request = self.protocol._decode(frame)
            command, payload = self.protocol._validate_request(request)
            command_id = request["command_id"]

        except ValueError:
            return self.protocol.process_message(frame)

        # A valid STOP is always dispatched, even if its
        # identifier has already been used.
        if command == "STOP":
            return self.protocol.process_message(frame)

        if command_id in history:
            return self.protocol.error(
                command_id,
                "DUPLICATE_COMMAND",
                "Command identifier already used",
            )

        if len(history) >= self.MAX_SESSION_COMMANDS:
            raise ValueError("Session command limit reached")

        history.add(command_id)

        if command == "MOVE":
            if command_id in self._move_history:
                return self.protocol.error(
                    command_id,
                    "DUPLICATE_COMMAND",
                    "MOVE identifier already used",
                )

            if len(self._move_history) >= self.MAX_MOVE_HISTORY:
                self.protocol.executor.disconnect()

                return self.protocol.error(
                    command_id,
                    "MOVE_HISTORY_FULL",
                    "Movement history limit reached",
                )

            # Reserve before dispatch, including rejected MOVE.
            self._move_history.add(command_id)

        return self.protocol.process_message(frame)

    # ==================================================
    # CLIENT SESSION
    # ==================================================

    def _handle_client(self, conn, addr):
        """Handle one authorized persistent session."""

        logger.info(
            "Client connected: %s",
            addr,
        )

        conn.settimeout(0.1)

        conn.setsockopt(
            socket.IPPROTO_TCP,
            socket.TCP_NODELAY,
            1,
        )

        history = set()
        buffer = bytearray()

        last_message = time.monotonic()

        while not self._stop_event.is_set():
            if time.monotonic() - last_message >= self.client_timeout:
                logger.warning("Client inactivity timeout")
                return

            try:
                chunk = conn.recv(4096)

            except socket.timeout:
                continue

            if not chunk:
                return

            buffer.extend(chunk)

            while True:
                if self._stop_event.is_set():
                    return

                newline = buffer.find(b"\n")

                if newline == -1:
                    if len(buffer) >= self.MAX_MESSAGE_SIZE:
                        raise ValueError("Oversized incomplete frame")

                    break

                frame_size = newline + 1

                if frame_size > self.MAX_MESSAGE_SIZE:
                    raise ValueError("Message exceeds size limit")

                frame = bytes(buffer[:frame_size])

                del buffer[:frame_size]

                response = self._process_frame(
                    frame,
                    history,
                )

                encoded = self.protocol.encode_response(response)

                if len(encoded) > self.MAX_MESSAGE_SIZE:
                    raise ValueError("Response exceeds size limit")

                conn.sendall(encoded)

                last_message = time.monotonic()

                if response.get("status") == "ERROR" and response.get(
                    "payload", {}
                ).get("code") in (
                    "INTERNAL_ERROR",
                    "STOP_UNCONFIRMED",
                ):
                    return

    # ==================================================
    # SERVER LIFECYCLE
    # ==================================================

    def serve_forever(self):
        """Listen and process authorized sessions."""

        try:
            with socket.socket(
                socket.AF_INET,
                socket.SOCK_STREAM,
            ) as listener:
                listener.setsockopt(
                    socket.SOL_SOCKET,
                    socket.SO_REUSEADDR,
                    1,
                )

                listener.bind((self.host, self.port))

                listener.listen(1)
                listener.settimeout(0.1)

                with self._lock:
                    self._listener = listener
                    self._bound_address = listener.getsockname()

                self._listening_event.set()

                logger.info(
                    "Listening on %s",
                    self.bound_address,
                )

                while not self._stop_event.is_set():
                    try:
                        conn, addr = listener.accept()

                    except socket.timeout:
                        continue

                    except OSError:
                        if self._stop_event.is_set():
                            break
                        raise

                    with conn:
                        if addr[0] != self.allowed_client:
                            logger.warning(
                                "Rejected client: %s",
                                addr,
                            )

                            continue

                        with self._lock:
                            self._connection = conn

                        try:
                            self._handle_client(
                                conn,
                                addr,
                            )

                        except (OSError, ValueError) as exc:
                            logger.warning(
                                "Session ended: %s",
                                exc,
                            )

                        finally:
                            with self._lock:
                                self._connection = None

                            # A new session must never
                            # inherit authorization.
                            self.protocol.executor.disconnect()

                            logger.info("Client disconnected")

        finally:
            with self._lock:
                self._listener = None

            self._stop_event.set()

    def shutdown(self):
        """Request server shutdown and unblock sockets."""

        self._stop_event.set()

        with self._lock:
            sockets = (
                self._connection,
                self._listener,
            )

        for sock in sockets:
            if sock is not None:
                try:
                    sock.shutdown(socket.SHUT_RDWR)

                except OSError:
                    pass

                try:
                    sock.close()

                except OSError:
                    pass

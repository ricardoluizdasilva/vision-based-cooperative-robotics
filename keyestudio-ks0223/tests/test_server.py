"""V404.8 - KRCP TCP transport tests.

Real loopback TCP connections.
Simulated executor.
No GPIO operations.
"""

import json
import socket
import threading
import time
import unittest
from unittest.mock import MagicMock

from src.communication.protocol import KRCPProtocol
from src.communication.server import KRCPServer


class ServerTests(unittest.TestCase):
    def setUp(self):
        self.executor = MagicMock()

        self.executor.move.return_value = True
        self.executor.arm.return_value = True
        self.executor.stop.return_value = True
        self.executor.heartbeat.return_value = True

        self.executor.status.return_value = {
            "state": "DISARMED",
            "executor_ready": True,
        }

        self.protocol = KRCPProtocol(self.executor)

        self.server = KRCPServer(
            protocol=self.protocol,
            host="127.0.0.1",
            port=0,
            allowed_client="127.0.0.1",
            client_timeout=1,
        )

        self.errors = []

        def run_server():
            try:
                self.server.serve_forever()

            except Exception as exc:
                self.errors.append(exc)

        self.worker = threading.Thread(target=run_server)

        self.worker.start()

        self.assertTrue(self.server.wait_until_listening(2))

        self.address = self.server.bound_address

        self.connections = []

    def tearDown(self):

        for conn in self.connections:
            conn.close()

        self.server.shutdown()

        self.worker.join(timeout=2)

        self.assertFalse(self.worker.is_alive())

        self.assertFalse(self.errors)

    def connect(self):

        conn = socket.create_connection(
            self.address,
            timeout=2,
        )

        self.connections.append(conn)

        return conn

    def message(
        self,
        command="PING",
        command_id="cmd-001",
        payload=None,
    ):
        request = {
            "protocol_version": 1,
            "command_id": command_id,
            "robot_id": "keyestudio",
            "command": command,
        }

        if payload is not None:
            request["payload"] = payload

        return (json.dumps(request) + "\n").encode("utf-8")

    def read_response(self, stream):
        raw = stream.readline()

        self.assertTrue(raw)

        return json.loads(raw)

    def wait_for(self, predicate, timeout=2):

        deadline = time.monotonic() + timeout

        while time.monotonic() < deadline:
            if predicate():
                return

            time.sleep(0.005)

        self.fail("Timeout waiting for condition")

    # ==================================================
    # BASIC TRANSPORT
    # ==================================================

    def test_ping(self):

        conn = self.connect()

        with conn.makefile("rb") as stream:
            conn.sendall(self.message())

            response = self.read_response(stream)

            self.assertEqual(
                response["status"],
                "ACK",
            )

            self.assertEqual(
                response["payload"]["response"],
                "PONG",
            )

    def test_persistent_session(self):

        conn = self.connect()

        with conn.makefile("rb") as stream:
            for index in range(5):
                conn.sendall(self.message(command_id=f"ping-{index}"))

                response = self.read_response(stream)

                self.assertEqual(
                    response["status"],
                    "ACK",
                )

    def test_status(self):

        conn = self.connect()

        with conn.makefile("rb") as stream:
            conn.sendall(self.message("STATUS"))

            response = self.read_response(stream)

            self.assertEqual(
                response["payload"]["state"],
                "DISARMED",
            )

    # ==================================================
    # TCP FRAMING
    # ==================================================

    def test_fragmented_message(self):

        conn = self.connect()

        message = self.message()

        with conn.makefile("rb") as stream:
            conn.sendall(message[:10])
            time.sleep(0.01)

            conn.sendall(message[10:30])
            time.sleep(0.01)

            conn.sendall(message[30:])

            response = self.read_response(stream)

            self.assertEqual(
                response["status"],
                "ACK",
            )

    def test_multiple_messages_in_one_send(self):

        conn = self.connect()

        data = self.message(command_id="cmd-001") + self.message(command_id="cmd-002")

        with conn.makefile("rb") as stream:
            conn.sendall(data)

            first = self.read_response(stream)
            second = self.read_response(stream)

            self.assertEqual(
                first["command_id"],
                "cmd-001",
            )

            self.assertEqual(
                second["command_id"],
                "cmd-002",
            )

    def test_invalid_json_recovery(self):

        conn = self.connect()

        with conn.makefile("rb") as stream:
            conn.sendall(b'{"invalid":\n')

            response = self.read_response(stream)

            self.assertEqual(
                response["status"],
                "ERROR",
            )

            conn.sendall(self.message())

            response = self.read_response(stream)

            self.assertEqual(
                response["status"],
                "ACK",
            )

    def test_oversized_frame_disconnects(self):

        conn = self.connect()

        conn.sendall(b"x" * 4097 + b"\n")

        try:
            self.assertEqual(
                conn.recv(1024),
                b"",
            )

        except ConnectionResetError:
            pass

        self.wait_for(lambda: self.executor.disconnect.called)

    def test_oversized_incomplete_frame(self):

        conn = self.connect()

        conn.sendall(b"x" * 4096)

        try:
            self.assertEqual(
                conn.recv(1024),
                b"",
            )

        except ConnectionResetError:
            pass

        self.wait_for(lambda: self.executor.disconnect.called)

    # ==================================================
    # DUPLICATE PROTECTION
    # ==================================================

    def test_duplicate_command_rejected(self):

        conn = self.connect()

        with conn.makefile("rb") as stream:
            conn.sendall(self.message())

            first = self.read_response(stream)

            self.assertEqual(
                first["status"],
                "ACK",
            )

            conn.sendall(self.message())

            second = self.read_response(stream)

            self.assertEqual(
                second["payload"]["code"],
                "DUPLICATE_COMMAND",
            )

    def test_duplicate_move_not_executed(self):

        conn = self.connect()

        message = self.message(
            command="MOVE",
            command_id="move-001",
            payload={
                "left": 30,
                "right": 30,
                "duration_ms": 200,
            },
        )

        with conn.makefile("rb") as stream:
            conn.sendall(message)

            first = self.read_response(stream)

            self.assertEqual(
                first["status"],
                "ACK",
            )

            conn.sendall(message)

            second = self.read_response(stream)

            self.assertEqual(
                second["status"],
                "ERROR",
            )

        self.executor.move.assert_called_once_with(30, 30, 200)

    def test_session_command_limit(self):

        self.server.MAX_SESSION_COMMANDS = 2

        conn = self.connect()

        with conn.makefile("rb") as stream:
            for index in range(2):
                conn.sendall(self.message(command_id=f"cmd-{index}"))

                response = self.read_response(stream)

                self.assertEqual(
                    response["status"],
                    "ACK",
                )

            conn.sendall(self.message(command_id="cmd-003"))

            self.assertEqual(
                stream.readline(),
                b"",
            )

    # ==================================================
    # SESSION LIFECYCLE
    # ==================================================

    def test_disconnect_notifies_executor(self):

        conn = self.connect()

        with conn.makefile("rb") as stream:
            conn.sendall(self.message())

            self.read_response(stream)

        conn.close()

        self.wait_for(lambda: self.executor.disconnect.called)

    def test_client_timeout(self):

        conn = self.connect()

        with conn.makefile("rb") as stream:
            conn.sendall(self.message())

            self.read_response(stream)

            self.assertEqual(
                stream.readline(),
                b"",
            )

        self.wait_for(lambda: self.executor.disconnect.called)

    def test_new_session_has_new_history(self):

        first_conn = self.connect()

        with first_conn.makefile("rb") as stream:
            first_conn.sendall(self.message())

            response = self.read_response(stream)

            self.assertEqual(
                response["status"],
                "ACK",
            )

        first_conn.close()

        self.wait_for(lambda: self.executor.disconnect.called)

        second_conn = self.connect()

        with second_conn.makefile("rb") as stream:
            second_conn.sendall(self.message())

            response = self.read_response(stream)

            self.assertEqual(
                response["status"],
                "ACK",
            )

    def test_unauthorized_client(self):

        self.server.allowed_client = "192.0.2.1"

        conn = self.connect()

        try:
            self.assertEqual(
                conn.recv(1024),
                b"",
            )

        except ConnectionResetError:
            pass

        self.executor.move.assert_not_called()

    def test_server_shutdown(self):

        self.server.shutdown()

        self.worker.join(timeout=2)

        self.assertFalse(self.worker.is_alive())


if __name__ == "__main__":
    unittest.main()

"""V404.12 - TCP single-trial integration tests."""

import json
import socket
import threading
import time
import unittest
import uuid

from src.communication.arena_protocol import ArenaProtocol
from src.communication.arena_server import ArenaServer

from tests.test_arena_protocol import FakeExecutor


class ArenaServerTests(unittest.TestCase):

    def setUp(self):

        self.executor = FakeExecutor()

        self.protocol = ArenaProtocol(
            self.executor,
            action="FORWARD",
        )

        self.server = ArenaServer(
            self.protocol,
            host="127.0.0.1",
            port=0,
            allowed_client="127.0.0.1",
            client_timeout=2,
        )

        self.thread = threading.Thread(
            target=self.server.serve_forever,
            daemon=True,
        )

        self.thread.start()

        self.addCleanup(self.shutdown)

        self.assertTrue(
            self.server.wait_until_listening(2)
        )

        self.conn = None
        self.stream = None

    def shutdown(self):

        self.disconnect()

        self.server.shutdown()
        self.thread.join(timeout=3)

        self.assertFalse(self.thread.is_alive())

    def connect(self):

        self.conn = socket.create_connection(
            self.server.bound_address,
            timeout=1,
        )

        self.stream = self.conn.makefile("rb")

    def disconnect(self):

        if self.stream is not None:
            self.stream.close()
            self.stream = None

        if self.conn is not None:
            self.conn.close()
            self.conn = None

    def send(self, command, payload=None, command_id=None):

        request = {
            "protocol_version": 1,
            "robot_id": "keyestudio",
            "command_id": command_id or uuid.uuid4().hex,
            "command": command,
            "payload": payload or {},
        }

        self.conn.sendall(
            (json.dumps(request) + "\n").encode()
        )

        raw = self.stream.readline(4097)

        self.assertTrue(raw.endswith(b"\n"))

        response = json.loads(raw)

        self.assertEqual(
            response["command_id"],
            request["command_id"],
        )

        return response

    def move(self, command_id=None):

        return self.send(
            "MOVE",
            {
                "left": 30,
                "right": 30,
                "duration_ms": 100,
            },
            command_id,
        )

    def wait_terminal(self):

        deadline = time.monotonic() + 2

        while time.monotonic() < deadline:

            with self.protocol.policy_lock:

                if self.protocol.terminal:
                    return

            time.sleep(0.01)

        self.fail("Session authorization not revoked")

    def test_01_tcp_single_pulse(self):

        self.connect()

        self.assertEqual(
            self.send("PING")["status"], "ACK"
        )

        self.assertEqual(
            self.send("HEARTBEAT")["status"], "ACK"
        )

        self.assertEqual(
            self.send("ARM")["status"], "ACK"
        )

        self.assertEqual(
            self.move()["status"], "ACK"
        )

        self.assertEqual(
            self.move()["status"], "ERROR"
        )

        self.assertEqual(len(self.executor.moves), 1)

    def test_02_duplicate_command(self):

        self.connect()
        self.send("ARM")

        command_id = uuid.uuid4().hex

        self.assertEqual(
            self.move(command_id)["status"], "ACK"
        )

        response = self.move(command_id)

        self.assertEqual(response["status"], "ERROR")

        self.assertEqual(
            response["payload"]["code"],
            "DUPLICATE_COMMAND",
        )

        self.assertEqual(len(self.executor.moves), 1)

    def test_03_disconnect_before_arm(self):

        self.connect()
        self.send("PING")
        self.disconnect()

        self.wait_terminal()

        self.connect()

        self.assertEqual(
            self.send("ARM")["status"], "ERROR"
        )

        self.assertEqual(self.executor.arm_calls, 0)

    def test_04_disconnect_after_arm(self):

        self.connect()
        self.send("ARM")
        self.disconnect()

        self.wait_terminal()

        self.connect()

        self.assertEqual(
            self.move()["status"], "ERROR"
        )

        self.assertEqual(len(self.executor.moves), 0)

    def test_05_stop_and_no_rearm(self):

        self.connect()
        self.send("ARM")
        self.move()

        self.assertEqual(
            self.send("STOP")["status"], "ACK"
        )

        self.assertEqual(
            self.send("DISARM")["status"], "ACK"
        )

        self.assertEqual(
            self.send("RESET")["status"], "ERROR"
        )

        self.assertEqual(
            self.send("ARM")["status"], "ERROR"
        )

        self.assertEqual(len(self.executor.moves), 1)


if __name__ == "__main__":

    unittest.main(verbosity=2)

"""V411.9.4 - Guarded bench TCP integration.

Real TCP transport.
Mock motor backend only.
No physical GPIO access.
"""

import json
import socket
import threading
import time
import unittest
import uuid

import test_bench_guarded_protocol as fixture

from src.communication.server import KRCPServer


class BenchTCPServer(KRCPServer):

    def _process_frame(self, frame, history):

        response = super()._process_frame(
            frame, history
        )

        if response["status"] == "ERROR":

            self.protocol.fail_session(
                response["payload"].get(
                    "code", "TCP_ERROR"
                )
            )

        return response

    def _handle_client(self, conn, addr):

        try:
            return super()._handle_client(
                conn, addr
            )

        finally:
            self.protocol.invalidate_session()


class GuardedBenchTCPTestsFixture(fixture.GuardedBenchTestsFixture):
    def setUp(self):

        super().setUp()

        self.server = BenchTCPServer(
            protocol=self.protocol,
            host="127.0.0.1",
            port=0,
            allowed_client="127.0.0.1",
            client_timeout=3,
        )

        self.worker = threading.Thread(
            target=self.server.serve_forever,
            daemon=True,
        )

        self.worker.start()

        self.addCleanup(self.close_server)

        self.assertTrue(
            self.server.wait_until_listening(2)
        )

        self.connection = socket.create_connection(
            self.server.bound_address,
            timeout=1,
        )

        self.addCleanup(self.connection.close)

        self.connection.settimeout(1)

        self.stream = self.connection.makefile("rb")

        self.addCleanup(self.stream.close)

    def close_server(self):

        self.server.shutdown()
        self.worker.join(timeout=3)

        self.assertFalse(
            self.worker.is_alive()
        )

    def request(self, command, payload=None, cid=None):

        command_id = cid or uuid.uuid4().hex

        data = {
            "protocol_version": 1,
            "robot_id": "keyestudio",
            "command_id": command_id,
            "command": command,
            "payload": payload or {},
        }

        self.connection.sendall(
            (json.dumps(data) + "\n").encode()
        )

        raw = self.stream.readline(4097)

        self.assertTrue(raw)
        self.assertLessEqual(len(raw), 4096)
        self.assertTrue(raw.endswith(b"\n"))

        response = json.loads(raw)

        self.assertEqual(
            response["command_id"],
            command_id,
        )

        return response


class GuardedBenchTCPTests(GuardedBenchTCPTestsFixture, unittest.TestCase):
    def test_tcp_01_three_authorized_pulses(self):

        self.arm_protocol()

        actions = (
            ("FORWARD", 30, 30),
            ("TURN_LEFT", -30, 30),
            ("TURN_RIGHT", 30, -30),
        )

        for index, (action, left, right) in enumerate(
            actions, start=1
        ):

            cid = f"tcp-bench-{index}"

            self.ack("HEARTBEAT")

            # Independent local authorization.
            self.assertTrue(
                self.authorize(cid, action)[0]
            )

            response = self.move(cid, left, right)

            self.assertEqual(
                response["status"], "ACK"
            )

            self.wait_confirmed(index)

            self.assertTrue(
                self.protocol.confirm_local_stop(
                    cid,
                    operator_stopped=True,
                )[0]
            )

        self.assertEqual(
            self.motor.move.call_count, 3
        )

        self.assertEqual(
            self.protocol.authorization.index, 3
        )

        self.ack("STOP")

        self.assertTrue(
            self.protocol.authorization.terminal
        )

    def test_tcp_02_unauthorized_move(self):

        self.arm_protocol()

        response = self.move("unauthorized")

        self.assertEqual(
            response["status"], "ERROR"
        )

        self.motor.move.assert_not_called()

    def test_tcp_03_stop_before_move(self):

        self.arm_protocol()

        self.assertTrue(
            self.authorize(
                "bench-1", "FORWARD"
            )[0]
        )

        self.ack("STOP")

        self.assertEqual(
            self.move("bench-1")["status"],
            "ERROR",
        )

        self.motor.move.assert_not_called()

    def test_tcp_04_disconnect_revokes_authorization(self):

        self.arm_protocol()

        self.assertTrue(
            self.authorize(
                "bench-1", "FORWARD"
            )[0]
        )

        self.connection.shutdown(
            socket.SHUT_RDWR
        )

        deadline = time.monotonic() + 1

        while time.monotonic() < deadline:

            if self.protocol.authorization.terminal:
                break

            time.sleep(0.005)

        self.assertTrue(
            self.protocol.authorization.terminal
        )

        self.motor.move.assert_not_called()

    def test_tcp_05_duplicate_move(self):

        self.arm_protocol()

        self.assertTrue(
            self.authorize(
                "bench-1", "FORWARD"
            )[0]
        )

        self.assertEqual(
            self.move("bench-1")["status"],
            "ACK",
        )

        self.assertEqual(
            self.move("bench-1")["status"],
            "ERROR",
        )

        self.assertTrue(
            self.protocol.authorization.terminal
        )

        self.assertLessEqual(
            self.motor.move.call_count, 1
        )

    def test_tcp_06_remote_authorization_forbidden(self):

        self.arm_protocol()

        response = self.request(
            "AUTHORIZE",
            {
                "operator_confirmed": True,
                "action": "FORWARD",
            },
        )

        self.assertEqual(
            response["status"], "ERROR"
        )

        self.motor.move.assert_not_called()


def load_tests(loader, standard_tests, pattern):

    names = [
        name for name in loader.getTestCaseNames(
            GuardedBenchTCPTests
        )
        if name.startswith("test_tcp_")
    ]

    assert len(names) == 6

    return unittest.TestSuite(
        GuardedBenchTCPTests(name)
        for name in names
    )


if __name__ == "__main__":
    unittest.main()

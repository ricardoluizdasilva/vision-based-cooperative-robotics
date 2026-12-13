"""V413.10 - Supervised bench TCP integration.

Real TCP transport.
Mock motor backend exclusively.
No physical GPIO initialization.
"""

import json
import socket
import threading
import time
import unittest
import uuid

import test_bench_supervised_protocol as fixture

from src.communication.physical_bench_policy import (
    BenchState,
)
from src.communication.server import KRCPServer


class SupervisedTCPServer(KRCPServer):

    def _process_frame(self, frame, history):

        response = super()._process_frame(
            frame, history
        )

        if response["status"] == "ERROR":

            self.protocol.manager.fail(
                "TCP_PROTOCOL_ERROR"
            )

        return response

    def _handle_client(self, conn, addr):

        try:

            return super()._handle_client(
                conn, addr
            )

        finally:

            self.protocol.invalidate_session()


class SupervisedTCPTestsFixture(fixture.SupervisedProtocolTestsFixture):
    START_SUPERVISOR = True

    def setUp(self):

        super().setUp()

        self.server = SupervisedTCPServer(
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

        self.connection.settimeout(1)

        self.addCleanup(self.connection.close)

        self.stream = self.connection.makefile("rb")

        self.addCleanup(self.stream.close)

        if self.START_SUPERVISOR:
            self.supervisor.start()

    def close_server(self):

        self.server.shutdown()

        self.worker.join(timeout=3)

        self.assertFalse(
            self.worker.is_alive()
        )

    def request(
        self,
        command,
        payload=None,
        cid=None,
    ):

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

        self.assertEqual(
            response["robot_id"],
            "keyestudio",
        )

        self.assertEqual(
            response["protocol_version"],
            1,
        )

        return response

    def wait_policy(self, expected, timeout=0.8):

        deadline = time.monotonic() + timeout

        while time.monotonic() < deadline:

            with self.manager.lock:

                if self.manager.policy.state == expected:
                    return

            time.sleep(0.005)

        self.fail(
            f"POLICY_TIMEOUT: {expected}"
        )


class SupervisedTCPTests(SupervisedTCPTestsFixture, unittest.TestCase):
    def test_tcp_01_complete_sequence(self):

        self._scenario_protocol_01_complete_sequence()

        self.assertEqual(
            self.manager.policy.state,
            BenchState.COMPLETED,
        )

        self.assertEqual(
            self.executor.status()["state"],
            "DISARMED",
        )

    def test_tcp_02_independent_stop_confirmation(self):

        self.assertTrue(self.authorize()[0])

        self.assertEqual(
            self.remote_move()["status"],
            "ACK",
        )

        # No TCP heartbeat or STATUS request
        # while waiting for the local supervisor.

        self.wait_policy(
            BenchState.VERIFY_PENDING,
            timeout=0.35,
        )

        self.assertEqual(
            self.executor.status()["state"],
            "DISARMED",
        )

        self.assertEqual(
            self.request("HEARTBEAT")["status"],
            "ACK",
        )

        self.assertTrue(self.verify()[0])

    def test_tcp_03_unauthorized_move(self):

        self._scenario_protocol_05_unauthorized_move()

    def test_tcp_04_remote_arm_forbidden(self):

        self._scenario_protocol_02_remote_arm_forbidden()

    def test_tcp_05_duplicate_move(self):

        self._scenario_protocol_06_duplicate_move()

    def test_tcp_06_remote_stop(self):

        self._scenario_protocol_07_remote_stop()

    def test_tcp_07_disconnect_before_move(self):

        self.assertTrue(self.authorize()[0])

        self.connection.shutdown(
            socket.SHUT_RDWR
        )

        self.wait_policy(BenchState.FAULT)

        self.motor.move.assert_not_called()

    def test_tcp_08_disconnect_during_move(self):

        self.assertTrue(self.authorize()[0])

        self.assertEqual(
            self.remote_move()["status"],
            "ACK",
        )

        self.assertTrue(
            self.started.wait(0.3)
        )

        self.connection.shutdown(
            socket.SHUT_RDWR
        )

        self.assertTrue(
            self.cancelled.wait(0.15)
        )

        self.wait_policy(BenchState.FAULT)

    def test_tcp_09_silent_client_timeout(self):

        self.assertTrue(self.authorize()[0])

        # Keep TCP connected but send no heartbeat.

        self.wait_policy(
            BenchState.FAULT,
            timeout=0.8,
        )

        self.assertEqual(
            self.supervisor.status()["fault_reason"],
            "COMMUNICATION_TIMEOUT",
        )

        self.motor.move.assert_not_called()

    def test_tcp_10_remote_authorization_forbidden(self):

        self._scenario_protocol_09_remote_authorization_forbidden()

        self.assertEqual(
            self.manager.policy.state,
            BenchState.FAULT,
        )

    def test_tcp_11_supervisor_status(self):

        response = self.request("STATUS")

        self.assertEqual(
            response["status"],
            "ACK",
        )

        state = response["payload"]

        self.assertTrue(
            state["supervisor"]["running"]
        )

        self.assertIs(
            state["simulated"], True
        )

        self.assertIs(
            state["physical_motion_enabled"], False
        )

        self.assertIs(
            state["navigation_authorized"], False
        )

    def test_tcp_12_heartbeat_while_disarmed(self):

        deadline = time.monotonic() + 0.8

        while time.monotonic() < deadline:

            response = self.request("HEARTBEAT")

            self.assertEqual(
                response["status"],
                "ACK",
            )

            time.sleep(0.05)

        self.assertEqual(
            self.executor.status()["state"],
            "DISARMED",
        )

        self.assertEqual(
            self.manager.policy.state,
            BenchState.DISARMED,
        )

        self.motor.move.assert_not_called()


def load_tests(loader, standard_tests, pattern):

    names = [
        name for name in loader.getTestCaseNames(
            SupervisedTCPTests
        )
        if name.startswith("test_tcp_")
    ]

    assert len(names) == 12

    return unittest.TestSuite(
        SupervisedTCPTests(name)
        for name in names
    )


if __name__ == "__main__":
    unittest.main()

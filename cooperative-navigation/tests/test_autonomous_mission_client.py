"""V420.4.3.2 - Persistent TCP client tests."""

import json
import socket
import threading
import unittest

from src.execution.autonomous_mission_client import (
    AutonomousMissionClient,
)


class AutonomousMissionClientTests(unittest.TestCase):

    def setUp(self):

        self.listener = socket.socket(
            socket.AF_INET,
            socket.SOCK_STREAM,
        )

        self.listener.bind(("127.0.0.1", 0))
        self.listener.listen(1)
        self.listener.settimeout(1.0)

        self.port = self.listener.getsockname()[1]

        self.errors = []
        self.received = []

        self.response_mode = "NORMAL"

        self.worker = threading.Thread(
            target=self.serve,
            daemon=True,
        )

        self.client = AutonomousMissionClient(
            port=self.port
        )

        self.worker.start()

    def tearDown(self):

        self.client.close()
        self.listener.close()

        self.worker.join(timeout=2.0)

        self.assertFalse(self.worker.is_alive())
        self.assertFalse(self.errors)

    def serve(self):

        try:

            with self.listener.accept()[0] as conn:

                conn.settimeout(1.0)

                with conn.makefile("rb") as stream:

                    while True:

                        raw = stream.readline(4097)

                        if not raw:
                            return

                        request = json.loads(raw)

                        self.received.append(request)

                        if self.response_mode == "DISCONNECT":
                            return

                        response = self.make_response(request)

                        encoded = (
                            json.dumps(response) + "\n"
                        ).encode()

                        if self.response_mode == "INVALID_JSON":
                            encoded = b"invalid json\n"

                        elif self.response_mode == "OVERSIZED":
                            encoded = b"x" * 4097 + b"\n"

                        elif self.response_mode == "SILENT":

                            # Wait for the client to close.
                            conn.recv(1)
                            return

                        if self.response_mode == "FRAGMENTED":

                            conn.sendall(encoded[:10])
                            conn.sendall(encoded[10:])

                        else:

                            conn.sendall(encoded)

        except OSError:
            pass

        except Exception as exc:  # noqa: BLE001

            self.errors.append(exc)

    def make_response(self, request):

        payload = {
            "simulated": True,
            "physical_motion_enabled": False,
            "navigation_authorized": False,
            "physical_commands_sent": 0,
        }

        command = request["command"]

        if command == "PING":

            payload["response"] = "PONG"

        elif command == "STATUS":

            payload["mode"] = "TEST_SIMULATION"

        else:

            reasons = {
                "HEARTBEAT": "HEARTBEAT_ACCEPTED",
                "STOP": "SESSION_REVOKED",
                "MISSION_START": "SIMULATED_MISSION_STARTED",
                "MISSION_ACTION": "SIMULATED_ACTION_ACCEPTED",
                "MISSION_VERIFY": "SIMULATED_ACTION_VERIFIED",
                "MISSION_COMPLETE": "SIMULATED_MISSION_COMPLETED",

            }

            payload["accepted"] = True
            payload["reason"] = reasons[command]

        response = {
            "protocol_version": 1,
            "robot_id": "keyestudio",
            "command_id": request["command_id"],
            "status": "ACK",
            "payload": payload,
        }

        if self.response_mode == "WRONG_ID":

            response["command_id"] = "invalid-id"

        elif self.response_mode == "UNSAFE":

            payload["physical_motion_enabled"] = True

        elif self.response_mode == "ERROR":

            response["status"] = "ERROR"

        return response

    def test_connect(self):

        response = self.client.connect()

        self.assertEqual(response["status"], "ACK")

        state = self.client.status()

        self.assertTrue(state["connected"])
        self.assertEqual(state["total_requests"], 2)

    def test_persistent_session(self):

        self.client.connect()

        for _ in range(5):

            response = self.client.request("PING")

            self.assertEqual(
                response["payload"]["response"],
                "PONG",
            )

        self.assertEqual(
            self.client.status()["total_requests"],
            7,
        )

    def test_fragmented_response(self):

        self.response_mode = "FRAGMENTED"

        response = self.client.connect()

        self.assertEqual(response["status"], "ACK")

    def test_rtt_measurement(self):

        self.client.connect()

        for request in self.client.status()["requests"]:

            self.assertGreaterEqual(
                request["rtt_ms"], 0
            )

    def test_remote_disconnect(self):

        self.client.connect()

        self.response_mode = "DISCONNECT"

        with self.assertRaises(ConnectionError):

            self.client.request("PING")

        state = self.client.status()

        self.assertTrue(state["fault_latched"])
        self.assertFalse(state["connected"])

    def test_response_timeout(self):

        self.client.connect()

        self.response_mode = "SILENT"

        with self.assertRaises(TimeoutError):

            self.client.request("PING")

        self.assertTrue(
            self.client.status()["fault_latched"]
        )

        self.assertFalse(
            self.client.status()["connected"]
        )

    def test_reconnect_after_close_forbidden(self):

        self.client.connect()
        self.client.close()

        with self.assertRaisesRegex(
            RuntimeError,
            "SESSION_REUSE_FORBIDDEN",
        ):

            self.client.connect()

    def test_reconnect_after_fault_forbidden(self):

        self.client.connect()

        self.response_mode = "DISCONNECT"

        with self.assertRaises(ConnectionError):

            self.client.request("PING")

        with self.assertRaisesRegex(
            RuntimeError,
            "FAULT_LATCHED",
        ):

            self.client.connect()

    def test_wrong_response_id(self):

        self.client.connect()

        self.response_mode = "WRONG_ID"

        with self.assertRaises(RuntimeError):

            self.client.request("PING")

        self.assertTrue(self.client.fault_latched)

    def test_invalid_json(self):

        self.client.connect()

        self.response_mode = "INVALID_JSON"

        with self.assertRaises(ValueError):

            self.client.request("PING")

        self.assertTrue(self.client.fault_latched)

    def test_oversized_response(self):

        self.client.connect()

        self.response_mode = "OVERSIZED"

        with self.assertRaises(RuntimeError):

            self.client.request("PING")

        self.assertTrue(self.client.fault_latched)

    def test_unsafe_response(self):

        self.client.connect()

        self.response_mode = "UNSAFE"

        with self.assertRaises(RuntimeError):

            self.client.request("PING")

        self.assertTrue(self.client.fault_latched)

    def test_error_response(self):

        self.client.connect()

        self.response_mode = "ERROR"

        with self.assertRaises(RuntimeError):

            self.client.request("PING")

        self.assertTrue(self.client.fault_latched)

    def test_physical_command_not_transmitted(self):

        self.client.connect()

        before = len(self.received)

        with self.assertRaises(RuntimeError):

            self.client.request("MOVE")

        self.assertEqual(
            len(self.received),
            before,
        )

        self.assertTrue(self.client.fault_latched)

    def test_heartbeat(self):

        self.client.connect()

        response = self.client.request("HEARTBEAT")

        self.assertEqual(response["status"], "ACK")

    def test_stop_closes_session(self):

        self.client.connect()

        response = self.client.request("STOP")

        self.assertEqual(response["status"], "ACK")
        self.assertFalse(self.client.connected)

        with self.assertRaises(RuntimeError):

            self.client.request("PING")

    def test_external_host_forbidden(self):

        with self.assertRaisesRegex(
            ValueError,
            "LOOPBACK_REQUIRED",
        ):

            AutonomousMissionClient(
                host="192.168.1.184",
                port=18765,
            )

    def test_initial_state(self):

        state = self.client.status()

        self.assertFalse(state["connected"])
        self.assertFalse(state["fault_latched"])

        self.assertEqual(
            state["physical_commands_sent"], 0
        )

        self.assertFalse(
            state["physical_motion_enabled"]
        )


if __name__ == "__main__":
    unittest.main()

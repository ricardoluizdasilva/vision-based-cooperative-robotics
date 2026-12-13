"""V420.4.3.3 - Independent heartbeat tests."""

import time
import unittest
from concurrent.futures import ThreadPoolExecutor

import test_autonomous_mission_client as client_tests

from src.execution.autonomous_mission_heartbeat import (
    AutonomousMissionHeartbeat,
)


class AutonomousMissionHeartbeatTests(unittest.TestCase):

    def setUp(self):

        self.fixture = (
            client_tests.AutonomousMissionClientTests(
                methodName="test_connect"
            )
        )

        self.fixture.setUp()

        self.addCleanup(self.fixture.tearDown)

        self.client = self.fixture.client

        self.heartbeat = AutonomousMissionHeartbeat(
            self.client,
            interval_s=0.05,
        )

        self.addCleanup(self.heartbeat.stop)

    def wait_until(self, predicate, timeout_s=2.0):

        deadline = time.monotonic() + timeout_s

        while time.monotonic() < deadline:

            if predicate():
                return True

            time.sleep(0.005)

        return False

    def connect_and_start(self):

        self.client.connect()

        self.heartbeat.start()

    def test_independent_heartbeat(self):

        self.connect_and_start()

        self.assertTrue(
            self.wait_until(
                lambda: self.heartbeat.status()["cycles"] >= 3
            )
        )

        state = self.heartbeat.status()

        self.assertTrue(state["running"])
        self.assertIsNone(state["fault_reason"])

    def test_heartbeat_during_application_wait(self):

        self.connect_and_start()

        time.sleep(0.25)

        self.assertGreaterEqual(
            self.heartbeat.status()["cycles"],
            3,
        )

    def test_heartbeat_metrics(self):

        self.connect_and_start()

        self.assertTrue(
            self.wait_until(
                lambda: self.heartbeat.status()["cycles"] >= 3
            )
        )

        state = self.heartbeat.status()

        self.assertGreaterEqual(
            state["last_ack_age_ms"], 0
        )

        self.assertGreater(
            state["maximum_ack_gap_ms"], 0
        )

    def test_heartbeat_remote_disconnect(self):

        self.connect_and_start()

        self.fixture.response_mode = "DISCONNECT"

        self.assertTrue(
            self.wait_until(
                lambda: self.heartbeat.fault_reason
                is not None
            )
        )

        self.heartbeat.stop()

        self.assertTrue(self.client.fault_latched)
        self.assertFalse(self.client.connected)

    def test_heartbeat_timeout(self):

        self.connect_and_start()

        self.fixture.response_mode = "SILENT"

        self.assertTrue(
            self.wait_until(
                lambda: self.heartbeat.fault_reason
                is not None
            )
        )

        self.heartbeat.stop()

        self.assertTrue(self.client.fault_latched)
        self.assertFalse(self.client.connected)

    def test_heartbeat_invalid_response(self):

        self.connect_and_start()

        self.fixture.response_mode = "WRONG_ID"

        self.assertTrue(
            self.wait_until(
                lambda: self.heartbeat.fault_reason
                is not None
            )
        )

        self.heartbeat.stop()

        self.assertTrue(self.client.fault_latched)
        self.assertFalse(self.client.connected)

    def test_concurrent_application_requests(self):

        self.connect_and_start()

        with ThreadPoolExecutor(max_workers=4) as pool:

            results = list(
                pool.map(
                    lambda _: self.client.request("PING"),
                    range(20),
                )
            )

        self.assertTrue(
            all(
                response["status"] == "ACK"
                for response in results
            )
        )

        self.assertTrue(
            self.wait_until(
                lambda: self.heartbeat.status()["cycles"] >= 3
            )
        )

        self.assertIsNone(
            self.heartbeat.status()["fault_reason"]
        )

        self.assertFalse(self.client.fault_latched)

    def test_heartbeat_shutdown(self):

        self.connect_and_start()

        self.heartbeat.stop()

        self.assertFalse(
            self.heartbeat.thread.is_alive()
        )

        self.assertFalse(
            self.heartbeat.status()["running"]
        )

        self.assertTrue(self.client.connected)

    def test_restart_forbidden(self):

        self.connect_and_start()

        self.heartbeat.stop()

        with self.assertRaisesRegex(
            RuntimeError,
            "HEARTBEAT_RESTART_FORBIDDEN",
        ):
            self.heartbeat.start()

    def test_start_requires_connection(self):

        with self.assertRaisesRegex(
            RuntimeError,
            "CLIENT_NOT_AVAILABLE",
        ):
            self.heartbeat.start()

    def test_no_physical_authorization(self):

        state = self.heartbeat.status()

        self.assertEqual(
            state["physical_commands_sent"], 0
        )

        self.assertFalse(
            state["physical_motion_enabled"]
        )

        self.assertFalse(
            state["navigation_authorized"]
        )


if __name__ == "__main__":
    unittest.main()

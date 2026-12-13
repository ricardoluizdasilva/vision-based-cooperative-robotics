"""V411.9.2 - Concurrent bench authorization tests.

Simulation only. No GPIO access.
"""

import json
import uuid
import threading
import unittest

from concurrent.futures import ThreadPoolExecutor

from src.communication.incremental_protocol import (
    IncrementalSimulatedExecutor,
)

from src.communication.bench_protocol import (
    BenchSimulationProtocol,
)


class BenchConcurrencyTests(unittest.TestCase):

    def setUp(self):

        self.now = 1.0

        self.executor = IncrementalSimulatedExecutor(
            clock=lambda: self.now
        )

        self.protocol = BenchSimulationProtocol(
            self.executor,
            clock=lambda: self.now,
        )

        self.assertEqual(
            self.request("HEARTBEAT")["status"],
            "ACK",
        )

        self.assertEqual(
            self.request("ARM")["status"],
            "ACK",
        )

    def request(self, command, payload=None, cid=None):

        data = {
            "protocol_version": 1,
            "robot_id": "keyestudio",
            "command_id": cid or uuid.uuid4().hex,
            "command": command,
            "payload": payload or {},
        }

        return self.protocol.process_message(
            json.dumps(data).encode()
        )

    def authorize(self):

        return self.protocol.authorize_local(
            "move-1",
            "FORWARD",
            operator_confirmed=True,
        )

    def move(self):

        return self.request(
            "MOVE",
            {
                "left": 30,
                "right": 30,
                "duration_ms": 100,
            },
            cid="move-1",
        )

    def test_01_stop_while_operator_waits(self):

        waiting = threading.Event()
        release = threading.Event()

        def operator():

            waiting.set()

            if not release.wait(1):
                raise TimeoutError("OPERATOR_TEST_TIMEOUT")

            return self.authorize()

        with ThreadPoolExecutor(max_workers=2) as pool:

            future = pool.submit(operator)

            try:

                self.assertTrue(waiting.wait(1))

                stop = pool.submit(
                    self.request,
                    "STOP",
                )

                response = stop.result(timeout=1)

                self.assertEqual(
                    response["status"],
                    "ACK",
                )

            finally:

                release.set()

            self.assertFalse(
                future.result(timeout=1)[0]
            )

        self.assertEqual(len(self.executor.moves), 0)

    def test_02_disconnect_while_operator_waits(self):

        waiting = threading.Event()
        release = threading.Event()

        def operator():

            waiting.set()

            if not release.wait(1):
                raise TimeoutError("OPERATOR_TEST_TIMEOUT")

            return self.authorize()

        with ThreadPoolExecutor(max_workers=2) as pool:

            future = pool.submit(operator)

            try:

                self.assertTrue(waiting.wait(1))

                disconnect = pool.submit(
                    self.protocol.invalidate_session
                )

                disconnect.result(timeout=1)

            finally:

                release.set()

            self.assertFalse(
                future.result(timeout=1)[0]
            )

        self.assertEqual(len(self.executor.moves), 0)

    def test_03_stop_after_authorization(self):

        self.assertTrue(self.authorize()[0])

        self.assertEqual(
            self.request("STOP")["status"],
            "ACK",
        )

        self.assertEqual(
            self.move()["status"],
            "ERROR",
        )

        self.assertEqual(len(self.executor.moves), 0)

    def test_04_disconnect_after_authorization(self):

        self.assertTrue(self.authorize()[0])

        self.protocol.invalidate_session()

        self.assertEqual(
            self.move()["status"],
            "ERROR",
        )

        self.assertEqual(len(self.executor.moves), 0)

    def test_05_concurrent_duplicate_move(self):

        self.assertTrue(self.authorize()[0])

        with ThreadPoolExecutor(max_workers=2) as pool:

            first = pool.submit(self.move)
            second = pool.submit(self.move)

            responses = [
                first.result(timeout=1),
                second.result(timeout=1),
            ]

        self.assertEqual(
            sorted(r["status"] for r in responses),
            ["ACK", "ERROR"],
        )

        self.assertEqual(len(self.executor.moves), 1)

        self.assertTrue(
            self.protocol.authorization.terminal
        )

    def test_06_stop_during_movement(self):

        self.assertTrue(self.authorize()[0])

        self.assertEqual(
            self.move()["status"],
            "ACK",
        )

        self.assertEqual(
            self.request("STOP")["status"],
            "ACK",
        )

        self.assertTrue(
            self.executor.status()["stopped"]
        )

        self.assertTrue(
            self.protocol.authorization.terminal
        )

    def test_07_expired_heartbeat_blocks_authorization(self):

        self.now += 0.6

        self.assertFalse(self.authorize()[0])

        self.assertEqual(len(self.executor.moves), 0)

    def test_08_stop_confirmation_after_disconnect(self):

        self.assertTrue(self.authorize()[0])

        self.assertEqual(
            self.move()["status"],
            "ACK",
        )

        self.protocol.invalidate_session()

        self.assertFalse(
            self.protocol.confirm_local_stop(
                "move-1",
                operator_stopped=True,
            )[0]
        )


if __name__ == "__main__":
    unittest.main()

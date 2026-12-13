"""V411.9.1 - Bench protocol integration tests."""

import json
import uuid
import unittest

from src.communication.incremental_protocol import (
    IncrementalSimulatedExecutor,
)

from src.communication.bench_protocol import (
    BenchSimulationProtocol,
)


class BenchProtocolTests(unittest.TestCase):

    def setUp(self):

        self.now = 1.0

        self.executor = IncrementalSimulatedExecutor(
            clock=lambda: self.now
        )

        self.protocol = BenchSimulationProtocol(
            self.executor,
            clock=lambda: self.now,
        )

    def request(self, command, payload=None, cid=None):

        request = {
            "protocol_version": 1,
            "robot_id": "keyestudio",
            "command_id": cid or uuid.uuid4().hex,
            "command": command,
            "payload": payload or {},
        }

        return self.protocol.process_message(
            json.dumps(request).encode()
        )

    def arm(self):

        self.assertEqual(
            self.request("HEARTBEAT")["status"],
            "ACK",
        )

        self.assertEqual(
            self.request("ARM")["status"],
            "ACK",
        )

    def authorize(
        self,
        cid="move-1",
        action="FORWARD",
    ):

        return self.protocol.authorize_local(
            cid,
            action,
            operator_confirmed=True,
        )

    def move(self, cid="move-1", left=30, right=30):

        return self.request(
            "MOVE",
            {
                "left": left,
                "right": right,
                "duration_ms": 100,
            },
            cid=cid,
        )

    def finish(self, cid):

        self.now += 0.12

        response = self.request("STATUS")

        self.assertEqual(response["status"], "ACK")

        state = response["payload"]

        self.assertEqual(state["state"], "READY")

        self.assertIsNone(
            state["incremental_policy"]["pending_command"]
        )

        self.assertTrue(
            self.protocol.confirm_local_stop(
                cid,
                operator_stopped=True,
            )[0]
        )

        self.assertEqual(
            self.request("HEARTBEAT")["status"],
            "ACK",
        )

    def test_01_three_authorized_pulses(self):

        self.arm()

        actions = (
            ("FORWARD", 30, 30),
            ("TURN_LEFT", -30, 30),
            ("TURN_RIGHT", 30, -30),
        )

        for index, (action, left, right) in enumerate(
            actions, start=1
        ):

            cid = f"move-{index}"

            self.assertTrue(
                self.authorize(cid, action)[0]
            )

            self.assertEqual(
                self.move(cid, left, right)["status"],
                "ACK",
            )

            self.finish(cid)

        self.assertEqual(len(self.executor.moves), 3)
        self.assertEqual(self.protocol.authorization.index, 3)
        self.assertTrue(self.protocol.authorization.terminal)

    def test_02_no_local_authorization(self):

        self.arm()

        self.assertEqual(
            self.move()["status"], "ERROR"
        )

        self.assertEqual(len(self.executor.moves), 0)

    def test_03_wrong_command_id(self):

        self.arm()
        self.authorize()

        self.assertEqual(
            self.move("wrong-id")["status"],
            "ERROR",
        )

        self.assertEqual(len(self.executor.moves), 0)

    def test_04_wrong_action(self):

        self.arm()
        self.authorize()

        self.assertEqual(
            self.move(
                left=-30, right=30
            )["status"],
            "ERROR",
        )

        self.assertEqual(len(self.executor.moves), 0)

    def test_05_expired_authorization(self):

        self.arm()
        self.authorize()

        for _ in range(11):

            self.now += 0.2

            self.assertEqual(
                self.request("HEARTBEAT")["status"],
                "ACK",
            )

        self.assertEqual(
            self.move()["status"],
            "ERROR",
        )

        self.assertEqual(len(self.executor.moves), 0)

    def test_06_stop_revokes_authorization(self):

        self.arm()
        self.authorize()

        self.assertEqual(
            self.request("STOP")["status"],
            "ACK",
        )

        self.assertEqual(
            self.move()["status"], "ERROR"
        )

    def test_07_disconnect_revokes_authorization(self):

        self.arm()
        self.authorize()

        self.protocol.invalidate_session()

        self.assertEqual(
            self.move()["status"], "ERROR"
        )

        self.assertEqual(len(self.executor.moves), 0)

    def test_08_operator_stop_required(self):

        self.arm()
        self.authorize()
        self.move()

        self.now += 0.12

        self.request("STATUS")

        self.assertFalse(
            self.protocol.confirm_local_stop(
                "move-1",
                operator_stopped=False,
            )[0]
        )

        self.assertTrue(
            self.protocol.authorization.terminal
        )

    def test_09_early_stop_confirmation(self):

        self.arm()
        self.authorize()
        self.move()

        self.assertFalse(
            self.protocol.confirm_local_stop(
                "move-1",
                operator_stopped=True,
            )[0]
        )

        self.assertTrue(
            self.protocol.authorization.terminal
        )

    def test_10_no_fourth_pulse(self):

        self.test_01_three_authorized_pulses()

        self.assertFalse(
            self.authorize("move-4")[0]
        )

        self.assertEqual(
            self.move("move-4")["status"],
            "ERROR",
        )

        self.assertEqual(len(self.executor.moves), 3)

    def test_11_remote_authorization_rejected(self):

        self.arm()

        response = self.request(
            "AUTHORIZE",
            {
                "operator_confirmed": True,
                "action": "FORWARD",
            },
        )

        self.assertEqual(response["status"], "ERROR")
        self.assertEqual(len(self.executor.moves), 0)

    def test_12_physical_executor_rejected(self):

        with self.assertRaises(TypeError):

            BenchSimulationProtocol(object())


if __name__ == "__main__":
    unittest.main()

"""Tests for dynamic ASEBA telemetry session binding."""

import time
import unittest

from src.execution.thymio_telemetry_bridge import (
    TelemetryBridge,
)


class TestTelemetryBinding(unittest.TestCase):

    def test_initially_unbound(self):

        bridge = TelemetryBridge()

        self.assertIsNone(bridge.node_id)

    def test_dynamic_binding(self):

        for node_id in (42792, 58360, 12345):

            with self.subTest(node_id=node_id):

                bridge = TelemetryBridge()

                bridge.bind_node(node_id)

                self.assertEqual(
                    bridge.node_id,
                    node_id,
                )

    def test_same_node_binding(self):

        bridge = TelemetryBridge()

        bridge.bind_node(42792)
        bridge.bind_node(42792)

        self.assertEqual(
            bridge.node_id,
            42792,
        )

    def test_different_node_binding_rejected(self):

        bridge = TelemetryBridge()

        bridge.bind_node(42792)

        with self.assertRaisesRegex(
            RuntimeError,
            "TELEMETRY_NODE_REBIND_FORBIDDEN",
        ):
            bridge.bind_node(58360)

        self.assertEqual(
            bridge.node_id,
            42792,
        )

        self.assertIsNotNone(bridge.error)

    def test_invalid_node_id(self):

        for node_id in (None, -1, 0, 65535, True, "42792"):

            with self.subTest(node_id=node_id):

                bridge = TelemetryBridge()

                with self.assertRaises(ValueError):

                    bridge.bind_node(node_id)

    def test_unbound_confirmation_rejected(self):

        bridge = TelemetryBridge()

        with self.assertRaisesRegex(
            RuntimeError,
            "TELEMETRY_NODE_NOT_BOUND",
        ):

            bridge.begin_confirmation()

    def test_unbound_messages_ignored(self):

        bridge = TelemetryBridge()

        bridge.receive(
            42792,
            0,
            [0],
            {"motor.left.target": 0},
            time.monotonic_ns(),
        )

        self.assertEqual(
            bridge.records,
            [],
        )

    def test_other_node_messages_ignored(self):

        bridge = TelemetryBridge()

        bridge.bind_node(42792)

        bridge.receive(
            58360,
            0,
            [0],
            {"motor.left.target": 0},
            time.monotonic_ns(),
        )

        self.assertEqual(
            bridge.records,
            [],
        )

    def test_bound_node_messages_accepted(self):

        bridge = TelemetryBridge()

        bridge.bind_node(42792)

        bridge.receive(
            42792,
            0,
            [0],
            {"motor.left.target": 0},
            time.monotonic_ns(),
        )

        self.assertEqual(
            len(bridge.records),
            1,
        )

    def test_explicit_constructor_binding(self):

        bridge = TelemetryBridge(
            node_id=42792
        )

        self.assertEqual(
            bridge.node_id,
            42792,
        )


if __name__ == "__main__":
    unittest.main()

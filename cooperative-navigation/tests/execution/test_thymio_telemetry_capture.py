"""Telemetry capture and dynamic session binding tests."""

import asyncio
import unittest
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock, patch

from thymiodirect.connection import Connection

from src.execution.thymio_telemetry_capture import (
    TelemetryCapture,
)


class TelemetryCaptureTests(unittest.TestCase):

    def setUp(self):

        self.capture = TelemetryCapture()

        self.controller = Mock()

        self.controller.conn = object()
        self.controller.node_id = 42792
        self.controller.device_uuid = "test-device-uuid"

        self.controller.validar_identidade_sessao.return_value = {
            "node_id": self.controller.node_id,
            "device_uuid": self.controller.device_uuid,
        }

        self.capture.install()

        self.addCleanup(self.capture.close)

        self.capture.bind_controller(self.controller)

    def test_01_done_event(self):

        self.capture.events.append({
            "event_id": 101,
            "args": [1],
            "received_ns": 1_000_000_000,
        })

        event = self.capture.find_done(1)

        self.assertEqual(
            event["received_ns"],
            1_000_000_000,
        )

    def test_02_missing_done(self):

        with self.assertRaisesRegex(
            RuntimeError,
            "DONE_EVENT_MISSING_OR_DUPLICATED",
        ):

            self.capture.find_done(1)

    def test_03_wrong_sequence(self):

        self.capture.events.append({
            "event_id": 101,
            "args": [2],
            "received_ns": 1_000_000_000,
        })

        with self.assertRaisesRegex(
            RuntimeError,
            "DONE_EVENT_MISSING_OR_DUPLICATED",
        ):

            self.capture.find_done(1)

    def test_04_duplicate_done(self):

        event = {
            "event_id": 101,
            "args": [1],
            "received_ns": 1_000_000_000,
        }

        self.capture.events.extend([
            event,
            dict(event),
        ])

        with self.assertRaisesRegex(
            RuntimeError,
            "DONE_EVENT_MISSING_OR_DUPLICATED",
        ):

            self.capture.find_done(1)

    def test_05_ack_not_done(self):

        self.capture.events.append({
            "event_id": 100,
            "args": [1],
            "received_ns": 1_000_000_000,
        })

        with self.assertRaisesRegex(
            RuntimeError,
            "DONE_EVENT_MISSING_OR_DUPLICATED",
        ):

            self.capture.find_done(1)

    def test_06_restore_original_handler(self):

        original = self.capture.original

        self.capture.close()

        self.assertIs(
            Connection.handle_message,
            original,
        )

    def test_07_original_protection_failure(self):

        check = Mock(
            side_effect=RuntimeError(
                "ORIGINAL_SAFETY_CHECK_FAILED"
            )
        )

        with patch.object(
            self.capture.bridge,
            "begin_confirmation",
        ), self.assertRaisesRegex(
            RuntimeError,
            "ORIGINAL_SAFETY_CHECK_FAILED",
        ):

            self.capture.confirm_stationary(
                1_000_000_000,
                check,
            )

        check.assert_called_once()

    def test_08_dynamic_identity_binding(self):

        self.assertEqual(
            self.capture.bridge.node_id,
            self.controller.node_id,
        )

        self.assertEqual(
            self.capture.bound_uuid,
            self.controller.device_uuid,
        )

        self.assertIs(
            self.capture.bound_connection,
            self.controller.conn,
        )

    def test_09_connection_changed(self):

        self.controller.conn = object()

        with self.assertRaisesRegex(
            RuntimeError,
            "CAPTURE_NOT_BOUND",
        ):

            self.capture.validate_binding()

    def test_10_node_changed(self):

        self.controller.validar_identidade_sessao.return_value = {
            "node_id": 12345,
            "device_uuid": self.controller.device_uuid,
        }

        with self.assertRaisesRegex(
            RuntimeError,
            "CAPTURE_IDENTITY_CHANGED",
        ):

            self.capture.validate_binding()

    def test_11_uuid_changed(self):

        self.controller.validar_identidade_sessao.return_value = {
            "node_id": self.controller.node_id,
            "device_uuid": "different-device-uuid",
        }

        with self.assertRaisesRegex(
            RuntimeError,
            "CAPTURE_IDENTITY_CHANGED",
        ):

            self.capture.validate_binding()

    def test_12_controller_rebinding_rejected(self):

        other = Mock()

        other.conn = object()
        other.node_id = 12345
        other.device_uuid = "other-device"

        other.validar_identidade_sessao.return_value = {
            "node_id": other.node_id,
            "device_uuid": other.device_uuid,
        }

        with self.assertRaisesRegex(
            RuntimeError,
            "CAPTURE_REBIND_FORBIDDEN",
        ):

            self.capture.bind_controller(other)

    def test_13_unbound_capture_rejected(self):

        capture = TelemetryCapture()

        with self.assertRaisesRegex(
            RuntimeError,
            "CAPTURE_NOT_BOUND",
        ):

            capture.find_done(1)

    def test_14_valid_connection_event_accepted(self):

        message = SimpleNamespace(
            source_node=self.controller.node_id,
            id=101,
            user_event_arg=[1],
        )

        with patch.object(
            self.capture,
            "original",
            new_callable=AsyncMock,
        ):

            asyncio.run(
                Connection.handle_message(
                    self.controller.conn,
                    message,
                )
            )

        event = self.capture.find_done(1)

        self.assertEqual(event["event_id"], 101)
        self.assertEqual(event["args"], [1])

    def test_15_other_connection_event_ignored(self):

        message = SimpleNamespace(
            source_node=self.controller.node_id,
            id=101,
            user_event_arg=[1],
        )

        with patch.object(
            self.capture,
            "original",
            new_callable=AsyncMock,
        ):

            asyncio.run(
                Connection.handle_message(
                    object(),
                    message,
                )
            )

        self.assertEqual(
            self.capture.events,
            [],
        )

    def test_16_other_node_event_ignored(self):

        message = SimpleNamespace(
            source_node=12345,
            id=101,
            user_event_arg=[1],
        )

        with patch.object(
            self.capture,
            "original",
            new_callable=AsyncMock,
        ):

            asyncio.run(
                Connection.handle_message(
                    self.controller.conn,
                    message,
                )
            )

        self.assertEqual(
            self.capture.events,
            [],
        )


if __name__ == "__main__":
    unittest.main()

"""V409.8 - ASEBA telemetry capture.

Diagnostic interface without movement authorization.
"""

import time

from thymiodirect.connection import Connection, Message

from src.execution.thymio_telemetry_bridge import (
    TelemetryBridge,
)


class TelemetryCapture:

    def __init__(self):

        self.bridge = TelemetryBridge()

        self.original = None
        self.installed = False

        self.events = []
        self.bound_connection = None
        self.bound_controller = None
        self.bound_uuid = None

    def bind_controller(self, controller):

        if not self.installed:
            raise RuntimeError("CAPTURE_NOT_INSTALLED")

        identity = controller.validar_identidade_sessao()

        if (
            controller.conn is None
            or identity["node_id"] != controller.node_id
            or not identity["device_uuid"]
            or identity["device_uuid"] != controller.device_uuid
        ):
            raise RuntimeError("INVALID_CAPTURE_IDENTITY")

        if self.bound_connection is not None:

            if (
                self.bound_connection is not controller.conn
                or self.bound_controller is not controller
                or self.bound_uuid != identity["device_uuid"]
                or self.bridge.node_id != identity["node_id"]
            ):
                raise RuntimeError("CAPTURE_REBIND_FORBIDDEN")

            return

        self.bridge.bind_node(identity["node_id"])

        self.events.clear()

        self.bound_uuid = identity["device_uuid"]
        self.bound_controller = controller

        # Publish the connection only after binding is complete.
        self.bound_connection = controller.conn

        print(
            "TELEMETRY BOUND:",
            identity["node_id"],
            "| UUID:",
            self.bound_uuid,
            flush=True,
        )

    def validate_binding(self):

        if (
            not self.installed
            or self.bound_controller is None
            or self.bound_connection is None
            or self.bound_controller.conn
            is not self.bound_connection
        ):
            raise RuntimeError("CAPTURE_NOT_BOUND")

        identity = (
            self.bound_controller.validar_identidade_sessao()
        )

        if (
            identity["node_id"] != self.bridge.node_id
            or identity["device_uuid"] != self.bound_uuid
        ):
            raise RuntimeError("CAPTURE_IDENTITY_CHANGED")

    def install(self):

        if self.installed:
            raise RuntimeError("CAPTURE_ALREADY_INSTALLED")

        self.original = Connection.handle_message

        async def observed_handle(connection, msg):

            received_ns = time.monotonic_ns()

            if (
                self.bound_connection is not None
                and connection is self.bound_connection
                and msg.source_node == self.bridge.node_id
            ):

                if msg.id == Message.ID_VARIABLES:

                    with connection.input_lock:

                        node = connection.remote_nodes.get(
                            msg.source_node
                        )

                        offsets = (
                            dict(node.var_offset)
                            if node is not None
                            else {}
                        )

                    self.bridge.receive(
                        node_id=msg.source_node,
                        offset=msg.var_offset,
                        data=msg.var_data,
                        variable_offsets=offsets,
                        received_ns=received_ns,
                    )

                elif msg.id in (100, 101, 102, 103):

                    self.events.append({
                        "event_id": msg.id,
                        "args": list(msg.user_event_arg),
                        "received_ns": received_ns,
                    })

            await self.original(connection, msg)

        Connection.handle_message = observed_handle

        self.installed = True

    def close(self):

        if self.installed:

            Connection.handle_message = self.original

            self.installed = False
            self.bound_connection = None
            self.bound_controller = None
            self.bound_uuid = None

    def __enter__(self):

        self.install()

        return self

    def __exit__(self, *exc):

        self.close()

    def find_done(self, sequence):

        self.validate_binding()

        matches = [
            event
            for event in self.events
            if event["event_id"] == 101
            and event["args"] == [sequence]
        ]

        if len(matches) != 1:

            raise RuntimeError(
                "DONE_EVENT_MISSING_OR_DUPLICATED"
            )

        return matches[0]

    def confirm_stationary(self, after_ns, check):

        self.validate_binding()

        self.bridge.begin_confirmation(
            after_ns=after_ns
        )

        while True:

            # Preserve the original V308 protection.
            check()

            confirmed, reason = self.bridge.status()

            if self.bridge.error is not None:

                raise RuntimeError(
                    self.bridge.error
                )

            if self.bridge.monitor.confirmation.fault_latched:

                raise RuntimeError(reason)

            if confirmed:

                check()

                confirmed, reason = self.bridge.status()

                if not confirmed:
                    raise RuntimeError(reason)

                return {
                    "reason": reason,
                    "after_ns": after_ns,
                    "confirmed_ns": time.monotonic_ns(),
                    "observations": (
                        self.bridge.monitor.confirmation.accepted
                    ),
                    "anomalies": (
                        self.bridge.monitor.anomalies
                    ),
                }

            time.sleep(0.02)

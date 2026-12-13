"""V409.5 - ASEBA telemetry bridge.

Passive reception of motor variables.
No motor commands and no movement authorization.
"""

import threading
import time

from src.execution.thymio_stop_monitor import StopMonitor
from src.execution.thymio_telemetry import VARIABLES


class TelemetryBridge:

    def __init__(self, node_id=None):

        if node_id is not None and (
            type(node_id) is not int
            or not 1 <= node_id <= 65534
        ):
            raise ValueError("INVALID_TELEMETRY_NODE")

        self.node_id = node_id
        self.lock = threading.Lock()

        self.monitor = None
        self.records = []
        self.error = None

    def bind_node(self, node_id):

        if type(node_id) is not int or not 1 <= node_id <= 65534:
            raise ValueError("INVALID_TELEMETRY_NODE")

        with self.lock:

            if self.error is not None:
                raise RuntimeError(self.error)

            if self.node_id is not None:

                if self.node_id != node_id:

                    self.error = "TELEMETRY_NODE_REBIND_FORBIDDEN"

                    raise RuntimeError(self.error)

                return

            if self.monitor is not None:
                raise RuntimeError("TELEMETRY_MONITOR_ALREADY_ACTIVE")

            self.records.clear()

            self.node_id = node_id

    def begin_confirmation(self, after_ns=None):

        with self.lock:

            if self.node_id is None:
                raise RuntimeError("TELEMETRY_NODE_NOT_BOUND")

            if self.monitor is not None:
                raise RuntimeError(
                    "CONFIRMATION_ALREADY_STARTED"
                )

            if self.error is not None:
                raise RuntimeError(self.error)

            now_ns = time.monotonic_ns()

            if after_ns is None:
                after_ns = now_ns

            if (
                type(after_ns) is not int
                or after_ns <= 0
                or after_ns > now_ns
            ):
                raise ValueError(
                    "INVALID_CONFIRMATION_BOUNDARY"
                )

            self.monitor = StopMonitor(
                after_ns=after_ns
            )

            # Recover messages received before monitor activation.
            # Preserve arrival order to detect timestamp regressions.

            for record in self.records:

                if record["received_ns"] > after_ns:

                    self.monitor.ingest(
                        record["variables"],
                        record["received_ns"],
                    )

    def receive(
        self,
        node_id,
        offset,
        data,
        variable_offsets,
        received_ns,
    ):

        with self.lock:

            if self.node_id is None:
                return

            if node_id != self.node_id:
                return

            try:

                values = {}

                for name in VARIABLES:

                    address = variable_offsets.get(name)

                    if address is None:
                        continue

                    index = address - offset

                    if 0 <= index < len(data):

                        values[name] = data[index]

                if not values:
                    return

                self.records.append({
                    "received_ns": received_ns,
                    "variables": values,
                })

                if (
                    self.monitor is not None
                    and received_ns > self.monitor.after_ns
                ):
                    self.monitor.ingest(
                        values,
                        received_ns,
                    )

            except Exception as error:  # noqa: BLE001

                self.error = str(error)

    def status(self):

        with self.lock:

            if self.error is not None:

                return False, self.error

            if self.monitor is None:

                return False, "NOT_STARTED"

            return self.monitor.status(
                time.monotonic_ns()
            )

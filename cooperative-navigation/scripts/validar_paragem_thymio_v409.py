"""EXP32F - Live stationary stop confirmation.

Diagnostic only. No movement commands.
"""

import json
import sys
import time

from pathlib import Path
from datetime import datetime

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from thymiodirect.connection import Connection, Message

from src.execution.thymio_physical import (
    ThymioPhysicalAdapter,
)

from src.execution.thymio_telemetry_bridge import (
    TelemetryBridge,
)


bridge = TelemetryBridge()

adapter = ThymioPhysicalAdapter()

original = Connection.handle_message


async def observed_handle(self, msg):

    received_ns = time.monotonic_ns()

    if msg.id == Message.ID_VARIABLES:

        with self.input_lock:

            node = self.remote_nodes.get(
                msg.source_node
            )

            offsets = (
                dict(node.var_offset)
                if node is not None
                else {}
            )

        bridge.receive(
            node_id=msg.source_node,
            offset=msg.var_offset,
            data=msg.var_data,
            variable_offsets=offsets,
            received_ns=received_ns,
        )

    await original(self, msg)


report = {
    "version": "V409.5",
    "experiment": "EXP32F",
    "physical_move_attempts": 0,
    "navigation_authorized": False,
    "result": "FAIL",
}

if input(
    "Wheels suspended; type STOP CONFIRMATION ONLY: "
) != "STOP CONFIRMATION ONLY":

    raise SystemExit("CANCELLED")

Connection.handle_message = observed_handle

try:

    report["initial_status"] = adapter.connect()

    print("STARTING FRESH TELEMETRY CONFIRMATION")

    bridge.begin_confirmation()

    start = time.monotonic()

    while True:

        # Preserve the original V308 protection.
        adapter.status()

        confirmed, reason = bridge.status()

        if confirmed:

            # Original independent software check.
            report["final_status"] = adapter.status()

            confirmed, reason = bridge.status()

            if not confirmed:
                raise RuntimeError(reason)

            report["confirmation_time_ms"] = (
                time.monotonic() - start
            ) * 1000

            report["confirmation_reason"] = reason

            report["result"] = "PASS"

            break

        if bridge.error is not None:

            raise RuntimeError(bridge.error)

        if bridge.monitor.confirmation.fault_latched:

            raise RuntimeError(reason)

        time.sleep(0.02)

except BaseException as error:

    report["error"] = str(error)

    print("ERROR:", error)

finally:

    try:

        adapter.close()

        report["session_closed"] = True

    except BaseException as error:

        report["session_closed"] = False

        report["cleanup_error"] = str(error)

        report["result"] = "FAIL"

        print("SWITCH OFF THYMIO PHYSICALLY")

    Connection.handle_message = original


report["received_records"] = bridge.records

if bridge.monitor is not None:

    report["observations"] = (
        bridge.monitor.confirmation.accepted
    )

    report["messages"] = bridge.monitor.messages

    report["anomalies"] = bridge.monitor.anomalies

    report["fault_latched"] = (
        bridge.monitor.confirmation.fault_latched
    )

stamp = datetime.now().strftime(
    "%Y%m%d_%H%M%S_%f"
)

output = (
    ROOT
    / "evidencias/seguranca/metricas"
    / f"EXP32F_THYMIO_STOP_CONFIRMATION_{stamp}.json"
)

output.write_text(
    json.dumps(report, indent=2, allow_nan=False)
    + "\n"
)

print("=" * 65)
print("RESULT:", report["result"])

print(
    "CONFIRMED OBSERVATIONS:",
    len(report.get("observations", [])),
)

print(
    "CONFIRMATION TIME MS:",
    report.get("confirmation_time_ms"),
)

print("ANOMALIES:", report.get("anomalies"))

print("PHYSICAL MOVE ATTEMPTS: 0")
print("NAVIGATION AUTHORIZED: FALSE")
print("REPORT:", output)

raise SystemExit(
    0 if report["result"] == "PASS" else 1
)

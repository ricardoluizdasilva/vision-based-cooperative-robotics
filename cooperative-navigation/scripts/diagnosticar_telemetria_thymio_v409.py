"""V409.2 - Passive motor telemetry diagnostics.

No movement commands.
Historical firmware and stop protections preserved.
"""

import json
import sys
import time
import threading

from pathlib import Path
from datetime import datetime
from collections import Counter

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from thymiodirect.connection import Connection, Message

from src.execution.thymio_physical import (
    ThymioPhysicalAdapter,
)


VARIABLES = (
    "motor.left.target",
    "motor.right.target",
    "motor.left.speed",
    "motor.right.speed",
)


def signed16(value):

    value = int(value) & 0xFFFF

    return value - 65536 if value >= 32768 else value


records = []

lock = threading.Lock()

original = Connection.handle_message

adapter = ThymioPhysicalAdapter()


async def observed_handle(self, msg):

    received_ns = time.monotonic_ns()

    if msg.id == Message.ID_VARIABLES:

        with self.input_lock:

            node = self.remote_nodes.get(
                msg.source_node
            )

            if node is not None:

                values = {}

                for name in VARIABLES:

                    offset = node.var_offset.get(name)

                    if offset is None:
                        continue

                    index = offset - msg.var_offset

                    if 0 <= index < len(msg.var_data):

                        raw = int(msg.var_data[index])

                        values[name] = {
                            "raw": raw,
                            "signed": signed16(raw),
                        }

                if values:

                    with lock:

                        records.append({
                            "received_ns": received_ns,
                            "node_id": msg.source_node,
                            "offset": msg.var_offset,
                            "length": len(msg.var_data),
                            "variables": values,
                        })

    await original(self, msg)


report = {
    "version": "V409.2",
    "experiment": "EXP32D",
    "physical_move_attempts": 0,
    "navigation_authorized": False,
    "result": "FAIL",
}

if input(
    "Wheels suspended; type TELEMETRY ONLY: "
) != "TELEMETRY ONLY":

    raise SystemExit("CANCELLED")

Connection.handle_message = observed_handle

started_ns = None
ended_ns = None

try:

    initial = adapter.connect()

    report["initial_status"] = initial

    print("COLLECTING TELEMETRY FOR 15 SECONDS")

    started_ns = time.monotonic_ns()

    deadline = time.monotonic() + 15

    while time.monotonic() < deadline:

        adapter.status()

        time.sleep(0.1)

    ended_ns = time.monotonic_ns()

    report["final_status"] = adapter.status()

    report["result"] = "COLLECTION_COMPLETED"

except BaseException as error:

    ended_ns = time.monotonic_ns()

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


samples = [
    record for record in records
    if started_ns is not None
    and ended_ns is not None
    and started_ns <= record["received_ns"] <= ended_ns
    and record["node_id"] == 58360
]

summary = {}

for name in VARIABLES:

    observations = [
        record for record in samples
        if name in record["variables"]
    ]

    values = [
        record["variables"][name]["signed"]
        for record in observations
    ]

    timestamps = [
        record["received_ns"]
        for record in observations
    ]

    intervals = [
        (b - a) / 1e6
        for a, b in zip(
            timestamps,
            timestamps[1:],
        )
    ]

    summary[name] = {
        "observations": len(values),
        "frequencies": dict(Counter(values)),
        "nonzero_observations": sum(
            value != 0 for value in values
        ),
        "mean_interval_ms": (
            sum(intervals) / len(intervals)
            if intervals else None
        ),
        "maximum_interval_ms": (
            max(intervals) if intervals else None
        ),
    }

    print("\nVARIABLE:", name)

    print(json.dumps(
        summary[name],
        indent=2,
    ))


report["summary"] = summary
report["records"] = records

report["collection_messages"] = len(samples)

report["complete_motor_messages"] = sum(
    set(record["variables"]) == set(VARIABLES)
    for record in samples
)

if report["result"] == "COLLECTION_COMPLETED":

    valid = all(
        item["observations"] >= 20
        and item["nonzero_observations"] == 0
        for item in summary.values()
    )

    report["result"] = (
        "PASS" if valid else "FAIL"
    )

stamp = datetime.now().strftime(
    "%Y%m%d_%H%M%S_%f"
)

output = (
    ROOT
    / "evidencias/seguranca/metricas"
    / f"EXP32D_THYMIO_TELEMETRY_{stamp}.json"
)

output.write_text(
    json.dumps(report, indent=2, allow_nan=False)
    + "\n"
)

print("\n" + "=" * 65)
print("RESULT:", report["result"])
print("VARIABLE MESSAGES:", len(samples))
print(
    "COMPLETE MOTOR MESSAGES:",
    report["complete_motor_messages"],
)
print("PHYSICAL MOVE ATTEMPTS: 0")
print("REPORT:", output)

raise SystemExit(
    0 if report["result"] == "PASS" else 1
)

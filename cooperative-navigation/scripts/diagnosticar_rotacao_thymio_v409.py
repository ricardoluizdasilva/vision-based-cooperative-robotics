"""EXP32G - Suspended wheel angular diagnostics.

Single supervised pulse.
Original V308 safety protections preserved.
"""

import json
import sys
import time

from pathlib import Path
from datetime import datetime

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.execution.thymio_physical import (
    ThymioPhysicalAdapter,
)

from src.execution.thymio_telemetry_capture import (
    TelemetryCapture,
)

from src.execution.thymio_telemetry import signed16


print("EXP32G - SUSPENDED WHEEL DIAGNOSTICS")
print("LEFT ROTATION: -100, +100")
print("DURATION: 500 ms")
print("AUTONOMOUS NAVIGATION: DISABLED")

if input(
    "Wheels suspended; type ONE SUSPENDED LEFT: "
) != "ONE SUSPENDED LEFT":

    raise SystemExit("CANCELLED")

adapter = ThymioPhysicalAdapter()
capture = TelemetryCapture()

report = {
    "version": "V409.9",
    "experiment": "EXP32G",
    "wheels_suspended": True,
    "action": "TURN_LEFT",
    "physical_move_attempts": 0,
    "navigation_authorized": False,
    "result": "FAIL",
}

try:

    capture.install()

    report["initial_status"] = adapter.connect()

    if not report["initial_status"]["stopped"]:
        raise RuntimeError("INITIAL_STOP_NOT_CONFIRMED")

    print("EXECUTING SINGLE SUSPENDED PULSE")

    report["physical_move_attempts"] += 1

    report["movement"] = adapter.controller.impulso(
        -100,
        100,
        0.5,
        deadline=time.monotonic() + 0.2,
    )

    report["final_status"] = adapter.status()

    report["fresh_stop_confirmation"] = (
        capture.confirm_stationary(
            time.monotonic_ns(),
            adapter.status,
        )
    )

    report["result"] = "PASS"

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

    finally:

        capture.close()

report["telemetry_records"] = capture.bridge.records
report["aseba_events"] = capture.events

done = [
    event for event in capture.events
    if event["event_id"] == 101
    and event["args"] == [1]
]

print("\n=== POST-DONE SPEED OBSERVATIONS ===")

if len(done) == 1:

    reference = done[0]["received_ns"]

    for record in capture.bridge.records:

        if record["received_ns"] <= reference:
            continue

        speeds = {
            name: signed16(value)
            for name, value in record["variables"].items()
            if name.endswith(".speed")
        }

        if speeds:

            elapsed_ms = (
                record["received_ns"] - reference
            ) / 1e6

            print(
                f"+{elapsed_ms:.3f} ms",
                speeds,
            )

else:

    print("DONE EVENT MISSING OR DUPLICATED")
    report["result"] = "FAIL"

stamp = datetime.now().strftime(
    "%Y%m%d_%H%M%S_%f"
)

output = (
    ROOT
    / "evidencias/seguranca/metricas"
    / f"EXP32G_THYMIO_SUSPENDED_LEFT_{stamp}.json"
)

output.write_text(
    json.dumps(report, indent=2, allow_nan=False)
    + "\n"
)

print("\n" + "=" * 65)
print("RESULT:", report["result"])
print("PHYSICAL MOVE ATTEMPTS:", report["physical_move_attempts"])
print("NAVIGATION AUTHORIZED: FALSE")
print("REPORT:", output)

raise SystemExit(
    0 if report["result"] == "PASS" else 1
)

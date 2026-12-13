"""EXP27C.2 - Keyestudio physical diagnostics."""

import json
import math
import statistics
import sys
import time

from pathlib import Path
from datetime import datetime


ROOT = Path(__file__).resolve().parents[1]

sys.path.insert(0, str(ROOT))

from src.execution.keyestudio_physical import (
    KeyestudioPhysicalAdapter,
)


adapter = KeyestudioPhysicalAdapter()

report = {
    "version": "V407.2",
    "experiment": "EXP27C.2",
    "mode": "PHYSICAL_DIAGNOSTICS_ONLY",
    "navigation_authorized": False,
    "physical_move_commands_sent": 0,
    "samples": [],
    "checks": {},
    "errors": [],
    "result": "FAIL",
}

print("=" * 60)
print("EXP27C.2 - KEYESTUDIO PHYSICAL COMMUNICATION")
print("PHYSICAL MOVEMENT DISABLED")
print("=" * 60)

confirmation = input(
    "Quatro rodas suspensas e operador presente? "
    "Escreva SIM: "
)

if confirmation != "SIM":
    raise SystemExit("EXPERIMENT CANCELLED")


def require(condition, description):

    if not condition:
        raise RuntimeError(description)


try:

    start = time.monotonic_ns()

    initial = adapter.connect()

    report["connection_time_ms"] = (
        time.monotonic_ns() - start
    ) / 1e6

    report["initial_status"] = initial

    require(
        initial["state"] == "DISARMED",
        "INITIAL_STATE_NOT_DISARMED",
    )

    report["checks"]["connection"] = True
    report["checks"]["initial_safety_status"] = True

    print("\nINITIAL STATUS:")
    print(json.dumps(initial, indent=2))

    try:

        adapter.arm()

    except RuntimeError as error:

        require(
            str(error) == "PHYSICAL_ARM_DISABLED",
            "UNEXPECTED_ARM_ERROR",
        )

        report["checks"]["physical_arm_blocked"] = True

    else:

        raise RuntimeError("ARM_SHOULD_BE_BLOCKED")

    try:

        adapter.move(None)

    except RuntimeError as error:

        require(
            str(error) == "PHYSICAL_MOVEMENT_DISABLED",
            "UNEXPECTED_MOVE_ERROR",
        )

        report["checks"]["physical_move_blocked"] = True

    else:

        raise RuntimeError("MOVE_SHOULD_BE_BLOCKED")

    print("\nMONITORING DISARMED STATE")

    deadline = time.monotonic() + 30.0

    index = 0

    while time.monotonic() < deadline:

        state = adapter.status()

        index += 1

        report["samples"].append({
            "sample": index,
            "status_rtt_ms": adapter.requests[-1]["rtt_ms"],
            "status": state,
        })

        if index % 10 == 0:

            print(
                f"Sample {index:03d} | "
                f"State: {state['state']} | "
                f"RTT: {adapter.requests[-1]['rtt_ms']:.3f} ms",
                flush=True,
            )

        time.sleep(0.2)

    require(
        index > 0,
        "NO_MONITORING_SAMPLES",
    )

    report["checks"]["monitoring_completed"] = True

    report["final_status"] = adapter.status()

    report["result"] = "PASS_DIAGNOSTICS"

except BaseException as error:

    report["errors"].append({
        "type": type(error).__name__,
        "message": str(error),
    })

    print("\nERROR:", error)

finally:

    print("\nCLOSING DIAGNOSTIC SESSION")

    try:

        adapter.close()

        report["checks"]["shutdown_call_completed"] = True

    except BaseException as error:

        report["errors"].append({
            "type": type(error).__name__,
            "message": str(error),
        })

        report["result"] = "FAIL"

    times = [
        item["status_rtt_ms"]
        for item in report["samples"]
    ]

    if times:

        ordered = sorted(times)

        report["metrics"] = {
            "samples": len(times),
            "min_rtt_ms": min(times),
            "mean_rtt_ms": statistics.mean(times),
            "p95_rtt_ms": ordered[
                math.ceil(0.95 * len(times)) - 1
            ],
            "max_rtt_ms": max(times),
        }

    report["requests"] = adapter.requests

    output_dir = (
        ROOT / "evidencias/seguranca/metricas"
    )

    output_dir.mkdir(
        parents=True, exist_ok=True
    )

    stamp = datetime.now().strftime(
        "%Y%m%d_%H%M%S_%f"
    )

    output = output_dir / (
        f"V407_EXP27C2_{stamp}.json"
    )

    output.write_text(
        json.dumps(
            report,
            indent=2,
            allow_nan=False,
        ) + "\n"
    )

    print("\n" + "=" * 60)
    print("SAMPLES:", len(report["samples"]))
    print("CHECKS:", report["checks"])
    print("METRICS:", report.get("metrics"))
    print("ERRORS:", report["errors"])
    print("RESULT:", report["result"])
    print("PHYSICAL MOVE COMMANDS SENT: 0")
    print("NAVIGATION AUTHORIZED: FALSE")
    print("REPORT:", output)

raise SystemExit(
    report["result"] != "PASS_DIAGNOSTICS"
)

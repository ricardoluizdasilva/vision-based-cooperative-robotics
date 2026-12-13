"""EXP27C.1 - Physical communication without movement."""

import json
import sys
import time
import statistics

from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

sys.path.insert(0, str(ROOT))

from src.execution.thymio_physical import (
    ThymioPhysicalAdapter,
)


report = {
    "version": "V407.2",
    "experiment": "EXP27C.1",
    "mode": "PHYSICAL_DIAGNOSTICS_ONLY",
    "robot": "Thymio",
    "navigation_authorized": False,
    "physical_move_commands_sent": 0,
    "samples": [],
    "checks": {},
    "errors": [],
    "result": "FAIL",
}

adapter = ThymioPhysicalAdapter()

print("=" * 60)
print("EXP27C.1 - THYMIO PHYSICAL COMMUNICATION")
print("PHYSICAL MOVEMENT DISABLED")
print("=" * 60)

confirmation = input(
    "Thymio ligado, rodas suspensas e operador presente? "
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
        initial["connected"],
        "COMMUNICATION_NOT_ESTABLISHED",
    )

    require(
        initial["executor_loaded"],
        "EXECUTOR_NOT_LOADED",
    )

    require(
        initial["stopped"],
        "INITIAL_IMMOBILITY_NOT_CONFIRMED",
    )

    report["checks"]["connection"] = True
    report["checks"]["executor_loaded"] = True
    report["checks"]["initial_immobility"] = True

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

    print("\nMONITORING IMMOBILITY")

    deadline = time.monotonic() + 30.0

    index = 0

    while time.monotonic() < deadline:

        start = time.monotonic_ns()

        status = adapter.status()

        elapsed = (
            time.monotonic_ns() - start
        ) / 1e6

        require(
            status["stopped"],
            "UNEXPECTED_MOTOR_ACTIVITY",
        )

        require(
            status["navigation_authorized"] is False,
            "UNEXPECTED_AUTHORIZATION",
        )

        index += 1

        report["samples"].append({
            "sample": index,
            "status_call_ms": elapsed,
            "status": status,
        })

        if index % 10 == 0:

            print(
                f"Sample {index:03d} | "
                f"Stopped: {status['stopped']} | "
                f"Status call: {elapsed:.3f} ms",
                flush=True,
            )

        time.sleep(0.2)

    require(
        len(report["samples"]) > 0,
        "NO_MONITORING_SAMPLES",
    )

    report["final_status_before_shutdown"] = (
        adapter.status()
    )

    report["checks"]["monitoring_completed"] = True
    report["result"] = "PASS_DIAGNOSTICS"

except BaseException as error:

    report["errors"].append({
        "type": type(error).__name__,
        "message": str(error),
    })

    print("\nERROR:", error)

finally:

    print("\nSTOPPING AND CLOSING SESSION")

    try:

        adapter.close()

        report["checks"]["shutdown_call_completed"] = True

    except BaseException as error:

        report["errors"].append({
            "type": type(error).__name__,
            "message": str(error),
        })

        report["checks"]["shutdown_call_completed"] = False

        report["result"] = "FAIL"

        print("SHUTDOWN ERROR:", error)
        print("SWITCH OFF THYMIO PHYSICALLY")

    times = [
        item["status_call_ms"]
        for item in report["samples"]
    ]

    if times:

        report["metrics"] = {
            "samples": len(times),
            "min_status_call_ms": min(times),
            "mean_status_call_ms": statistics.mean(times),
            "max_status_call_ms": max(times),
        }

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
        f"V407_EXP27C1_{stamp}.json"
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

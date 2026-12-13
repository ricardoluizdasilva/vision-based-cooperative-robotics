"""EXP32E - Recorded motor telemetry replay.

Offline validation. No robot communication.
"""

import json
import sys
import statistics

from pathlib import Path
from datetime import datetime
from collections import Counter

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.execution.thymio_telemetry import (
    MotorTelemetry,
    VARIABLES,
)

source = (
    ROOT
    / "evidencias/seguranca/metricas"
    / "EXP32D_THYMIO_TELEMETRY_20261206_210355_399817.json"
)

original = json.loads(source.read_text())

records = sorted(
    [
        record
        for record in original["records"]
        if record["node_id"] == 58360
    ],
    key=lambda record: record["received_ns"],
)

assert records, "NO_TELEMETRY_RECORDS"

telemetry = MotorTelemetry()

after_ns = records[0]["received_ns"]

reasons = Counter()
accepted = []
history = []

last_sequences = {}
skews = []

for record in records:

    now_ns = record["received_ns"]

    values = {
        name: item["raw"]
        for name, item in record["variables"].items()
    }

    telemetry.ingest(
        values,
        received_ns=now_ns,
    )

    valid, reason = telemetry.validate(
        after_ns=after_ns,
        now_ns=now_ns,
        max_age_ms=650,
        max_skew_ms=50,
    )

    reasons[reason] += 1

    entry = {
        "timestamp_ns": now_ns,
        "valid": valid,
        "reason": reason,
        "independent_observation": False,
    }

    if valid:

        snapshot = telemetry.snapshot()

        sequences = {
            name: sample["sequence"]
            for name, sample in snapshot.items()
        }

        independent = all(
            sequences[name] > last_sequences.get(name, 0)
            for name in VARIABLES
        )

        if independent:

            timestamps = [
                sample["received_ns"]
                for sample in snapshot.values()
            ]

            skew = (
                max(timestamps) - min(timestamps)
            ) / 1e6

            skews.append(skew)

            entry["independent_observation"] = True

            accepted.append({
                "timestamp_ns": now_ns,
                "skew_ms": skew,
                "samples": snapshot,
            })

            last_sequences = sequences

    history.append(entry)


checks = {
    "minimum_independent_observations": (
        len(accepted) >= 20
    ),
    "all_accepted_values_zero": all(
        sample["value"] == 0
        for entry in accepted
        for sample in entry["samples"].values()
    ),
    "all_accepted_skews_valid": all(
        skew <= 50 for skew in skews
    ),
}

report = {
    "version": "V409.2",
    "experiment": "EXP32E",
    "source": str(source.relative_to(ROOT)),
    "total_messages": len(records),
    "validation_reasons": dict(reasons),
    "independent_observations": len(accepted),
    "mean_skew_ms": (
        statistics.mean(skews) if skews else None
    ),
    "median_skew_ms": (
        statistics.median(skews) if skews else None
    ),
    "maximum_skew_ms": max(skews) if skews else None,
    "checks": checks,
    "accepted_observations": accepted,
    "history": history,
    "physical_commands_sent": 0,
    "navigation_authorized": False,
    "result": (
        "PASS" if all(checks.values()) else "FAIL"
    ),
}

print("=== EXP32E TELEMETRY REPLAY ===")

for key in (
    "total_messages",
    "validation_reasons",
    "independent_observations",
    "mean_skew_ms",
    "median_skew_ms",
    "maximum_skew_ms",
    "checks",
    "result",
):
    print(key.upper(), ":", report[key])

stamp = datetime.now().strftime(
    "%Y%m%d_%H%M%S_%f"
)

output = (
    ROOT
    / "evidencias/seguranca/metricas"
    / f"EXP32E_THYMIO_TELEMETRY_REPLAY_{stamp}.json"
)

output.write_text(
    json.dumps(report, indent=2, allow_nan=False)
    + "\n"
)

print("PHYSICAL COMMANDS SENT: 0")
print("REPORT:", output)

raise SystemExit(
    0 if report["result"] == "PASS" else 1
)

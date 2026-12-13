"""V416.3 - Keyestudio static geometry validation.

Read-only localization measurements.
No physical motor access.
"""

import argparse
import json
import math
import time
import statistics

from pathlib import Path
from datetime import datetime

from src.safety.sensor_freshness import (
    validate_sensor_freshness,
    boottime_ns,
)

ROOT = Path(__file__).resolve().parents[1]

POINTS = {
    "P1": (25.0, 30.0),
    "P2": (75.0, 30.0),
    "P3": (75.0, 100.0),
    "P4": (25.0, 100.0),
    "P5": (50.0, 65.0),
}

parser = argparse.ArgumentParser()

parser.add_argument(
    "--point",
    choices=tuple(POINTS),
    required=True,
)

parser.add_argument(
    "--heading",
    type=float,
    default=90.0,
)

parser.add_argument(
    "--samples",
    type=int,
    default=50,
)

args = parser.parse_args()

if args.samples < 1:
    parser.error("--samples must be positive")

expected_x, expected_y = POINTS[args.point]

path = ROOT / "runtime/robot_poses.json"

samples = []
seen = set()
session = None

deadline = time.monotonic() + 60
started_ns = boottime_ns()

print("V416.3 - KEYESTUDIO GEOMETRY VALIDATION")
print("REFERENCE POINT:", args.point)
print("EXPECTED X:", expected_x)
print("EXPECTED Y:", expected_y)
print("EXPECTED HEADING:", args.heading)
print("PHYSICAL MOTION: DISABLED")

while len(samples) < args.samples:

    if time.monotonic() >= deadline:
        break

    try:
        state = json.loads(path.read_text())
    except (OSError, ValueError):
        time.sleep(0.02)
        continue

    valid, reason = validate_sensor_freshness(
        state,
        max_age_ms=500,
        now_ns=boottime_ns(),
    )

    if not valid:
        time.sleep(0.02)
        continue

    if state["sensor_timestamp_ns"] <= started_ns:
        time.sleep(0.02)
        continue

    if state.get("navigation_authorized") is not False:
        raise RuntimeError("UNEXPECTED_AUTHORIZATION")

    if session is None:
        session = state["session"]

    if state["session"] != session:
        raise RuntimeError("SESSION_CHANGED")

    frame = state["frame_id"]

    if frame in seen:
        time.sleep(0.02)
        continue

    robot = state.get("robots", {}).get("1")

    if robot is None:
        time.sleep(0.02)
        continue

    x = float(robot["x_cm"])
    y = float(robot["y_cm"])
    heading = float(robot["robot_heading_deg"])
    marker_size = float(
        robot["recovered_marker_size_cm"]
    )

    if not all(map(
        math.isfinite,
        (x, y, heading, marker_size),
    )):
        raise RuntimeError("INVALID_POSE")

    seen.add(frame)

    position_error = math.hypot(
        x - expected_x,
        y - expected_y,
    )

    heading_error = (
        (heading - args.heading + 180) % 360
    ) - 180

    samples.append({
        "frame_id": frame,
        "x_cm": x,
        "y_cm": y,
        "heading_deg": heading,
        "position_error_cm": position_error,
        "heading_error_deg": heading_error,
        "marker_size_cm": marker_size,
        "reference_rms_cm": (
            state["reference_rms_cm"]
        ),
    })

    if len(samples) % 10 == 0:

        print(
            "SAMPLES:",
            len(samples),
            "/",
            args.samples,
            flush=True,
        )

    time.sleep(0.01)

report = {
    "version": "V416.3",
    "experiment": "EXP43A_REALIGNED_CAMERA",
    "point": args.point,
    "session": session,
    "expected_position_cm": [
        expected_x, expected_y
    ],
    "expected_heading_deg": args.heading,
    "samples_collected": len(samples),
    "physical_commands_sent": 0,
    "navigation_authorized": False,
    "samples": samples,
    "result": "INCOMPLETE",
}

if samples:

    mean_x = statistics.mean(
        s["x_cm"] for s in samples
    )

    mean_y = statistics.mean(
        s["y_cm"] for s in samples
    )

    angles = [
        math.radians(s["heading_deg"])
        for s in samples
    ]

    mean_heading = math.degrees(
        math.atan2(
            statistics.mean(map(math.sin, angles)),
            statistics.mean(map(math.cos, angles)),
        )
    ) % 360

    report.update({
        "mean_x_cm": mean_x,
        "mean_y_cm": mean_y,
        "bias_x_cm": mean_x - expected_x,
        "bias_y_cm": mean_y - expected_y,
        "mean_heading_deg": mean_heading,
        "mean_position_error_cm": statistics.mean(
            s["position_error_cm"]
            for s in samples
        ),
        "max_position_error_cm": max(
            s["position_error_cm"]
            for s in samples
        ),
        "mean_absolute_heading_error_deg": (
            statistics.mean(
                abs(s["heading_error_deg"])
                for s in samples
            )
        ),
        "mean_marker_size_cm": statistics.mean(
            s["marker_size_cm"]
            for s in samples
        ),
        "mean_reference_rms_cm": statistics.mean(
            s["reference_rms_cm"]
            for s in samples
        ),
        "std_x_cm": statistics.pstdev(
            s["x_cm"] for s in samples
        ),
        "std_y_cm": statistics.pstdev(
            s["y_cm"] for s in samples
        ),
    })

    if len(samples) == args.samples:
        report["result"] = "COLLECTION_COMPLETE"

output = (
    ROOT / "evidencias/localizacao/EXP43A_geometry"
    / (
        f"V4163_{args.point}_"
        + datetime.now().strftime(
            "%Y%m%d_%H%M%S_%f"
        )
        + ".json"
    )
)

output.parent.mkdir(
    parents=True,
    exist_ok=True,
)

output.write_text(
    json.dumps(report, indent=2, allow_nan=False)
    + "\n"
)

print("=" * 65)

for key, value in report.items():

    if key != "samples":
        print(key.upper() + ":", value)

print("REPORT:", output)

raise SystemExit(
    0 if report["result"] == "COLLECTION_COMPLETE"
    else 1
)

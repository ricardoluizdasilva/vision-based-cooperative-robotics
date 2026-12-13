"""Static pose measurement without motor access."""

import argparse
import json
import math
import statistics
import sys
import time

from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.safety.sensor_freshness import (
    validate_sensor_freshness,
)

parser = argparse.ArgumentParser()

parser.add_argument(
    "--robot", choices=["0", "1"], required=True
)

parser.add_argument(
    "--label", required=True
)

args = parser.parse_args()

if not args.label.replace("_", "").replace("-", "").isalnum():
    parser.error("Invalid evidence label")

output = (
    ROOT / "evidencias/seguranca/cinematica"
    / f"{args.label}.json"
)

if output.exists():
    raise RuntimeError("Evidence already exists")

samples = []
last_frame = -1
session = None

deadline = time.monotonic() + 15

state_path = ROOT / "runtime/robot_poses.json"

while len(samples) < 10:

    if time.monotonic() >= deadline:
        raise RuntimeError("POSE_MEASUREMENT_TIMEOUT")

    try:
        state = json.loads(state_path.read_text())
    except (OSError, ValueError):
        time.sleep(0.02)
        continue

    valid, reason = validate_sensor_freshness(state)

    if not valid:
        samples.clear()
        time.sleep(0.02)
        continue

    if state.get("version") != "V407.2":
        raise RuntimeError("UNEXPECTED_LOCALIZATION_VERSION")

    if state.get("navigation_authorized") is not False:
        raise RuntimeError("UNEXPECTED_AUTHORIZATION")

    if session is None:
        session = state["session"]

    if state["session"] != session:
        raise RuntimeError("SESSION_CHANGED")

    if state["frame_id"] < last_frame:
        raise RuntimeError("FRAME_REGRESSION")

    if state["frame_id"] == last_frame:
        time.sleep(0.02)
        continue

    if last_frame >= 0 and state["frame_id"] != last_frame + 1:
        samples.clear()

    last_frame = state["frame_id"]

    robot = state["robots"][args.robot]

    values = [
        robot["x_cm"],
        robot["y_cm"],
        robot["robot_heading_deg"],
    ]

    if not all(math.isfinite(v) for v in values):
        raise RuntimeError("NONFINITE_POSE")

    samples.append({
        "frame_id": last_frame,
        "sensor_timestamp_ns": state["sensor_timestamp_ns"],
        "x_cm": values[0],
        "y_cm": values[1],
        "heading_deg": values[2],
    })

    print(
        f"Sample {len(samples)}/10 | "
        f"Frame {last_frame} | "
        f"X={values[0]:.3f} | "
        f"Y={values[1]:.3f} | "
        f"Heading={values[2]:.2f}"
    )

    time.sleep(0.02)

x = [s["x_cm"] for s in samples]
y = [s["y_cm"] for s in samples]
angles = [s["heading_deg"] for s in samples]

heading = math.degrees(
    math.atan2(
        sum(math.sin(math.radians(a)) for a in angles),
        sum(math.cos(math.radians(a)) for a in angles),
    )
) % 360

report = {
    "version": "V407.2",
    "label": args.label,
    "robot_id": args.robot,
    "session": session,
    "samples": samples,
    "mean_pose": {
        "x_cm": statistics.mean(x),
        "y_cm": statistics.mean(y),
        "heading_deg": heading,
    },
    "std_x_cm": statistics.pstdev(x),
    "std_y_cm": statistics.pstdev(y),
    "physical_commands_sent": 0,
    "navigation_authorized": False,
}

output.write_text(
    json.dumps(report, indent=2, allow_nan=False)
    + "\n"
)

print("\nMEAN POSE:")
print(json.dumps(report["mean_pose"], indent=2))
print("STD X:", report["std_x_cm"])
print("STD Y:", report["std_y_cm"])
print("REPORT:", output)
print("POSE MEASUREMENT: COMPLETED")

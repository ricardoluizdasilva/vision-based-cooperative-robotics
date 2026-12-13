"""Read-only static approach geometry characterization."""

import argparse
import json
import statistics
import time
from datetime import datetime
from pathlib import Path


def main():
    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--position",
        required=True,
        choices=("P1", "P2", "P3", "P4"),
    )

    args = parser.parse_args()

    source = Path(
        "runtime/robot_poses_experimental_v42105.json"
    )

    samples = []
    session = None
    last_frame = -1

    deadline = time.monotonic() + 15

    while len(samples) < 20:

        if time.monotonic() > deadline:
            raise RuntimeError("ACQUISITION_TIMEOUT")

        state = json.loads(source.read_text())

        if state.get("localization_valid") is not True:
            raise RuntimeError("LOCALIZATION_INVALID")

        age_ms = (
            time.clock_gettime_ns(time.CLOCK_BOOTTIME)
            - state["sensor_timestamp_ns"]
        ) / 1e6

        if not 0 <= age_ms <= 500:
            raise RuntimeError("STALE_SENSOR_FRAME")

        current_session = state["session"]

        if session is None:
            session = current_session

        if current_session != session:
            raise RuntimeError("SESSION_CHANGED")

        frame = state["frame_id"]

        if frame > last_frame:
            samples.append(state)
            last_frame = frame

        time.sleep(0.05)

    robots = {}

    for rid in ("0", "1"):

        observations = [
            sample["robots"][rid]
            for sample in samples
        ]

        errors = [
            robot["marker_size_max_error_percent"]
            for robot in observations
        ]

        robots[rid] = {
            "x_cm": statistics.mean(
                r["x_cm"] for r in observations
            ),
            "y_cm": statistics.mean(
                r["y_cm"] for r in observations
            ),
            "heading_deg": statistics.mean(
                r["robot_heading_deg"]
                for r in observations
            ),
            "std_x_cm": statistics.stdev(
                r["x_cm"] for r in observations
            ),
            "std_y_cm": statistics.stdev(
                r["y_cm"] for r in observations
            ),
            "marker_error_mean_percent":
                statistics.mean(errors),
            "marker_error_max_percent":
                max(errors),
            "operational_geometry_pass":
                max(errors) <= 5,
        }

    report = {
        "version": "V421.0.5-experimental",
        "experiment": "STATIC_GEOMETRY_CHARACTERIZATION",
        "position": args.position,
        "session": session,
        "sample_count": len(samples),
        "robots": robots,
        "samples": samples,
        "physical_move_attempts": 0,
        "navigation_authorized": False,
    }

    folder = Path(
        "evidencias/validacao/aproximacao_v42105"
    )

    folder.mkdir(parents=True, exist_ok=True)

    stamp = datetime.now().strftime(
        "%Y%m%d_%H%M%S_%f"
    )

    output = folder / (
        f"{args.position}_EXPERIMENTAL_{stamp}.json"
    )

    output.write_text(
        json.dumps(
            report,
            indent=2,
            allow_nan=False,
        ) + "\n"
    )

    print("POSITION:", args.position)
    print("SAMPLES:", len(samples))
    print(json.dumps(robots, indent=2))
    print("REPORT:", output)
    print("NAVIGATION AUTHORIZED: False")
    print("PHYSICAL MOVE ATTEMPTS: 0")
    print("STATIC CHARACTERIZATION: COMPLETE")


if __name__ == "__main__":
    main()

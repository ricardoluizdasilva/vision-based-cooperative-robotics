"""Replay V422 frozen models; never writes operational state or controls hardware."""
import argparse
from datetime import datetime
import json
from pathlib import Path

import cv2
import numpy as np

from src.navigation.localization_v422 import (
    FrozenLocalization, HASHES, MODELS, NEW, REVALIDATION, read, require, sha256,
)


def wrap(a):
    return (a + 180) % 360 - 180


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", type=Path, default=Path(__file__).resolve().parents[1])
    root = parser.parse_args().root.resolve()
    loc = FrozenLocalization.load(root)
    previous = read(root / REVALIDATION, HASHES[REVALIDATION])
    report = {"experiment": "V422_OFFLINE_REPLAY", "opencv_version": cv2.__version__,
              "source_sha256": HASHES[REVALIDATION], "frames": [], "summary": {},
              "navigation_authorized": False, "physical_commands_sent": 0,
              "uncertainty_bound_certified": False, "historical_baseline_replaced": False}
    errors = {rid: [] for rid in MODELS}
    sizes = {rid: [] for rid in MODELS}
    differences = {rid: [] for rid in MODELS}
    angles = {rid: [] for rid in MODELS}
    print("========== V422 OFFLINE REPLAY ==========")
    print("OPENCV:", cv2.__version__)
    for code in ("V01", "V02", "V03", "V04"):
        source = previous["sources"][code]
        data = read(root / source["path"], source["sha256"])
        require(data["acquisition"] == code and data["valid_frames"] == 10 and len(data["records"]) == 10, "INVALID_SESSION")
        details = {rid: next(d for d in next(m for m in previous["robots"][rid]["ranking"] if m["model"] == model)["details"] if d["acquisition"] == code) for rid, model in MODELS.items()}
        for i, record in enumerate(data["records"]):
            state = loc.estimate_frame(record)
            report["frames"].append({"acquisition": code, "frame": i+1, **state})
            for rid, pose in state["robots"].items():
                xy = np.array([pose["x_cm"], pose["y_cm"]])
                sample = record["samples"][rid]
                require(np.array_equal(sample["corners_px"], record["marker_corners_px"][rid]), "SAMPLE_CORNERS_MISMATCH")
                expected = np.array(sample["expected_xy_cm"])
                error = float(np.linalg.norm(xy - expected))
                ae = float(wrap(pose["robot_heading_deg"] - sample["expected_heading_deg"]))
                differences[rid].append(float(np.linalg.norm(xy - details[rid]["predictions_cm"][i])))
                require(abs(wrap(ae - details[rid]["heading_errors_deg"][i])) <= 1e-4, "HEADING_REPLAY_MISMATCH")
                errors[rid].append(error)
                angles[rid].append(abs(ae))
                sizes[rid].append(pose["marker_size_max_error_percent"])
        print(code, "| FRAMES: 10")
    for rid in MODELS:
        v04 = [r["robots"][rid] for r in report["frames"] if r["acquisition"] == "V04"]
        measured = [float(np.hypot(p["x_cm"] - 64, p["y_cm"] - 45)) for p in v04] if rid == "1" else []
        s = {"model": MODELS[rid], "max_replay_difference_cm": max(differences[rid]),
             "nominal_rmse_cm": float(np.sqrt(np.mean(np.square(errors[rid])))),
             "nominal_max_cm": max(errors[rid]), "heading_max_deg": max(angles[rid]),
             "marker_size_max_error_percent": max(sizes[rid]),
             "marker_size_failed_frames": sum(x > 5 for x in sizes[rid]),
             "v04_measured_max_cm": max(measured) if measured else None}
        report["summary"][rid] = s
        print("ROBOT:", rid, json.dumps(s, allow_nan=False))
    report["replay_pass"] = all(max(v) <= 1e-4 for v in differences.values())
    report["historical_alert_frames"] = sum(r["historical_baseline_alert"] for r in report["frames"])
    report["experimental_geometry_failed_frames"] = sum(not r["experimental_geometry_pass"] for r in report["frames"])
    output = root / NEW / ("offline_replay_v422_" + datetime.now().strftime("%Y%m%d_%H%M%S_%f") + ".json")
    with output.open("x", encoding="utf-8") as f:
        json.dump(report, f, indent=2, allow_nan=False)
        f.write("\n")
    print("REPLAY PASS:", report["replay_pass"])
    print("HISTORICAL ALERT FRAMES:", report["historical_alert_frames"])
    print("EXPERIMENTAL GEOMETRY FAILED FRAMES:", report["experimental_geometry_failed_frames"])
    print("REPORT:", output)
    print("SHA256:", sha256(output))
    print("PHYSICAL COMMANDS SENT: 0")
    print("NAVIGATION AUTHORIZED: False")
    require(report["replay_pass"], "POSITION_REPLAY_MISMATCH")


if __name__ == "__main__":
    main()

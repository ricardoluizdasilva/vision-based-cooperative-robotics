"""Static optical-model comparison without motor access."""

import json
import statistics
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

from scripts import localizacao_operacional_v42105 as producer

ROOT = Path(__file__).resolve().parents[1]

CALIBRATIONS = {
    "A_RADIAL": "results/A_radial_k1.json",
    "D_STANDARD": "results/D_standard.json",
    "A_EXPANDED": "results_expanded/A_radial_k1.json",
    "D_EXPANDED": "results_expanded/D_standard.json",
}

MODELS = {"RAW": None}

for name, filename in CALIBRATIONS.items():

    path = (
        ROOT / "calibration/intrinsics" / filename
    )

    calibration = json.loads(path.read_text())

    K = np.asarray(
        calibration["camera_matrix"],
        dtype=np.float64,
    )

    D = np.asarray(
        calibration["distortion_coefficients"],
        dtype=np.float64,
    )

    if K.shape != (3, 3):
        raise RuntimeError(
            f"INVALID_CAMERA_MATRIX: {name}"
        )

    if not np.isfinite(K).all():
        raise RuntimeError(
            f"NONFINITE_CAMERA_MATRIX: {name}"
        )

    if not np.isfinite(D).all():
        raise RuntimeError(
            f"NONFINITE_DISTORTION: {name}"
        )

    MODELS[name] = (K, D)

    print("\nMODEL:", name)
    print("SOURCE:", path)
    print("CAMERA MATRIX:", K.tolist())
    print("DISTORTION:", D.tolist())

    metadata = {
        key: value
        for key, value in calibration.items()
        if any(
            term in key.lower()
            for term in (
                "resolution",
                "image_size",
                "width",
                "height",
            )
        )
    }

    print("RESOLUTION METADATA:", metadata)

# Preserve operational data isolation.
producer.OUTPUT = (
    ROOT / "runtime/optical_comparison_v42105.json"
)

# Use the measured average marker height.
producer.HEIGHTS = {0: 5.0, 1: 19.45}

original_estimate = producer.estimate

samples = []

SAMPLE_COUNT = 20


def compare_estimate(markers):

    raw_robots, raw_refs, raw_H = (
        original_estimate(markers)
    )

    comparison = {}

    for name, calibration in MODELS.items():

        try:

            if calibration is None:

                robots = raw_robots
                references = raw_refs

            else:

                K, D = calibration

                corrected = {
                    rid: cv2.undistortPoints(
                        points.reshape(-1, 1, 2),
                        K,
                        D,
                        P=K,
                    ).reshape(4, 2)
                    for rid, points in markers.items()
                }

                robots, references, _ = (
                    original_estimate(corrected)
                )

            comparison[name] = {
                "robots": robots,
                "references": references,
                "valid": True,
            }

        except (RuntimeError, ValueError, cv2.error) as error:

            comparison[name] = {
                "valid": False,
                "reason": str(error),
            }

    if len(samples) < SAMPLE_COUNT:

        samples.append(comparison)

        print(
            "COMPARISON SAMPLE:",
            len(samples),
            "/",
            SAMPLE_COUNT,
        )

    if len(samples) >= SAMPLE_COUNT:
        producer.running = False

    return raw_robots, raw_refs, raw_H


def summarize():

    results = {}

    for name in MODELS:

        observations = [
            sample[name]
            for sample in samples
            if sample[name]["valid"]
        ]

        if not observations:

            results[name] = {
                "valid_samples": 0,
                "result": "FAIL",
            }

            continue

        robots = {}

        for rid in ("0", "1"):

            poses = [
                observation["robots"][rid]
                for observation in observations
            ]

            errors = [
                pose[
                    "marker_size_max_error_percent"
                ]
                for pose in poses
            ]

            headings = [
                (
                    pose["robot_heading_deg"]
                    + (180 if rid == "1" else 0)
                ) % 360
                for pose in poses
            ]

            angles = np.radians(headings)

            heading = float(
                np.degrees(
                    np.arctan2(
                        np.sin(angles).mean(),
                        np.cos(angles).mean(),
                    )
                ) % 360
            )

            robots[rid] = {
                "x_cm": statistics.mean(
                    p["x_cm"] for p in poses
                ),
                "y_cm": statistics.mean(
                    p["y_cm"] for p in poses
                ),
                "candidate_heading_deg": heading,
                "mean_marker_sides_cm": [
                    statistics.mean(
                        p["marker_sides_cm"][i]
                        for p in poses
                    )
                    for i in range(4)
                ],
                "marker_error_mean_percent":
                    statistics.mean(errors),
                "marker_error_max_percent":
                    max(errors),
                "dimension_pass":
                    max(errors) <= 5,
            }

        results[name] = {
            "valid_samples": len(observations),
            "robots": robots,
            "reference_error_max_percent": max(
                ref["size_max_error_percent"]
                for obs in observations
                for ref in obs["references"].values()
            ),
            "all_dimensions_pass": (
                len(observations) == SAMPLE_COUNT
                and all(
                    robot["dimension_pass"]
                    for robot in robots.values()
                )
            ),
        }

    return results


def main():

    producer.estimate = compare_estimate

    producer.main()

    if len(samples) != SAMPLE_COUNT:
        raise RuntimeError(
            "INCOMPLETE_STATIC_COMPARISON"
        )

    results = summarize()

    report = {
        "version": "V421.0.5-experimental",
        "experiment": "SIMULTANEOUS_OPTICAL_COMPARISON",
        "sample_count": len(samples),
        "keyestudio_marker_height_cm": 19.45,
        "keyestudio_candidate_heading_correction_deg": 180,
        "optical_resolution_compatibility_validated": False,
        "independent_position_validated": False,
        "results": results,
        "samples": samples,
        "navigation_authorized": False,
        "physical_move_attempts": 0,
    }

    folder = (
        ROOT
        / "evidencias/validacao/aproximacao_v42105"
    )

    folder.mkdir(parents=True, exist_ok=True)

    stamp = datetime.now().strftime(
        "%Y%m%d_%H%M%S_%f"
    )

    output = (
        folder / f"OPTICAL_COMPARISON_{stamp}.json"
    )

    output.write_text(
        json.dumps(
            report,
            indent=2,
            allow_nan=False,
        ) + "\n"
    )

    print("\n========== OPTICAL COMPARISON ==========")

    print(json.dumps(results, indent=2))

    print("\nREPORT:", output)
    print("NAVIGATION AUTHORIZED: False")
    print("PHYSICAL MOVE ATTEMPTS: 0")
    print("STEP 351.20.2: COMPLETE")


if __name__ == "__main__":
    main()

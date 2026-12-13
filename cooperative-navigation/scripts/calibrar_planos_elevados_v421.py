"""Experimental independent elevated-plane homographies.

Offline calibration and validation only.
"""

import json
import math
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]

FOLDER = (
    ROOT / "evidencias/localizacao"
    / "EXP60B_elevated_planes"
)

CALIBRATION = (
    ROOT / "calibration/extrinsics_16points"
)

POINTS = {
    "P1": [25.0, 30.0],
    "P2": [75.0, 30.0],
    "P3": [75.0, 100.0],
    "P4": [25.0, 100.0],
    "P5": [50.0, 65.0],
}

LABELS = ["P1", "P2", "P3", "P4"]

MODELS = [
    "RAW",
    "A_radial_k1",
    "D_standard",
]

FILES = [
    "V421_EXP60B_PLANE_A01_20261209_010649_849657.json",
    "V421_EXP60B_PLANE_A02_20261209_010742_206979.json",
    "V421_EXP60B_PLANE_A03_20261209_010823_376695.json",
    "V421_EXP60B_PLANE_A04_20261209_010901_222349.json",
    "V421_EXP60B_PLANE_A05_20261209_010934_081366.json",
    "V421_EXP60B_PLANE_A06_20261209_011104_131271.json",
]


def load(path):
    return json.loads(path.read_text())


kinematics = load(
    ROOT / "config/robots/kinematics_v421.json"
)

calibrations = {
    model: load(
        CALIBRATION / f"extrinsics_{model}.json"
    )
    for model in MODELS
    if model != "RAW"
}


def correct(points, model):

    points = np.asarray(
        points, dtype=float
    ).reshape(-1, 1, 2)

    if model == "RAW":
        return points.reshape(-1, 2)

    cal = calibrations[model]

    K = np.asarray(
        cal["camera_matrix"], dtype=float
    )

    D = np.asarray(
        cal["distortion_coefficients"],
        dtype=float,
    )

    return cv2.undistortPoints(
        points, K, D, P=K
    ).reshape(-1, 2)


def center(corners):

    p = np.column_stack([
        corners, np.ones(4)
    ])

    c = np.cross(
        np.cross(p[0], p[2]),
        np.cross(p[1], p[3]),
    )

    if abs(c[2]) < 1e-12:
        raise RuntimeError("INVALID_CENTER")

    return c[:2] / c[2]


def transform(points, H):

    return cv2.perspectiveTransform(
        np.asarray(points, dtype=float)
        .reshape(-1, 1, 2),
        H,
    ).reshape(-1, 2)


def angular_error(angle, expected):

    return abs(
        (angle - expected + 180) % 360 - 180
    )


def main():

    samples = {"0": {}, "1": {}}

    references = []

    for number, filename in enumerate(
        FILES, start=1
    ):

        path = FOLDER / filename
        report = load(path)

        assert report["result"] == "PASS"
        assert report["acquisition"] == number
        assert report["navigation_authorized"] is False
        assert report["physical_commands_sent"] == 0

        assert report["fixed_references"] == [
            10, 11, 12, 13
        ]

        assert report["image_resolution"] == [
            4056, 3040
        ]

        fixed = np.asarray([
            report["markers"][str(rid)]["corners_px"]
            for rid in (10, 11, 12, 13)
        ], dtype=float)

        assert fixed.shape == (4, 4, 2)
        assert np.isfinite(fixed).all()

        references.append(fixed)

        for rid, sample in report["samples"].items():

            label = sample["reference_point"]

            assert label not in samples[rid]

            assert sample["expected_xy_cm"] == (
                POINTS[label]
            )

            expected_role = (
                "VALIDATION"
                if label == "P5"
                else "CALIBRATION"
            )

            assert sample["role"] == expected_role

            samples[rid][label] = sample

    for robot_samples in samples.values():
        assert set(robot_samples) == set(POINTS)

    references = np.asarray(references)

    reference_median = np.median(
        references, axis=0
    )

    drift = np.linalg.norm(
        references - reference_median,
        axis=-1,
    )

    reference_metrics = {
        "rms_px": float(
            np.sqrt(np.mean(drift**2))
        ),
        "max_px": float(drift.max()),
    }

    print("========== REFERENCE STABILITY ==========")

    print(
        json.dumps(
            reference_metrics, indent=2
        )
    )

    results = {}

    for rid in ("0", "1"):

        robot = kinematics["robots"][rid]

        results[rid] = {}

        print("\n" + "=" * 65)
        print("ROBOT:", robot["name"])
        print("HEIGHT:", robot["marker_height_cm"])
        print("=" * 65)

        for model in MODELS:

            image_points = np.asarray([
                center(correct(
                    samples[rid][label]["corners_px"],
                    model,
                ))
                for label in LABELS
            ])

            world_points = np.asarray([
                POINTS[label]
                for label in LABELS
            ], dtype=float)

            H, _ = cv2.findHomography(
                image_points,
                world_points,
                method=0,
            )

            assert H is not None
            assert np.isfinite(H).all()
            assert np.linalg.matrix_rank(H) == 3

            checks = {}

            for label, expected in POINTS.items():

                sample = samples[rid][label]

                image_corners = correct(
                    sample["corners_px"],
                    model,
                )

                position = transform(
                    [center(image_corners)],
                    H,
                )[0]

                corners = transform(
                    image_corners, H
                )

                sides = np.linalg.norm(
                    corners - np.roll(
                        corners, -1, axis=0
                    ),
                    axis=1,
                )

                edge = corners[1] - corners[0]

                heading = (
                    math.degrees(math.atan2(
                        edge[1], edge[0]
                    ))
                    + robot["heading_offset_deg"]
                ) % 360

                size = float(sides.mean())

                expected_size = (
                    robot["marker_size_cm"]
                )

                checks[label] = {
                    "role": sample["role"],
                    "expected_cm": expected,
                    "estimated_cm": position.tolist(),
                    "position_error_cm": math.dist(
                        position, expected
                    ),
                    "heading_deg": heading,
                    "heading_error_deg": angular_error(
                        heading, 90.0
                    ),
                    "marker_sides_cm": sides.tolist(),
                    "mean_marker_size_cm": size,
                    "marker_size_error_percent": (
                        100 * (
                            size / expected_size - 1
                        )
                    ),
                }

            validation = checks["P5"]

            fit_errors = [
                checks[label]["position_error_cm"]
                for label in LABELS
            ]

            result = {
                "homography_image_to_plane": (
                    H.tolist()
                ),
                "optical_model": model,
                "marker_height_cm": (
                    robot["marker_height_cm"]
                ),
                "fit_rmse_cm": float(
                    np.sqrt(
                        np.mean(np.square(fit_errors))
                    )
                ),
                "validation_error_cm": (
                    validation["position_error_cm"]
                ),
                "validation_heading_error_deg": (
                    validation["heading_error_deg"]
                ),
                "central_position_pass": (
                    validation["position_error_cm"]
                    <= 1.0
                ),
                "central_heading_pass": (
                    validation["heading_error_deg"]
                    <= 5.0
                ),
                "checks": checks,
            }

            results[rid][model] = result

            print("\nMODEL:", model)

            for label, metrics in checks.items():

                print(
                    label,
                    "ROLE:", metrics["role"],
                    "ERROR CM:",
                    round(
                        metrics["position_error_cm"], 4
                    ),
                    "HEADING:",
                    round(metrics["heading_deg"], 3),
                    "SIZE CM:",
                    round(
                        metrics["mean_marker_size_cm"],
                        4,
                    ),
                    "SIZE ERROR %:",
                    round(
                        metrics[
                            "marker_size_error_percent"
                        ],
                        3,
                    ),
                )

            print(
                "P5 RESULT:",
                json.dumps(validation, indent=2),
            )

            print(
                "CENTRAL POSITION PASS:",
                result["central_position_pass"],
            )

            print(
                "CENTRAL HEADING PASS:",
                result["central_heading_pass"],
            )

    print("\n========== MODEL COMPARISON ==========")

    ranking = {}

    for model in MODELS:

        errors = [
            results[rid][model][
                "validation_error_cm"
            ]
            for rid in ("0", "1")
        ]

        ranking[model] = {
            "central_rmse_cm": float(
                np.sqrt(np.mean(np.square(errors)))
            ),
            "central_max_error_cm": max(errors),
        }

    for model in sorted(
        ranking,
        key=lambda name: ranking[name][
            "central_rmse_cm"
        ],
    ):

        print(model, ranking[model])

    report = {
        "version": "V421.0-experimental",
        "experiment": "EXP60B_ELEVATED_HOMOGRAPHIES",
        "opencv_version": cv2.__version__,
        "source_files": FILES,
        "reference_stability": reference_metrics,
        "reference_median_corners_px": (
            reference_median.tolist()
        ),
        "calibration_points": LABELS,
        "validation_points": ["P5"],
        "physical_placement_operator_confirmed": True,
        "height_compensation_required": False,
        "results": results,
        "ranking": ranking,
        "physical_validation_completed": False,
        "physical_commands_sent": 0,
        "navigation_authorized": False,
    }

    stamp = datetime.now().strftime(
        "%Y%m%d_%H%M%S_%f"
    )

    output = (
        ROOT / "evidencias/seguranca/metricas"
        / f"V421_EXP60B_ELEVATED_HOMOGRAPHIES_{stamp}.json"
    )

    with output.open("x") as stream:

        json.dump(
            report,
            stream,
            indent=2,
            allow_nan=False,
        )

        stream.write("\n")

    print("\nREPORT:", output)
    print("PHYSICAL COMMANDS SENT: 0")
    print("NAVIGATION AUTHORIZED: FALSE")


if __name__ == "__main__":
    main()

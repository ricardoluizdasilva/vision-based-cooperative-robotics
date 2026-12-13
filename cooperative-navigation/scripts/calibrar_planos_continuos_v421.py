"""EXP60E direct elevated-plane calibration.

Continuous camera session.
Independent holdout validation.
No physical actuator access.
"""

import json
import math
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
from picamera2 import Picamera2


ROOT = Path(__file__).resolve().parents[1]

FIXED_IDS = [10, 11, 12, 13]

POINTS = {
    "P1": (25, 30),
    "P2": (75, 30),
    "P3": (75, 100),
    "P4": (25, 100),
    "Q1": (35, 45),
    "Q3": (65, 85),
}

ACQUISITIONS = [
    ("A01", "P1", "P2", 90, "CALIBRATION"),
    ("A02", "P2", "P3", 90, "CALIBRATION"),
    ("A03", "P3", "P4", 90, "CALIBRATION"),
    ("A04", "P4", "P1", 90, "CALIBRATION"),
    ("V01", "Q1", "Q3", 0, "VALIDATION"),
    ("V02", "Q3", "Q1", 180, "VALIDATION"),
]

RMS_LIMIT_PX = 3.0
MAX_LIMIT_PX = 6.0

# Experimental applicability limit for small drift.
# Not a certified geometric safety bound.
MAX_RAW_DRIFT_PX = 10.0

POSITION_RMSE_LIMIT_CM = 1.0
POSITION_MAX_LIMIT_CM = 2.0
HEADING_MAX_LIMIT_DEG = 5.0
SIZE_ERROR_LIMIT_PERCENT = 5.0


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def center(corners):

    p = np.column_stack([
        corners, np.ones(4)
    ])

    result = np.cross(
        np.cross(p[0], p[2]),
        np.cross(p[1], p[3]),
    )

    require(
        abs(result[2]) > 1e-12,
        "INVALID_MARKER_CENTER",
    )

    return result[:2] / result[2]


def transform(points, matrix):

    result = cv2.perspectiveTransform(
        np.asarray(
            points, dtype=np.float64
        ).reshape(-1, 1, 2),
        matrix,
    ).reshape(-1, 2)

    require(
        np.isfinite(result).all(),
        "INVALID_TRANSFORMED_POINTS",
    )

    return result


def similarity(src, dst):

    x, y = src[:, 0], src[:, 1]

    zeros = np.zeros(len(src))
    ones = np.ones(len(src))

    A = np.vstack([
        np.column_stack([
            x, -y, ones, zeros,
        ]),
        np.column_stack([
            y, x, zeros, ones,
        ]),
    ])

    target = np.r_[dst[:, 0], dst[:, 1]]

    params, _, rank, _ = np.linalg.lstsq(
        A, target, rcond=None
    )

    require(rank == 4, "INVALID_SIMILARITY")

    a, b, tx, ty = params

    matrix = np.array([
        [a, -b, tx],
        [b, a, ty],
        [0, 0, 1],
    ])

    require(
        np.isfinite(matrix).all()
        and np.linalg.matrix_rank(matrix) == 3,
        "INVALID_SIMILARITY_MATRIX",
    )

    return matrix


def align(current, reference):

    raw_errors = np.linalg.norm(
        current - reference,
        axis=1,
    )

    raw_max = float(raw_errors.max())

    require(
        raw_max <= MAX_RAW_DRIFT_PX,
        f"RAW_DRIFT_LIMIT_EXCEEDED: {raw_max:.3f}px",
    )

    holdout = []

    for i in range(4):

        mask = np.ones(16, dtype=bool)

        mask[i*4:i*4+4] = False

        S = similarity(
            current[mask],
            reference[mask],
        )

        errors = np.linalg.norm(
            transform(current[~mask], S)
            - reference[~mask],
            axis=1,
        )

        holdout.extend(errors.tolist())

    rms = float(
        np.sqrt(np.mean(np.square(holdout)))
    )

    maximum = float(max(holdout))

    require(
        rms <= RMS_LIMIT_PX
        and maximum <= MAX_LIMIT_PX,
        "REFERENCE_ALIGNMENT_FAILED",
    )

    return similarity(
        current, reference
    ), {
        "raw_max_drift_px": raw_max,
        "holdout_rms_px": rms,
        "holdout_max_px": maximum,
    }


def main():

    kinematics = json.loads(
        (
            ROOT / "config/robots/kinematics_v421.json"
        ).read_text()
    )

    stamp = datetime.now().strftime(
        "%Y%m%d_%H%M%S_%f"
    )

    folder = (
        ROOT / "evidencias/localizacao"
        / f"EXP60E_continuous_{stamp}"
    )

    folder.mkdir(
        parents=True, exist_ok=False
    )

    dictionary = (
        cv2.aruco.getPredefinedDictionary(
            cv2.aruco.DICT_4X4_50
        )
    )

    parameters = (
        cv2.aruco.DetectorParameters()
    )

    parameters.cornerRefinementMethod = (
        cv2.aruco.CORNER_REFINE_SUBPIX
    )

    detector = cv2.aruco.ArucoDetector(
        dictionary, parameters
    )

    camera = Picamera2()

    config = camera.create_video_configuration(
        main={
            "size": (4056, 3040),
            "format": "RGB888",
        },
        controls={"FrameRate": 10.0},
        buffer_count=3,
        queue=False,
    )

    reference = None

    samples = {"0": [], "1": []}

    records = []

    report = {
        "version": "V421.0-experimental",
        "experiment": "EXP60E_CONTINUOUS_PLANES",
        "optical_model": "RAW",
        "alignment_model": "SIMILARITY",
        "physical_commands_sent": 0,
        "navigation_authorized": False,
        "geometry_validated": False,
        "result": "FAIL",
    }

    started = False

    try:

        camera.configure(config)
        camera.start()
        started = True

        time.sleep(2)

        for label, point_t, point_k, heading, role in (
            ACQUISITIONS
        ):

            print("\n" + "=" * 65)
            print("ACQUISITION:", label)
            print("ROLE:", role)
            print("THYMIO:", point_t, POINTS[point_t])
            print("KEYESTUDIO:", point_k, POINTS[point_k])
            print("HEADING:", heading)
            print("=" * 65)

            require(
                input("Type READY: ").strip() == "READY",
                "OPERATOR_CANCELLED",
            )

            time.sleep(0.5)

            frames = {"0": [], "1": []}
            alignment_metrics = []

            for n in range(3):

                request = camera.capture_request()

                try:
                    frame = request.make_array("main")
                    metadata = request.get_metadata()
                finally:
                    request.release()

                gray = cv2.cvtColor(
                    frame, cv2.COLOR_BGR2GRAY
                )

                corners, ids, _ = (
                    detector.detectMarkers(gray)
                )

                require(ids is not None, "NO_MARKERS")

                identifiers = ids.flatten().tolist()

                require(
                    len(identifiers)
                    == len(set(identifiers)),
                    "DUPLICATE_MARKERS",
                )

                require(
                    set(identifiers)
                    == {0, 1, 10, 11, 12, 13},
                    "MISSING_OR_UNEXPECTED_MARKERS",
                )

                markers = {
                    rid: np.asarray(
                        points, dtype=np.float64
                    ).reshape(4, 2)
                    for rid, points in zip(
                        identifiers, corners
                    )
                }

                current = np.asarray([
                    markers[rid]
                    for rid in FIXED_IDS
                ]).reshape(16, 2)

                if reference is None:
                    reference = current.copy()

                S, metrics = align(
                    current, reference
                )

                alignment_metrics.append(metrics)

                for rid in ("0", "1"):

                    frames[rid].append(
                        transform(markers[int(rid)], S)
                    )

                image_path = (
                    folder / f"{label}_{n+1}.jpg"
                )

                require(
                    cv2.imwrite(
                        str(image_path), frame
                    ),
                    "IMAGE_WRITE_FAILED",
                )

                records.append({
                    "acquisition": label,
                    "frame": n + 1,
                    "image": str(image_path),
                    "sensor_timestamp_ns": int(
                        metadata.get(
                            "SensorTimestamp", 0
                        )
                    ),
                    "alignment": metrics,
                    "marker_corners_px": {
                        str(rid): points.tolist()
                        for rid, points in markers.items()
                    },
                })

                print(
                    "FRAME:", n + 1,
                    "ALIGNMENT:", metrics,
                )

            for rid, point in (
                ("0", point_t),
                ("1", point_k),
            ):

                median = np.median(
                    np.asarray(frames[rid]),
                    axis=0,
                )

                samples[rid].append({
                    "acquisition": label,
                    "point": point,
                    "role": role,
                    "expected_xy_cm": POINTS[point],
                    "expected_heading_deg": heading,
                    "corners_px": median.tolist(),
                    "center_px": center(median).tolist(),
                })

            print(label, "ACQUISITION: PASS")

        results = {}

        for rid in ("0", "1"):

            robot = kinematics["robots"][rid]

            calibration = [
                s for s in samples[rid]
                if s["role"] == "CALIBRATION"
            ]

            validation = [
                s for s in samples[rid]
                if s["role"] == "VALIDATION"
            ]

            require(
                len(calibration) == 4
                and len(validation) == 2,
                "INVALID_SAMPLE_COUNT",
            )

            src = np.asarray([
                s["center_px"]
                for s in calibration
            ])

            dst = np.asarray([
                s["expected_xy_cm"]
                for s in calibration
            ], dtype=float)

            H, _ = cv2.findHomography(
                src, dst, method=0
            )

            require(
                H is not None
                and np.isfinite(H).all()
                and np.linalg.matrix_rank(H) == 3,
                "INVALID_HOMOGRAPHY",
            )

            checks = []

            for sample in validation:

                corners_cm = transform(
                    sample["corners_px"], H
                )

                position = center(corners_cm)

                direction = (
                    corners_cm[1] - corners_cm[0]
                )

                heading = (
                    math.degrees(
                        math.atan2(
                            direction[1],
                            direction[0],
                        )
                    )
                    + robot["heading_offset_deg"]
                ) % 360

                heading_error = abs(
                    (
                        heading
                        - sample["expected_heading_deg"]
                        + 180
                    ) % 360 - 180
                )

                sides = np.linalg.norm(
                    corners_cm
                    - np.roll(
                        corners_cm, -1, axis=0
                    ),
                    axis=1,
                )

                size_errors = 100 * (
                    sides / robot["marker_size_cm"] - 1
                )

                checks.append({
                    "point": sample["point"],
                    "expected_xy_cm":
                        sample["expected_xy_cm"],
                    "estimated_xy_cm":
                        position.tolist(),
                    "position_error_cm": math.dist(
                        position,
                        sample["expected_xy_cm"],
                    ),
                    "estimated_heading_deg": heading,
                    "heading_error_deg": heading_error,
                    "marker_sides_cm": sides.tolist(),
                    "maximum_size_error_percent": float(
                        np.max(np.abs(size_errors))
                    ),
                })

            position_errors = [
                s["position_error_cm"]
                for s in checks
            ]

            metrics = {
                "position_rmse_cm": float(
                    np.sqrt(
                        np.mean(
                            np.square(position_errors)
                        )
                    )
                ),
                "position_max_cm": max(
                    position_errors
                ),
                "heading_max_error_deg": max(
                    s["heading_error_deg"]
                    for s in checks
                ),
                "marker_max_size_error_percent": max(
                    s["maximum_size_error_percent"]
                    for s in checks
                ),
            }

            passed = (
                metrics["position_rmse_cm"]
                <= POSITION_RMSE_LIMIT_CM
                and metrics["position_max_cm"]
                <= POSITION_MAX_LIMIT_CM
                and metrics["heading_max_error_deg"]
                <= HEADING_MAX_LIMIT_DEG
                and metrics[
                    "marker_max_size_error_percent"
                ] <= SIZE_ERROR_LIMIT_PERCENT
            )

            results[rid] = {
                "robot": robot["name"],
                "height_cm":
                    robot["marker_height_cm"],
                "homography_image_to_plane":
                    H.tolist(),
                "metrics": metrics,
                "validation": checks,
                "result": "PASS" if passed else "FAIL",
            }

            print("\nROBOT:", robot["name"])

            print(json.dumps(
                results[rid], indent=2
            ))

        passed = all(
            item["result"] == "PASS"
            for item in results.values()
        )

        report["robots"] = results

        report["result"] = (
            "PASS" if passed else "FAIL"
        )

        report["limited_holdout_pass"] = passed

    except BaseException as error:  # noqa: BLE001

        report["error"] = str(error)

        print("EXPERIMENT FAILED:", repr(error))

    finally:

        if started:
            camera.stop()

        camera.close()

        report["reference_corners_px"] = (
            None if reference is None
            else reference.tolist()
        )

        report["acquisitions"] = records

        report["samples"] = samples

        report["validation_scope"] = (
            "TWO_HOLDOUT_POSITIONS_PER_ROBOT"
        )

        output = (
            ROOT / "evidencias/seguranca/metricas"
            / f"V421_EXP60E_PLANES_{stamp}.json"
        )

        with output.open("x") as stream:

            json.dump(
                report,
                stream,
                indent=2,
                allow_nan=False,
            )

            stream.write("\n")

        print("\n========== FINAL SUMMARY ==========")
        print("REPORT:", output)
        print("PHYSICAL COMMANDS SENT: 0")
        print("NAVIGATION AUTHORIZED: FALSE")
        print("STEP 323.2.2:", report["result"])

    return 0 if report["result"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())

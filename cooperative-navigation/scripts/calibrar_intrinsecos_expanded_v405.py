"""V405.4.4 - IMX500 intrinsic calibration."""

import json
from pathlib import Path
from datetime import datetime, timezone

import cv2
import numpy as np


ROOT = Path(__file__).resolve().parents[1]

WIDTH = 4056
HEIGHT = 3040
IMAGE_SIZE = (WIDTH, HEIGHT)
PATTERN_SIZE = (9, 6)
SQUARE_SIZE_M = 0.02

EVIDENCE = ROOT / "evidencias/calibracao_intrinseca"
RESULTS = ROOT / "calibration/intrinsics/results_expanded"
METRICS = EVIDENCE / "metricas_expanded"

MODELS = {
    "A_radial_k1": (
        cv2.CALIB_ZERO_TANGENT_DIST
        | cv2.CALIB_FIX_K2
        | cv2.CALIB_FIX_K3
    ),
    "B_radial_k1_k2": (
        cv2.CALIB_ZERO_TANGENT_DIST
        | cv2.CALIB_FIX_K3
    ),
    "C_radial_k1_k2_k3": (
        cv2.CALIB_ZERO_TANGENT_DIST
    ),
    "D_standard": 0,
}


def save_json(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)

    path.write_text(
        json.dumps(
            data,
            indent=2,
            ensure_ascii=False,
            allow_nan=False,
        ),
        encoding="utf-8",
    )


def object_template():

    cols, rows = PATTERN_SIZE

    points = np.zeros(
        (cols * rows, 3),
        dtype=np.float32,
    )

    points[:, :2] = (
        np.mgrid[0:cols, 0:rows]
        .T.reshape(-1, 2)
    )

    return points * SQUARE_SIZE_M


def detect_corners(gray, method):

    if method == "SB":

        found, corners = cv2.findChessboardCornersSB(
            gray,
            PATTERN_SIZE,
            flags=cv2.CALIB_CB_NORMALIZE_IMAGE,
        )

    else:

        found, corners = cv2.findChessboardCorners(
            gray,
            PATTERN_SIZE,
            flags=(
                cv2.CALIB_CB_ADAPTIVE_THRESH
                | cv2.CALIB_CB_NORMALIZE_IMAGE
            ),
        )

        if found:

            corners = cv2.cornerSubPix(
                gray,
                corners,
                (11, 11),
                (-1, -1),
                (
                    cv2.TERM_CRITERIA_EPS
                    | cv2.TERM_CRITERIA_MAX_ITER,
                    50,
                    0.001,
                ),
            )

    if not found or len(corners) != 54:
        raise RuntimeError(
            "Chessboard detection failed"
        )

    return corners.astype(np.float32)


def load_dataset(group, entries):

    object_points = []
    image_points = []
    names = []
    coverage = []

    for entry in entries:

        path = ROOT / entry["image"]

        print(
            f"[{group}] Loading {path.name}",
            flush=True,
        )

        gray = cv2.imread(
            str(path),
            cv2.IMREAD_GRAYSCALE,
        )

        if gray is None:
            raise RuntimeError(
                f"Cannot read image: {path}"
            )

        if gray.shape != (HEIGHT, WIDTH):
            raise RuntimeError(
                f"Invalid resolution: {path}"
            )

        corners = detect_corners(
            gray,
            entry["method"],
        )

        points = corners.reshape(-1, 2)

        hull = cv2.convexHull(points)
        area = cv2.contourArea(hull)

        coverage.append({
            "image": path.name,
            "center_px": (
                points.mean(axis=0).tolist()
            ),
            "min_px": (
                points.min(axis=0).tolist()
            ),
            "max_px": (
                points.max(axis=0).tolist()
            ),
            "pattern_area_percent": float(
                100 * area / (WIDTH * HEIGHT)
            ),
        })

        object_points.append(object_template())
        image_points.append(corners)
        names.append(path.name)

    return (
        object_points,
        image_points,
        names,
        coverage,
    )


def evaluate(obj, img, rvec, tvec, K, D):

    projected, _ = cv2.projectPoints(
        obj,
        rvec,
        tvec,
        K,
        D,
    )

    residuals = (
        img.reshape(-1, 2)
        - projected.reshape(-1, 2)
    ).astype(np.float64)

    distances = np.linalg.norm(
        residuals,
        axis=1,
    )

    return distances


def aggregate(errors):

    combined = np.concatenate(
        list(errors.values())
    )

    return {
        "global_rms_px": float(
            np.sqrt(np.mean(combined ** 2))
        ),
        "mean_point_error_px": float(
            combined.mean()
        ),
        "max_point_error_px": float(
            combined.max()
        ),
        "total_points": len(combined),
        "per_image": {
            name: {
                "rms_px": float(
                    np.sqrt(np.mean(values ** 2))
                ),
                "max_px": float(values.max()),
            }
            for name, values in errors.items()
        },
    }


def calibrate(name, flags, train, valid):

    train_obj, train_img, train_names, _ = train
    val_obj, val_img, val_names, _ = valid

    print("\n" + "=" * 60)
    print("CALIBRATING:", name)
    print("=" * 60, flush=True)

    rms, K, D, rotations, translations = (
        cv2.calibrateCamera(
            train_obj,
            train_img,
            IMAGE_SIZE,
            None,
            None,
            flags=flags,
            criteria=(
                cv2.TERM_CRITERIA_EPS
                | cv2.TERM_CRITERIA_MAX_ITER,
                100,
                1e-9,
            ),
        )
    )

    train_errors = {}

    for i, image_name in enumerate(train_names):

        train_errors[image_name] = evaluate(
            train_obj[i],
            train_img[i],
            rotations[i],
            translations[i],
            K,
            D,
        )

    val_errors = {}

    for i, image_name in enumerate(val_names):

        success, rvec, tvec = cv2.solvePnP(
            val_obj[i],
            val_img[i],
            K,
            D,
            flags=cv2.SOLVEPNP_ITERATIVE,
        )

        if not success:
            raise RuntimeError(
                f"Invalid pose: {image_name}"
            )

        R, _ = cv2.Rodrigues(rvec)

        camera_points = (
            R @ val_obj[i].T
            + tvec.reshape(3, 1)
        )

        if np.any(camera_points[2] <= 0):
            raise RuntimeError(
                f"Invalid depth: {image_name}"
            )

        val_errors[image_name] = evaluate(
            val_obj[i],
            val_img[i],
            rvec,
            tvec,
            K,
            D,
        )

    train_metrics = aggregate(train_errors)
    val_metrics = aggregate(val_errors)

    parameter_check = bool(
        np.all(np.isfinite(K))
        and np.all(np.isfinite(D))
        and K[0, 0] > 0
        and K[1, 1] > 0
        and 0 <= K[0, 2] < WIDTH
        and 0 <= K[1, 2] < HEIGHT
    )

    result = {
        "version": "V405.4.4",
        "camera": "IMX500",
        "model": name,
        "status": "EXPERIMENTAL_CANDIDATE",
        "image_width": WIDTH,
        "image_height": HEIGHT,
        "pattern_size": list(PATTERN_SIZE),
        "square_size_m": SQUARE_SIZE_M,
        "calibration_flags": int(flags),
        "camera_matrix": K.tolist(),
        "distortion_coefficients": (
            D.reshape(-1).tolist()
        ),
        "rms_reprojection_error_px": float(rms),
        "training": train_metrics,
        "validation": val_metrics,
        "basic_parameter_check": parameter_check,
        "physical_validation_completed": False,
        "navigation_authorized": False,
    }

    save_json(
        RESULTS / f"{name}.json",
        result,
    )

    print("Camera matrix:")
    print(K)

    print("\nDistortion:")
    print(D.reshape(-1))

    print(
        "\nTraining RMS:",
        train_metrics["global_rms_px"],
    )

    print(
        "Validation RMS:",
        val_metrics["global_rms_px"],
    )

    print(
        "Basic parameter check:",
        parameter_check,
        flush=True,
    )

    return result


def main():

    print("=" * 60)
    print("V405.4.4 - CAMERA INTRINSIC CALIBRATION")
    print("=" * 60)

    print("OpenCV:", cv2.__version__)
    print("Resolution:", IMAGE_SIZE)

    report = json.loads(
        (EVIDENCE / "capture_summary_expanded.json")
        .read_text(encoding="utf-8")
    )

    groups = {
        "training": [],
        "validation": [],
    }

    for item in report["captures"]:

        if item["result"] == "PASS":
            groups[item["group"]].append(item)

    assert len(groups["training"]) == 26
    assert len(groups["validation"]) == 4

    for group, entries in groups.items():

        positions = [
            item["position"]
            for item in entries
        ]

        if len(set(positions)) != len(positions):
            raise RuntimeError(
                f"Duplicated positions: {group}"
            )

        entries.sort(
            key=lambda item: item["position"]
        )

    paths = [
        item["image"]
        for entries in groups.values()
        for item in entries
    ]

    if len(set(paths)) != 30:
        raise RuntimeError("Duplicated images")

    print("\nTraining images: 26")
    print("Validation images: 4")

    train = load_dataset(
        "training",
        groups["training"],
    )

    valid = load_dataset(
        "validation",
        groups["validation"],
    )

    save_json(
        METRICS / "V405_chessboard_coverage.json",
        {
            "training": train[3],
            "validation": valid[3],
        },
    )

    models = {}

    for name, flags in MODELS.items():

        models[name] = calibrate(
            name,
            flags,
            train,
            valid,
        )

    ranking = sorted(
        models,
        key=lambda name: (
            models[name]["validation"]
            ["global_rms_px"]
        ),
    )

    summary = {
        "version": "V405.4.4",
        "timestamp_utc": datetime.now(
            timezone.utc
        ).isoformat(),
        "opencv_version": cv2.__version__,
        "image_size": list(IMAGE_SIZE),
        "training_images": 26,
        "validation_images": 4,
        "models": {},
        "ranking_by_validation_rms": ranking,
        "lowest_validation_rms_model": ranking[0],
        "selected_model": None,
        "status": "MODEL_REVIEW_REQUIRED",
    }

    for name, result in models.items():

        K = result["camera_matrix"]

        summary["models"][name] = {
            "training_rms_px": (
                result["training"]["global_rms_px"]
            ),
            "validation_rms_px": (
                result["validation"]["global_rms_px"]
            ),
            "validation_max_point_error_px": (
                result["validation"]["max_point_error_px"]
            ),
            "fx": K[0][0],
            "fy": K[1][1],
            "cx": K[0][2],
            "cy": K[1][2],
            "fx_fy_ratio": K[0][0] / K[1][1],
            "distortion_coefficients": (
                result["distortion_coefficients"]
            ),
            "basic_parameter_check": (
                result["basic_parameter_check"]
            ),
        }

    output = (
        METRICS / "V405_intrinsics_comparison.json"
    )

    save_json(output, summary)

    print("\n" + "=" * 60)
    print("FINAL MODEL COMPARISON")
    print("=" * 60)

    print(
        f"{'MODEL':<24}"
        f"{'TRAIN RMS':>12}"
        f"{'VALID RMS':>12}"
    )

    for name in ranking:

        item = summary["models"][name]

        print(
            f"{name:<24}"
            f"{item['training_rms_px']:>12.6f}"
            f"{item['validation_rms_px']:>12.6f}"
        )

    print("\nBest validation RMS:", ranking[0])
    print("Model selection: PENDING REVIEW")
    print("Report:", output)
    print("\nRESULT: PASS")


if __name__ == "__main__":
    main()

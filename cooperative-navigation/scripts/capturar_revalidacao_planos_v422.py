"""V422 static elevated-plane acquisition. No motor control."""

import argparse
import hashlib
import json
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
from picamera2 import Picamera2

ROOT = Path(__file__).resolve().parents[1]

BASE = (
    ROOT / "evidencias/calibracao/v422"
    / "20261210_213944_110353"
)

GEOMETRY = ROOT / "config/geometry_v422_100x130.json"
MARKERS = ROOT / "config/robots/marker_geometry_v42105.json"

OUTPUT = ROOT / "evidencias/calibracao/v422/elevated_planes_revalidation"

SIZE = (4056, 3040)
EXPECTED_CROP = "(8, 16, 4056, 3040)"
FIXED_IDS = [10, 11, 12, 13]
FRAMES = 10

SEQUENCE = {
    "A01": {0: "P1", 1: "P2"},
    "A02": {0: "P2", 1: "P3"},
    "A03": {0: "P3", 1: "P4"},
    "A04": {0: "P4", 1: "P1"},
    "A05": {0: "P5"},
    "A06": {1: "P5"},
    "V01": {0: "Q1", 1: "Q3"},
    "V02": {0: "Q2", 1: "Q4"},
    "V03": {0: "Q3", 1: "Q1"},
    "V04": {0: "Q4", 1: "Q2"},
}

HEADINGS = {
    "V01": 0.0,
    "V02": 90.0,
    "V03": 180.0,
    "V04": 270.0,
}

NAMES = {0: "Thymio", 1: "Keyestudio"}


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def marker_center(corners):
    p = np.column_stack([corners, np.ones(4)])
    c = np.cross(
        np.cross(p[0], p[2]),
        np.cross(p[1], p[3]),
    )
    if abs(c[2]) < 1e-12:
        raise RuntimeError("INVALID_MARKER_CENTER")
    return c[:2] / c[2]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--acquisition",
        required=True,
        choices=SEQUENCE,
    )
    args = parser.parse_args()
    code = args.acquisition

    geometry = json.loads(GEOMETRY.read_text())
    marker_geometry = json.loads(MARKERS.read_text())

    acquisition_path = BASE / "acquisition.json"
    baseline = json.loads(acquisition_path.read_text())

    review = json.loads(
        (
            BASE / "metric_validation_355_71"
            / "reference_points_review_result.json"
        ).read_text()
    )

    assert review["geometry_sha256"] == sha256(GEOMETRY)
    assert not review["reference_point_review_pending"]

    points = {
        label: xyz[:2]
        for label, xyz in
        geometry["metric_reference_points"]["points"].items()
    }

    points.update({
        "Q1": [35.0, 45.0],
        "Q2": [65.0, 45.0],
        "Q3": [65.0, 85.0],
        "Q4": [35.0, 85.0],
    })

    heights = {
        rid: marker_geometry["robots"][str(rid)]["marker_height_cm"]
        for rid in NAMES
    }

    assignment = SEQUENCE[code]
    heading = HEADINGS.get(code, 90.0)

    role = (
        "CALIBRATION"
        if code in ("A01", "A02", "A03", "A04")
        else "INDEPENDENT_VALIDATION"
    )


    reference_paths = {
        "A01": ROOT / "evidencias/calibracao/v422/elevated_planes"
        / "A01_20261210_224827_158366/acquisition.json",

        "E00": ROOT / "evidencias/calibracao/v422/empty_reference_checks"
        / "E00_20261210_232041_953814/acquisition.json",
    }

    quality_references = {}

    for name, path in reference_paths.items():
        data = json.loads(path.read_text())

        assert data["valid_frames"] == 10
        assert data["geometry_sha256"] == sha256(GEOMETRY)
        assert data["baseline_acquisition_sha256"] == sha256(acquisition_path)

        values = np.array([
            [r["marker_corners_px"][str(rid)] for rid in FIXED_IDS]
            for r in data["records"]
            if r["valid"]
        ], dtype=float)

        assert values.shape == (10, 4, 4, 2)

        quality_references[name] = values.mean(axis=0)

    expected_ids = sorted(FIXED_IDS + list(assignment))


    baseline_corners = {
        rid: np.mean([
            r["marker_corners_px"][str(rid)]
            for r in baseline["records"]
            if r["valid"]
        ], axis=0)
        for rid in FIXED_IDS
    }

    print("========== V422 ELEVATED PLANES ==========")
    print("ACQUISITION:", code)
    print("ROLE:", role)
    print("OPENCV:", cv2.__version__)
    print("EXPECTED IDS:", expected_ids)

    for rid, label in assignment.items():
        print(
            NAMES[rid],
            "| POINT:", label,
            "| XY:", points[label],
            "| HEIGHT:", heights[rid],
            "| HEADING:", heading,
        )

    print("MOTOR CONTROL: DISABLED")

    if input("Confirm static placement (READY): ") != "READY":
        raise RuntimeError("OPERATOR_CONFIRMATION_REQUIRED")

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    folder = OUTPUT / f"{code}_{stamp}"
    folder.mkdir(parents=True, exist_ok=False)

    dictionary = cv2.aruco.getPredefinedDictionary(
        cv2.aruco.DICT_4X4_50
    )

    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX

    detector = cv2.aruco.ArucoDetector(dictionary, params)

    camera = Picamera2()
    records = []
    error = None
    started = False

    report = {
        "experiment": "V422_ELEVATED_PLANES",
        "acquisition": code,
        "role": role,
        "opencv_version": cv2.__version__,
        "geometry_sha256": sha256(GEOMETRY),
        "marker_geometry_sha256": sha256(MARKERS),
        "baseline_acquisition_sha256": sha256(acquisition_path),

        "records": records,
        "reference_hashes": {
            name: sha256(path)
            for name, path in reference_paths.items()
        },
        "warmup_seconds": 5,
        "warmup_frames": [],
        "fixed_marker_rms_limit_px": 3.0,
        "fixed_marker_max_limit_px": 6.0,

        "physical_commands_sent": 0,
        "navigation_authorized": False,
    }

    try:
        config = camera.create_video_configuration(
            main={"size": SIZE, "format": "RGB888"},
            controls={"FrameRate": 10.0},
            queue=False,
        )

        camera.configure(config)

        report["camera_configuration"] = repr(
            camera.camera_configuration()
        )

        camera.start()
        started = True

        time.sleep(5)

        print("========== CAMERA WARMUP ==========")

        for warmup in range(1, 6):
            request = camera.capture_request()

            try:
                metadata = request.get_metadata()

                report["warmup_frames"].append({
                    "frame": warmup,
                    "sensor_timestamp_ns": metadata.get("SensorTimestamp"),
                    "scaler_crop": str(metadata.get("ScalerCrop")),
                })
            finally:
                request.release()

            print("WARMUP FRAME:", warmup)
            time.sleep(0.7)

        print("WARMUP COMPLETED")


        for number in range(1, FRAMES + 1):
            request = camera.capture_request()

            try:
                image = request.make_array("main").copy()
                metadata = request.get_metadata()
            finally:
                request.release()

            crop = str(metadata.get("ScalerCrop"))

            image_path = folder / f"frame_{number:02d}.png"

            if not cv2.imwrite(str(image_path), image):
                raise RuntimeError("IMAGE_WRITE_FAILED")

            gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

            corners, ids, _ = detector.detectMarkers(gray)

            detected = (
                ids.flatten().tolist()
                if ids is not None else []
            )

            markers = {
                str(rid): np.asarray(c, dtype=float).reshape(4, 2)
                for rid, c in zip(detected, corners)
            }

            finite = all(
                np.isfinite(c).all()
                for c in markers.values()
            )

            valid = (
                sorted(detected) == expected_ids
                and image.shape[:2] == (3040, 4056)
                and crop == EXPECTED_CROP
                and finite
            )

            fixed_shifts = {
                str(rid): float(np.max(np.linalg.norm(
                    markers[str(rid)] - baseline_corners[rid],
                    axis=1,
                )))
                for rid in FIXED_IDS
                if str(rid) in markers
            }

            samples = {}

            if valid:
                for rid, label in assignment.items():
                    c = markers[str(rid)]

                    samples[str(rid)] = {
                        "robot": NAMES[rid],
                        "reference_point": label,
                        "expected_xy_cm": points[label],
                        "expected_height_cm": heights[rid],
                        "expected_heading_deg": heading,
                        "corners_px": c.tolist(),
                        "center_px": marker_center(c).tolist(),
                    }

            record = {
                "frame": number,
                "image": str(image_path.relative_to(ROOT)),
                "detected_ids": detected,
                "scaler_crop": crop,
                "sensor_timestamp_ns": metadata.get("SensorTimestamp"),
                "exposure_time": metadata.get("ExposureTime"),
                "analogue_gain": metadata.get("AnalogueGain"),
                "lens_position": metadata.get("LensPosition"),
                "marker_corners_px": {
                    rid: c.tolist()
                    for rid, c in markers.items()
                },
                "fixed_marker_shift_max_px": fixed_shifts,
                "samples": samples,
                "valid": valid,
            }

            records.append(record)

            print(
                f"FRAME {number:02d}",
                "| IDS:", detected,
                "| CROP:", crop,
                "| VALID:", valid,
            )

            time.sleep(0.7)

    except Exception as exc:
        error = repr(exc)
        raise

    finally:
        if started:
            camera.stop()

        camera.close()

        valid_records = [r for r in records if r["valid"]]

        shifts = [
            value
            for r in records
            for value in r["fixed_marker_shift_max_px"].values()
        ]

        report.update({
            "frames": len(records),
            "valid_frames": len(valid_records),
            "fixed_marker_shift_max_px": max(shifts, default=None),
            "error": error,
            "capture_checks_passed": (
                len(valid_records) == FRAMES
                and error is None
            ),
            "geometry_validation_pending": True,
        })


        print("\n========== GEOMETRY QUALITY ==========")

        references = {
            "ORIGINAL": np.array([
                baseline_corners[rid]
                for rid in FIXED_IDS
            ]),
            **quality_references,
        }

        quality = {}

        if len(valid_records) == FRAMES:
            observed = np.array([
                [r["marker_corners_px"][str(rid)] for rid in FIXED_IDS]
                for r in valid_records
            ], dtype=float)

            for name, reference in references.items():
                distances = np.linalg.norm(
                    observed - reference, axis=-1
                )

                rms = float(np.sqrt(np.mean(distances**2)))
                maximum = float(distances.max())

                passed = rms <= 3.0 and maximum <= 6.0

                quality[name] = {
                    "rms_px": rms,
                    "maximum_px": maximum,
                    "pass": passed,
                }

                print(
                    name,
                    f"| RMS={rms:.4f} px",
                    f"| MAX={maximum:.4f} px",
                    f"| PASS={passed}",
                )

        report["geometry_quality"] = quality

        report["historical_baseline_alert"] = (
            not quality.get("ORIGINAL", {}).get("pass", False)
        )

        report["experimental_geometry_checks_passed"] = (
            report["capture_checks_passed"]
            and all(
                quality.get(name, {}).get("pass", False)
                for name in ("A01", "E00")
            )
        )

        print(
            "EXPERIMENTAL GEOMETRY CHECKS PASSED:",
            report["experimental_geometry_checks_passed"],
        )

        print(
            "HISTORICAL BASELINE ALERT:",
            report["historical_baseline_alert"],
        )

        with (folder / "acquisition.json").open("x") as f:

            json.dump(report, f, indent=2)
            f.write("\n")

        print("\n========== ACQUISITION SUMMARY ==========")
        print("VALID FRAMES:", len(valid_records), "/", FRAMES)
        print("FIXED MARKER MAX SHIFT PX:", max(shifts, default=None))
        print("CAPTURE CHECKS PASSED:", report["capture_checks_passed"])
        print("EVIDENCE:", folder.relative_to(ROOT))
        print("GEOMETRY VALIDATION PENDING: True")
        print("PHYSICAL COMMANDS SENT: 0")
        print("NAVIGATION AUTHORIZED: False")


if __name__ == "__main__":
    main()

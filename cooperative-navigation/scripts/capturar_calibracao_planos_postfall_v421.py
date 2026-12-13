"""V421 experimental calibration of elevated marker planes.

Static acquisition only. No motor control.
"""

import argparse
import json
import subprocess
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]

POINTS = {
    "P1": [25.0, 30.0],
    "P2": [75.0, 30.0],
    "P3": [75.0, 100.0],
    "P4": [25.0, 100.0],
    "P5": [50.0, 65.0],
}

SEQUENCE = {
    1: {"0": "P1", "1": "P2"},
    2: {"0": "P2", "1": "P3"},
    3: {"0": "P3", "1": "P4"},
    4: {"0": "P4", "1": "P1"},
    5: {"0": "P5"},
    6: {"1": "P5"},
}

NAMES = {
    "0": "Thymio",
    "1": "Keyestudio",
}

HEIGHTS = {
    "0": 5.0,
    "1": 20.0,
}


def marker_center(corners):

    p = np.column_stack([
        corners,
        np.ones(4),
    ])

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
        type=int,
        required=True,
        choices=range(1, 7),
    )

    args = parser.parse_args()

    number = args.acquisition

    assignment = SEQUENCE[number]

    folder = (
        ROOT
        / "evidencias/localizacao"
        / "EXP60B_postfall_elevated_planes"
    )

    folder.mkdir(
        parents=True,
        exist_ok=True,
    )

    stamp = datetime.now().strftime(
        "%Y%m%d_%H%M%S_%f"
    )

    stem = (
        f"V421_EXP60B_PLANE_"
        f"A{number:02d}_{stamp}"
    )

    image_path = folder / f"{stem}.jpg"

    print("=" * 65)
    print("V421 ELEVATED PLANE CALIBRATION")
    print("ACQUISITION:", number)
    print("MOTOR CONTROL: DISABLED")
    print("=" * 65)

    for rid, point in assignment.items():

        print(
            NAMES[rid],
            "| POSITION:", point,
            "| XY:", POINTS[point],
            "| HEIGHT:", HEIGHTS[rid],
            "| HEADING: 90 degrees",
        )

    confirmation = input(
        "\nConfirm static physical placement "
        "by typing READY: "
    )

    if confirmation != "READY":
        raise RuntimeError(
            "OPERATOR_CONFIRMATION_REQUIRED"
        )

    subprocess.run(
        [
            "rpicam-still",
            "--nopreview",
            "--width", "4056",
            "--height", "3040",
            "--timeout", "2000",
            "-o", str(image_path),
        ],
        check=True,
    )

    image = cv2.imread(str(image_path))

    if image is None:
        raise RuntimeError("INVALID_IMAGE")

    if image.shape[:2] != (3040, 4056):
        raise RuntimeError(
            "UNEXPECTED_IMAGE_RESOLUTION"
        )

    gray = cv2.cvtColor(
        image,
        cv2.COLOR_BGR2GRAY,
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
        dictionary,
        parameters,
    )

    corners, identifiers, rejected = (
        detector.detectMarkers(gray)
    )

    if identifiers is None:
        raise RuntimeError("NO_MARKERS_DETECTED")

    detected = identifiers.flatten().tolist()

    if len(detected) != len(set(detected)):
        raise RuntimeError("DUPLICATE_MARKER_IDS")

    required = {10, 11, 12, 13}

    required.update(
        int(rid) for rid in assignment
    )

    allowed = {0, 1, 10, 11, 12, 13}

    if not required.issubset(detected):
        raise RuntimeError(
            f"MISSING_MARKERS: "
            f"{required - set(detected)}"
        )

    if not set(detected).issubset(allowed):
        raise RuntimeError(
            "UNEXPECTED_MARKERS"
        )

    markers = {}

    for rid, points in zip(
        detected, corners
    ):

        coordinates = np.asarray(
            points,
            dtype=float,
        ).reshape(4, 2)

        if not np.isfinite(coordinates).all():
            raise RuntimeError(
                "INVALID_MARKER_COORDINATES"
            )

        center = marker_center(coordinates)

        markers[str(rid)] = {
            "id": rid,
            "corners_px": coordinates.tolist(),
            "center_px": center.tolist(),
        }

    samples = {}

    for rid, label in assignment.items():

        samples[rid] = {
            "robot": NAMES[rid],
            "marker_id": int(rid),
            "reference_point": label,
            "expected_xy_cm": POINTS[label],
            "expected_height_cm": HEIGHTS[rid],
            "expected_heading_deg": 90.0,
            "corners_px": markers[rid][
                "corners_px"
            ],
            "center_px": markers[rid][
                "center_px"
            ],
            "role": (
                "CALIBRATION"
                if number <= 4
                else "VALIDATION"
            ),
        }

        print(
            NAMES[rid],
            "| POINT:", label,
            "| CENTER PX:",
            samples[rid]["center_px"],
        )

    annotated = image.copy()

    cv2.aruco.drawDetectedMarkers(
        annotated,
        corners,
        identifiers,
    )

    for rid, sample in samples.items():

        x, y = map(
            int,
            sample["center_px"],
        )

        cv2.circle(
            annotated,
            (x, y),
            12,
            (0, 0, 255),
            -1,
        )

        cv2.putText(
            annotated,
            f"{NAMES[rid]} "
            f"{sample['reference_point']}",
            (x + 20, y - 20),
            cv2.FONT_HERSHEY_SIMPLEX,
            1.1,
            (0, 0, 255),
            3,
        )

    annotated_path = (
        folder / f"{stem}_annotated.jpg"
    )

    if not cv2.imwrite(
        str(annotated_path),
        annotated,
    ):
        raise RuntimeError(
            "ANNOTATED_IMAGE_WRITE_FAILED"
        )

    report = {
        "version": "V421.0-experimental",
        "experiment": "EXP60B_ELEVATED_PLANES",
        "acquisition": number,
        "image": str(image_path),
        "annotated_image": str(annotated_path),
        "opencv_version": cv2.__version__,
        "image_resolution": [4056, 3040],
        "operator_placement_confirmed": True,
        "fixed_references": [10, 11, 12, 13],
        "detected_ids": sorted(detected),
        "rejected_candidates": len(rejected),
        "markers": markers,
        "samples": samples,
        "physical_validation_completed": False,
        "physical_commands_sent": 0,
        "navigation_authorized": False,
        "result": "PASS",
    }

    output = folder / f"{stem}.json"

    with output.open("x") as stream:

        json.dump(
            report,
            stream,
            indent=2,
            allow_nan=False,
        )

        stream.write("\n")

    print("\nDETECTED IDS:", sorted(detected))
    print("FIXED REFERENCES: 4/4")
    print("IMAGE:", image_path)
    print("ANNOTATED IMAGE:", annotated_path)
    print("REPORT:", output)
    print("PHYSICAL COMMANDS SENT: 0")
    print("NAVIGATION AUTHORIZED: FALSE")
    print("ACQUISITION RESULT: PASS")


if __name__ == "__main__":
    main()

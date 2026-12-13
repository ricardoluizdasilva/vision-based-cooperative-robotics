"""V405.3 - Detecao simultanea de marcadores ArUco."""

import argparse
import json
from collections import Counter
from pathlib import Path

import cv2
import numpy as np


EXPECTED = {
    0: "Thymio",
    1: "Keyestudio",
    10: "Arena P1",
    11: "Arena P2",
    12: "Arena P3",
    13: "Arena P4",
}


def main():
    parser = argparse.ArgumentParser(
        description="V405 Multi-ArUco Detection"
    )

    parser.add_argument("image", type=Path)

    args = parser.parse_args()

    if not args.image.is_file():
        raise FileNotFoundError(args.image)

    image = cv2.imread(str(args.image))

    if image is None:
        raise RuntimeError(
            f"Cannot read image: {args.image}"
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

    parameters = cv2.aruco.DetectorParameters()

    parameters.cornerRefinementMethod = (
        cv2.aruco.CORNER_REFINE_SUBPIX
    )

    detector = cv2.aruco.ArucoDetector(
        dictionary,
        parameters,
    )

    corners, ids, rejected = (
        detector.detectMarkers(gray)
    )

    annotated = image.copy()

    results = []
    detected_ids = []

    if ids is not None:

        cv2.aruco.drawDetectedMarkers(
            annotated,
            corners,
            ids,
        )

        for marker_id, points in zip(
            ids.flatten(), corners
        ):

            marker_id = int(marker_id)

            detected_ids.append(marker_id)

            points = points.reshape(4, 2)

            center = points.mean(axis=0)

            edges = [
                float(
                    np.linalg.norm(
                        points[(i + 1) % 4]
                        - points[i]
                    )
                )
                for i in range(4)
            ]

            name = EXPECTED.get(
                marker_id,
                "Unknown",
            )

            result = {
                "id": marker_id,
                "name": name,
                "center_px": center.tolist(),
                "corners_px": points.tolist(),
                "mean_side_px": float(
                    np.mean(edges)
                ),
                "min_side_px": min(edges),
                "max_side_px": max(edges),
            }

            results.append(result)

            cx, cy = map(int, center)

            cv2.circle(
                annotated,
                (cx, cy),
                8,
                (0, 0, 255),
                -1,
            )

            cv2.putText(
                annotated,
                f"{marker_id}: {name}",
                (cx + 15, cy),
                cv2.FONT_HERSHEY_SIMPLEX,
                1.0,
                (0, 0, 255),
                2,
                cv2.LINE_AA,
            )

    missing = sorted(
        set(EXPECTED) - set(detected_ids)
    )

    unexpected = sorted(
        set(detected_ids) - set(EXPECTED)
    )

    duplicates = sorted(
        marker_id
        for marker_id, count
        in Counter(detected_ids).items()
        if count > 1
    )

    passed = not (
        missing or unexpected or duplicates
    )

    report = {
        "version": "V405.3",
        "opencv_version": cv2.__version__,
        "image": str(args.image),
        "image_width_px": image.shape[1],
        "image_height_px": image.shape[0],
        "dictionary": "DICT_4X4_50",
        "expected_ids": sorted(EXPECTED),
        "detected_ids": sorted(detected_ids),
        "missing_ids": missing,
        "unexpected_ids": unexpected,
        "duplicate_ids": duplicates,
        "rejected_candidates": len(rejected),
        "markers": sorted(
            results,
            key=lambda item: item["id"],
        ),
        "result": "PASS" if passed else "FAIL",
    }

    output_image = args.image.with_name(
        args.image.stem + "_annotated.jpg"
    )

    output_json = args.image.with_suffix(".json")

    if not cv2.imwrite(
        str(output_image),
        annotated,
    ):
        raise RuntimeError(
            "Cannot save annotated image"
        )

    output_json.write_text(
        json.dumps(report, indent=2),
        encoding="utf-8",
    )

    print("=" * 60)
    print("V405.3 - MULTI-ARUCO DETECTION")
    print("=" * 60)

    print(json.dumps(report, indent=2))

    print("=" * 60)
    print("RESULT:", report["result"])
    print("Annotated image:", output_image)
    print("JSON report:", output_json)
    print("=" * 60)

    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())

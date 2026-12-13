"""V405.4.3B - Additional calibration images."""

import json
import time
from pathlib import Path

import cv2

from capturar_calibracao_intrinseca import (
    capture_image,
    detect_corners,
    PATTERN_SIZE,
)

ROOT = Path(__file__).resolve().parents[1]

OUTPUT = ROOT / "calibration/intrinsics/additional_training"

EVIDENCE = (
    ROOT / "evidencias/calibracao_intrinseca/additional"
)

OUTPUT.mkdir(parents=True, exist_ok=True)
EVIDENCE.mkdir(parents=True, exist_ok=True)

REPORT = EVIDENCE / "capture_summary_additional.json"

POSITIONS = [
    "Inferior esquerda",
    "Inferior direita",
    "Superior esquerda",
    "Superior direita",
    "Extremidade esquerda",
    "Extremidade direita",
    "Extremidade inferior",
    "Centro - grande e obliquo",
]

if REPORT.exists():
    report = json.loads(REPORT.read_text())
else:
    report = {
        "version": "V405.4.3B",
        "resolution": [4056, 3040],
        "captures": [],
    }


def save_report():
    REPORT.write_text(
        json.dumps(report, indent=2),
        encoding="utf-8",
    )


for index, description in enumerate(
    POSITIONS, start=23
):

    previous = [
        item for item in report["captures"]
        if item["position"] == index
    ]

    if any(
        item["result"] == "PASS"
        for item in previous
    ):
        print(f"Position {index}: already accepted")
        continue

    attempt = max(
        (item["attempt"] for item in previous),
        default=0,
    )

    while True:

        print("\n" + "=" * 60)
        print(f"POSITION {index}/30")
        print(description)

        action = input(
            "ENTER=capturar, q=terminar: "
        ).strip().lower()

        if action == "q":
            save_report()
            raise SystemExit(0)

        attempt += 1

        stem = (
            f"training_{index:02d}"
            f"_attempt_{attempt:02d}"
        )

        path = OUTPUT / f"{stem}.jpg"

        if path.exists():
            continue

        for second in (3, 2, 1):
            print(second, flush=True)
            time.sleep(1)

        capture_image(
            path,
            EVIDENCE / f"{stem}.log",
        )

        image = cv2.imread(str(path))

        if image is None:
            raise RuntimeError(
                f"Cannot read {path}"
            )

        if image.shape[:2] != (3040, 4056):
            raise RuntimeError(
                "Invalid resolution"
            )

        found, corners, method = (
            detect_corners(image)
        )

        count = len(corners) if found else 0

        area_percent = 0.0
        width_percent = 0.0

        if found:
            points = corners.reshape(-1, 2)
            hull = cv2.convexHull(points)

            area_percent = (
                100 * cv2.contourArea(hull)
                / (4056 * 3040)
            )

            width_percent = (
                100 * (
                    points[:, 0].max()
                    - points[:, 0].min()
                ) / 4056
            )

        passed = bool(found and count == 54)

        report["captures"].append({
            "position": index,
            "description": description,
            "group": "training",
            "attempt": attempt,
            "image": str(path.relative_to(ROOT)),
            "method": method,
            "corners_detected": int(count),
            "pattern_area_percent": float(area_percent),
            "pattern_width_percent": float(width_percent),
            "result": "PASS" if passed else "FAIL",
        })

        save_report()

        print(f"Corners: {count}/54")
        print(f"Area: {area_percent:.2f}%")
        print(f"Width: {width_percent:.2f}%")

        if found:
            cv2.drawChessboardCorners(
                image,
                PATTERN_SIZE,
                corners,
                found,
            )

            cv2.imwrite(
                str(
                    EVIDENCE
                    / f"{stem}_annotated.jpg"
                ),
                image,
            )

        if passed:
            print("RESULT: PASS")
            break

        print("RESULT: FAIL")

        if count == 54:
            print(
                "Pattern too small. "
                "Move it closer to the camera."
            )
        else:
            print(
                "Adjust position, focus visibility "
                "or illumination."
            )

accepted = {
    item["position"]
    for item in report["captures"]
    if item["result"] == "PASS"
}

print("\nAdditional training accepted:",
      len(accepted), "/ 8")

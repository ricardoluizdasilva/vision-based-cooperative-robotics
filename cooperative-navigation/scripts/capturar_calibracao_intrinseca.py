"""V405.4.1 - Assisted intrinsic calibration capture."""

import json
import subprocess
import time
from datetime import datetime, timezone
from pathlib import Path

import cv2


ROOT = Path(__file__).resolve().parents[1]

WIDTH = 4056
HEIGHT = 3040

PATTERN_SIZE = (9, 6)
SQUARE_SIZE_CM = 2.0

TRAINING = ROOT / "calibration/intrinsics/training"
VALIDATION = ROOT / "calibration/intrinsics/validation"

EVIDENCE = ROOT / "evidencias/calibracao_intrinseca"

ANNOTATED = EVIDENCE / "annotated"
LOGS = EVIDENCE / "logs"


POSITIONS = [
    "Centro - frontal",
    "Esquerda - frontal",
    "Direita - frontal",
    "Superior - frontal",
    "Inferior - frontal",
    "Superior esquerda",
    "Superior direita",
    "Inferior esquerda",
    "Inferior direita",
    "Centro - inclinacao vertical positiva",
    "Centro - inclinacao vertical negativa",
    "Centro - inclinacao lateral esquerda",
    "Centro - inclinacao lateral direita",
    "Esquerda - rotacao e inclinacao",
    "Direita - rotacao e inclinacao",
    "Centro - mais proximo da camera",
    "Centro - mais afastado da camera",
    "Posicao obliqua adicional",
    "Validacao - nova posicao esquerda",
    "Validacao - nova posicao direita",
    "Validacao - nova inclinacao vertical",
    "Validacao - nova posicao obliqua",
]


def detect_corners(image):
    gray = cv2.cvtColor(
        image,
        cv2.COLOR_BGR2GRAY,
    )

    found, corners = cv2.findChessboardCornersSB(
        gray,
        PATTERN_SIZE,
        flags=cv2.CALIB_CB_NORMALIZE_IMAGE,
    )

    if found:
        return found, corners, "SB"

    found, corners = cv2.findChessboardCorners(
        gray,
        PATTERN_SIZE,
        flags=(
            cv2.CALIB_CB_ADAPTIVE_THRESH
            | cv2.CALIB_CB_NORMALIZE_IMAGE
        ),
    )

    if found:
        criteria = (
            cv2.TERM_CRITERIA_EPS
            | cv2.TERM_CRITERIA_MAX_ITER,
            50,
            0.001,
        )

        corners = cv2.cornerSubPix(
            gray,
            corners,
            (11, 11),
            (-1, -1),
            criteria,
        )

    return found, corners, "CLASSIC"


def capture_image(path, log_path):
    command = [
        "rpicam-still",
        "--width", str(WIDTH),
        "--height", str(HEIGHT),
        "--timeout", "2000",
        "--nopreview",
        "-o", str(path),
    ]

    with log_path.open("w") as log:
        subprocess.run(
            command,
            stdout=log,
            stderr=subprocess.STDOUT,
            check=True,
        )


def save_report(report):
    output = EVIDENCE / "capture_summary.json"

    output.write_text(
        json.dumps(
            report,
            indent=2,
            ensure_ascii=False,
        ),
        encoding="utf-8",
    )


def main():

    for directory in [
        TRAINING,
        VALIDATION,
        ANNOTATED,
        LOGS,
    ]:
        directory.mkdir(
            parents=True,
            exist_ok=True,
        )

    report = {
        "version": "V405.4.1",
        "opencv_version": cv2.__version__,
        "resolution": [WIDTH, HEIGHT],
        "pattern_size": list(PATTERN_SIZE),
        "square_size_cm": SQUARE_SIZE_CM,
        "captures": [],
    }

    print("=" * 60)
    print("V405 - INTRINSIC CALIBRATION CAPTURE")
    print("=" * 60)

    print("Camera resolution:", WIDTH, "x", HEIGHT)
    print("Chessboard corners:", PATTERN_SIZE)
    print("Expected corners: 54")
    print("Training images: 18")
    print("Validation images: 4")

    for index, description in enumerate(
        POSITIONS,
        start=1,
    ):

        group = (
            "training"
            if index <= 18
            else "validation"
        )

        folder = (
            TRAINING
            if group == "training"
            else VALIDATION
        )

        attempt = 0

        while True:

            print("\n" + "=" * 60)
            print(f"POSITION {index:02d}/22")
            print("Group:", group)
            print("Position:", description)

            action = input(
                "Posicionar tabuleiro. "
                "ENTER=capturar, "
                "s=ignorar, q=terminar: "
            ).strip().lower()

            if action == "q":
                save_report(report)
                print("Session interrupted.")
                return

            if action == "s":
                break

            attempt += 1

            for second in (3, 2, 1):
                print(second, flush=True)
                time.sleep(1)

            stem = (
                f"{group}_{index:02d}"
                f"_attempt_{attempt:02d}"
            )

            image_path = folder / f"{stem}.jpg"

            log_path = LOGS / f"{stem}.log"

            if image_path.exists():
                raise FileExistsError(image_path)

            capture_image(
                image_path,
                log_path,
            )

            image = cv2.imread(
                str(image_path)
            )

            if image is None:
                raise RuntimeError(
                    "Cannot read captured image"
                )

            if image.shape[:2] != (
                HEIGHT, WIDTH
            ):
                raise ValueError(
                    "Unexpected image resolution"
                )

            found, corners, method = (
                detect_corners(image)
            )

            count = (
                len(corners)
                if found
                else 0
            )

            passed = found and count == 54

            entry = {
                "position": index,
                "description": description,
                "group": group,
                "attempt": attempt,
                "timestamp": datetime.now(
                    timezone.utc
                ).isoformat(),
                "image": str(
                    image_path.relative_to(ROOT)
                ),
                "method": method,
                "corners_detected": count,
                "result": (
                    "PASS" if passed else "FAIL"
                ),
            }

            report["captures"].append(entry)

            save_report(report)

            if passed:

                annotated = image.copy()

                cv2.drawChessboardCorners(
                    annotated,
                    PATTERN_SIZE,
                    corners,
                    found,
                )

                output = (
                    ANNOTATED / f"{stem}.jpg"
                )

                if not cv2.imwrite(
                    str(output), annotated
                ):
                    raise RuntimeError(
                        "Cannot save annotated image"
                    )

                print(
                    "[PASS] 54/54 corners detected"
                )

                print("Method:", method)
                print("Image:", image_path)

                break

            print(
                "[FAIL] Chessboard not detected."
            )

            print(
                "Adjust position, contrast "
                "or orientation and retry."
            )

    accepted_training = {
        item["position"]
        for item in report["captures"]
        if item["group"] == "training"
        and item["result"] == "PASS"
    }

    accepted_validation = {
        item["position"]
        for item in report["captures"]
        if item["group"] == "validation"
        and item["result"] == "PASS"
    }

    report["summary"] = {
        "training_accepted": len(
            accepted_training
        ),
        "validation_accepted": len(
            accepted_validation
        ),
        "total_attempts": len(
            report["captures"]
        ),
    }

    save_report(report)

    print("\n" + "=" * 60)
    print("FINAL SUMMARY")
    print("=" * 60)

    print(
        json.dumps(
            report["summary"],
            indent=2,
        )
    )


if __name__ == "__main__":
    main()

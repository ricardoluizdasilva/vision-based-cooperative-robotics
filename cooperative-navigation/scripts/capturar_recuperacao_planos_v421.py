"""EXP60E elevated-plane recovery acquisition."""

import json
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
from picamera2 import Picamera2

from scripts.calibrar_planos_continuos_v421 import (
    center,
    similarity,
    transform,
)


def main():

    source = Path(
        "evidencias/seguranca/metricas/"
        "V421_EXP60E_PLANES_20261209_142147_287405.json"
    )

    original = json.loads(source.read_text())

    reference = np.asarray(
        original["reference_corners_px"],
        dtype=np.float64,
    ).reshape(16, 2)

    assert np.isfinite(reference).all()

    fixed_ids = [10, 11, 12, 13]

    print("========== RECOVERY ACQUISITION ==========")
    print("THYMIO: P1 (25, 30)")
    print("KEYESTUDIO: P3 (75, 100)")
    print("HEADING: 90")
    print("PHYSICAL MOTION: DISABLED")

    if input("Type READY: ").strip() != "READY":
        raise RuntimeError("OPERATOR_CANCELLED")

    stamp = datetime.now().strftime(
        "%Y%m%d_%H%M%S_%f"
    )

    folder = Path(
        "evidencias/localizacao"
    ) / f"EXP60E_recovery_{stamp}"

    folder.mkdir(parents=True, exist_ok=False)

    dictionary = cv2.aruco.getPredefinedDictionary(
        cv2.aruco.DICT_4X4_50
    )

    parameters = cv2.aruco.DetectorParameters()

    parameters.cornerRefinementMethod = (
        cv2.aruco.CORNER_REFINE_SUBPIX
    )

    detector = cv2.aruco.ArucoDetector(
        dictionary, parameters
    )

    camera = Picamera2()

    records = []
    aligned = {"0": [], "1": []}

    started = False

    try:

        config = camera.create_video_configuration(
            main={
                "size": (4056, 3040),
                "format": "RGB888",
            },
            controls={"FrameRate": 10.0},
            buffer_count=3,
            queue=False,
        )

        camera.configure(config)
        camera.start()
        started = True

        time.sleep(2)

        for n in range(1, 4):

            request = camera.capture_request()

            try:
                frame = request.make_array("main")
                metadata = request.get_metadata()
            finally:
                request.release()

            image = folder / f"R01_{n}.jpg"

            assert cv2.imwrite(str(image), frame)

            gray = cv2.cvtColor(
                frame, cv2.COLOR_BGR2GRAY
            )

            corners, ids, _ = (
                detector.detectMarkers(gray)
            )

            assert ids is not None, "NO_MARKERS"

            identifiers = ids.flatten().tolist()

            assert len(identifiers) == len(
                set(identifiers)
            )

            assert set(identifiers) == {
                0, 1, 10, 11, 12, 13
            }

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
                for rid in fixed_ids
            ]).reshape(16, 2)

            raw_errors = np.linalg.norm(
                current - reference,
                axis=1,
            )

            holdout = []

            for i in range(4):

                mask = np.ones(16, dtype=bool)

                mask[i*4:i*4+4] = False

                matrix = similarity(
                    current[mask],
                    reference[mask],
                )

                errors = np.linalg.norm(
                    transform(current[~mask], matrix)
                    - reference[~mask],
                    axis=1,
                )

                holdout.extend(errors.tolist())

            S = similarity(current, reference)

            metrics = {
                "raw_max_drift_px": float(
                    raw_errors.max()
                ),
                "holdout_rms_px": float(
                    np.sqrt(
                        np.mean(np.square(holdout))
                    )
                ),
                "holdout_max_px": float(
                    max(holdout)
                ),
            }

            metrics["alignment_pass"] = (
                metrics["holdout_rms_px"] <= 3.0
                and metrics["holdout_max_px"] <= 6.0
            )

            metrics["raw_drift_within_limit"] = (
                metrics["raw_max_drift_px"] <= 10.0
            )

            for rid in ("0", "1"):

                aligned[rid].append(
                    transform(markers[int(rid)], S)
                )

            records.append({
                "frame": n,
                "image": str(image),
                "sensor_timestamp_ns": int(
                    metadata.get("SensorTimestamp", 0)
                ),
                "alignment": metrics,
                "similarity_matrix": S.tolist(),
                "marker_corners_px": {
                    str(rid): points.tolist()
                    for rid, points in markers.items()
                },
            })

            print("\nFRAME:", n)
            print(json.dumps(metrics, indent=2))

            time.sleep(0.2)

    finally:

        if started:
            camera.stop()

        camera.close()

    samples = {}

    positions = {
        "0": ("P1", [25, 30]),
        "1": ("P3", [75, 100]),
    }

    for rid in ("0", "1"):

        median = np.median(
            np.asarray(aligned[rid]),
            axis=0,
        )

        point, position = positions[rid]

        samples[rid] = {
            "point": point,
            "expected_xy_cm": position,
            "expected_heading_deg": 90,
            "role": "CALIBRATION_RECOVERY",
            "corners_px": median.tolist(),
            "center_px": center(median).tolist(),
        }

        print("\nROBOT:", rid)
        print(json.dumps(samples[rid], indent=2))

    alignment_pass = all(
        item["alignment"]["alignment_pass"]
        for item in records
    )

    raw_drift_pass = all(
        item["alignment"]["raw_drift_within_limit"]
        for item in records
    )

    report = {
        "version": "V421.0-experimental",
        "experiment": "EXP60E_RECOVERY_ACQUISITION",
        "source": str(source),
        "acquisitions": records,
        "samples": samples,
        "planar_alignment_pass": alignment_pass,
        "raw_drift_within_limit": raw_drift_pass,
        "elevated_plane_alignment_validated": False,
        "geometry_validated": False,
        "physical_commands_sent": 0,
        "navigation_authorized": False,
        "result": (
            "RECOVERY_CANDIDATE"
            if alignment_pass and raw_drift_pass
            else "ALIGNMENT_REVIEW_REQUIRED"
        ),
    }

    output = Path(
        "evidencias/seguranca/metricas"
    ) / (
        f"V421_EXP60E_RECOVERY_ACQUISITION_{stamp}.json"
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
    print("IMAGES CAPTURED:", len(records))
    print("PLANAR ALIGNMENT:", alignment_pass)
    print("RAW DRIFT WITHIN LIMIT:", raw_drift_pass)
    print("RESULT:", report["result"])
    print("IMAGE FOLDER:", folder)
    print("REPORT:", output)
    print("PHYSICAL COMMANDS SENT: 0")
    print("NAVIGATION AUTHORIZED: FALSE")
    print("STEP 323.2.6.1: COMPLETE")


if __name__ == "__main__":
    main()

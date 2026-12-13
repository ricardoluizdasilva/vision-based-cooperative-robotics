"""V405.4.6B - Extrinsic pose refinement."""

import json
from pathlib import Path

import cv2
import numpy as np


root = Path(__file__).resolve().parents[1]
folder = root / "calibration/extrinsics"
captures = root / "evidencias/repetibilidade/EXP13/full"

geometry = json.loads(
    (root / "config/geometry_v405_100x130.json").read_text()
)

ids = [10, 11, 12, 13]

world = np.array([
    geometry["aruco"]["fixed_markers"][str(i)]
    for i in ids
], dtype=np.float64)

models = ["A_radial_k1", "D_standard"]

report = {}

for model in models:

    data = json.loads(
        (folder / f"extrinsics_{model}.json").read_text()
    )

    K = np.array(data["camera_matrix"], dtype=np.float64)
    D = np.array(data["distortion_coefficients"], dtype=np.float64)

    report[model] = []

    print("\n" + "=" * 70)
    print("MODEL:", model)
    print("=" * 70)

    for capture in data["captures"]:

        name = capture["capture"]

        raw = json.loads(
            (captures / name).read_text()
        )

        markers = {
            int(m["id"]): m for m in raw["markers"]
        }

        corrected = {}
        centers = []

        for marker_id in ids:

            corners = np.array(
                markers[marker_id]["corners_px"],
                dtype=np.float64,
            ).reshape(-1, 1, 2)

            points = cv2.undistortPoints(
                corners, K, D, P=K
            ).reshape(-1, 2)

            corrected[marker_id] = points

            h = np.column_stack([points, np.ones(4)])

            center = np.cross(
                np.cross(h[0], h[2]),
                np.cross(h[1], h[3]),
            )

            centers.append(center[:2] / center[2])

        image = np.array(centers, dtype=np.float64)

        best = capture["lowest_reprojection_candidate"]

        rvec = np.array(
            best["rotation_vector"],
            dtype=np.float64,
        ).reshape(3, 1)

        tvec = np.array(
            best["translation_vector_cm"],
            dtype=np.float64,
        ).reshape(3, 1)

        rvec, tvec = cv2.solvePnPRefineLM(
            world,
            image,
            K,
            np.zeros(5),
            rvec,
            tvec,
        )

        R, _ = cv2.Rodrigues(rvec)

        C = (-R.T @ tvec).reshape(3)

        projected, _ = cv2.projectPoints(
            world, rvec, tvec, K, np.zeros(5)
        )

        residuals = np.linalg.norm(
            image - projected.reshape(-1, 2),
            axis=1,
        )

        rms = float(np.sqrt(np.mean(residuals ** 2)))

        depths = (
            R @ world.T + tvec
        )[2]

        valid_pose = bool(
            C[2] > 0 and np.all(depths > 0)
        )

        H = cv2.getPerspectiveTransform(
            image.astype(np.float32),
            world[:, :2].astype(np.float32),
        )

        print("\nCapture:", name)
        print("Previous RMS:", round(
            best["reprojection_rms_px"], 3
        ))
        print("Refined RMS:", round(rms, 3))
        print("Camera position:", C.round(3))
        print("Physical pose admissible:", valid_pose)

        side_results = {}

        for marker_id in ids:

            points = corrected[marker_id]

            plane = cv2.perspectiveTransform(
                points.reshape(-1, 1, 2), H
            ).reshape(-1, 2)

            sides = np.linalg.norm(
                plane - np.roll(plane, -1, axis=0),
                axis=1,
            )

            side_results[str(marker_id)] = sides.tolist()

            print(
                f"ID {marker_id} | "
                f"Residual: {residuals[ids.index(marker_id)]:.3f} px | "
                f"Planar sides: {sides.round(2)} cm"
            )

        report[model].append({
            "capture": name,
            "refined_rms_px": rms,
            "camera_position_cm": C.tolist(),
            "valid_pose": valid_pose,
            "planar_marker_sides_cm": side_results,
        })

output = folder / "extrinsics_diagnostics.json"

output.write_text(
    json.dumps(report, indent=2, allow_nan=False)
)

print("\nReport:", output)
print("NAVIGATION AUTHORIZED: FALSE")

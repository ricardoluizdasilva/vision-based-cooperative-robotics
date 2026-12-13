"""V405.4.6 - Preliminary extrinsic calibration."""

import json
from pathlib import Path

import cv2
import numpy as np


ROOT = Path(__file__).resolve().parents[1]

INTRINSICS = (
    ROOT / "calibration/intrinsics/results_expanded"
)

CAPTURES = (
    ROOT / "evidencias/repetibilidade/EXP13/full"
)

OUTPUT = ROOT / "calibration/extrinsics"

GEOMETRY = (
    ROOT / "config/geometry_v405_100x130.json"
)

MODELS = [
    "A_radial_k1",
    "D_standard",
]

IDS = [10, 11, 12, 13]

CAPTURE_IDS = [1, 3, 4, 5]

OUTPUT.mkdir(parents=True, exist_ok=True)

geometry = json.loads(GEOMETRY.read_text())

world_points = np.array([
    geometry["aruco"]["fixed_markers"][str(i)]
    for i in IDS
], dtype=np.float64)

expected_height = float(
    geometry["camera"]["height_cm"]
)

expected_side = float(
    geometry["aruco"]["fixed_marker_coded_size_cm"]
)


def save_json(path, data):
    path.write_text(
        json.dumps(data, indent=2, allow_nan=False),
        encoding="utf-8",
    )


def undistort(points, K, D):
    points = np.asarray(
        points, dtype=np.float64
    ).reshape(-1, 1, 2)

    return cv2.undistortPoints(
        points, K, D, P=K
    ).reshape(-1, 2)


def diagonal_center(corners):
    homogeneous = np.column_stack([
        corners,
        np.ones(4),
    ])

    diagonal_1 = np.cross(
        homogeneous[0], homogeneous[2]
    )

    diagonal_2 = np.cross(
        homogeneous[1], homogeneous[3]
    )

    center = np.cross(
        diagonal_1, diagonal_2
    )

    if abs(center[2]) < 1e-12:
        raise RuntimeError("Invalid marker center")

    return center[:2] / center[2]


def pixel_to_plane(pixel, K, R, t, z=0.0):

    center = (-R.T @ t).reshape(3)

    ray_camera = np.linalg.solve(
        K,
        np.array([pixel[0], pixel[1], 1.0]),
    )

    ray_world = R.T @ ray_camera

    if abs(ray_world[2]) < 1e-12:
        raise RuntimeError("Ray parallel to plane")

    scale = (z - center[2]) / ray_world[2]

    if scale <= 0:
        raise RuntimeError("Invalid ray intersection")

    return center + scale * ray_world


def calibrate_capture(data, K, D):

    if (
        data["image_width_px"],
        data["image_height_px"],
    ) != (4056, 3040):
        raise RuntimeError("Unexpected resolution")

    markers = {
        int(item["id"]): item
        for item in data["markers"]
    }

    corrected = {}
    centers = []

    for marker_id in IDS:

        corners = markers[marker_id]["corners_px"]

        corrected[marker_id] = undistort(
            corners, K, D
        )

        centers.append(
            diagonal_center(corrected[marker_id])
        )

    image_points = np.array(
        centers, dtype=np.float64
    )

    zero_distortion = np.zeros(5)

    count, rvecs, tvecs, _ = cv2.solvePnPGeneric(
        world_points,
        image_points,
        K,
        zero_distortion,
        flags=cv2.SOLVEPNP_IPPE,
    )

    candidates = []

    for rvec, tvec in zip(rvecs, tvecs):

        R, _ = cv2.Rodrigues(rvec)

        camera_position = (
            -R.T @ tvec
        ).reshape(3)

        depths = (
            R @ world_points.T
            + tvec.reshape(3, 1)
        )[2]

        if camera_position[2] <= 0:
            continue

        if np.any(depths <= 0):
            continue

        projected, _ = cv2.projectPoints(
            world_points,
            rvec,
            tvec,
            K,
            zero_distortion,
        )

        residuals = (
            image_points
            - projected.reshape(-1, 2)
        )

        rms = float(np.sqrt(np.mean(
            np.sum(residuals ** 2, axis=1)
        )))

        marker_checks = {}

        for marker_id in IDS:

            recovered = np.array([
                pixel_to_plane(p, K, R, tvec)
                for p in corrected[marker_id]
            ])

            sides = np.linalg.norm(
                recovered
                - np.roll(recovered, -1, axis=0),
                axis=1,
            )

            marker_checks[str(marker_id)] = {
                "sides_cm": sides.tolist(),
                "mean_side_cm": float(sides.mean()),
                "expected_side_cm": expected_side,
                "mean_absolute_side_error_cm": float(
                    np.mean(abs(sides - expected_side))
                ),
            }

        optical_axis = R.T @ np.array(
            [0.0, 0.0, 1.0]
        )

        tilt = float(np.degrees(np.arccos(
            np.clip(-optical_axis[2], -1, 1)
        )))

        H_world_to_image = K @ np.column_stack([
            R[:, 0],
            R[:, 1],
            tvec.reshape(3),
        ])

        H_image_to_world = np.linalg.inv(
            H_world_to_image
        )

        candidates.append({
            "rotation_vector": rvec.reshape(3).tolist(),
            "rotation_matrix": R.tolist(),
            "translation_vector_cm": (
                tvec.reshape(3).tolist()
            ),
            "camera_position_cm": (
                camera_position.tolist()
            ),
            "camera_height_cm": float(
                camera_position[2]
            ),
            "height_error_cm": float(abs(
                camera_position[2] - expected_height
            )),
            "tilt_from_vertical_deg": tilt,
            "reprojection_rms_px": rms,
            "marker_checks": marker_checks,
            "homography_world_to_image": (
                H_world_to_image.tolist()
            ),
            "homography_image_to_world": (
                H_image_to_world.tolist()
            ),
        })

    if not candidates:
        raise RuntimeError(
            "No physically admissible camera pose"
        )

    candidates.sort(
        key=lambda item: item["reprojection_rms_px"]
    )

    return {
        "admissible_candidates": len(candidates),
        "lowest_reprojection_candidate": candidates[0],
        "all_candidates": candidates,
    }


summary = {}

print("=" * 90)
print("V405.4.6 - EXTRINSIC CALIBRATION")
print("=" * 90)

for model in MODELS:

    intrinsics = json.loads(
        (INTRINSICS / f"{model}.json").read_text()
    )

    assert intrinsics["image_width"] == 4056
    assert intrinsics["image_height"] == 3040

    K = np.array(
        intrinsics["camera_matrix"],
        dtype=np.float64,
    )

    D = np.array(
        intrinsics["distortion_coefficients"],
        dtype=np.float64,
    )

    results = []

    print("\nMODEL:", model)

    print(
        f"{'CAPTURE':<12}"
        f"{'RMS PX':>10}"
        f"{'HEIGHT CM':>13}"
        f"{'HEIGHT ERR':>13}"
        f"{'TILT DEG':>12}"
        f"{'SIDE ERR CM':>14}"
    )

    for number in CAPTURE_IDS:

        name = f"capture_{number:02d}.json"

        data = json.loads(
            (CAPTURES / name).read_text()
        )

        result = calibrate_capture(data, K, D)

        result["capture"] = name

        results.append(result)

        best = result["lowest_reprojection_candidate"]

        side_error = float(np.mean([
            item["mean_absolute_side_error_cm"]
            for item in best["marker_checks"].values()
        ]))

        print(
            f"{number:<12}"
            f"{best['reprojection_rms_px']:>10.3f}"
            f"{best['camera_height_cm']:>13.3f}"
            f"{best['height_error_cm']:>13.3f}"
            f"{best['tilt_from_vertical_deg']:>12.3f}"
            f"{side_error:>14.3f}"
        )

    best_results = [
        item["lowest_reprojection_candidate"]
        for item in results
    ]

    positions = np.array([
        item["camera_position_cm"]
        for item in best_results
    ])

    heights = positions[:, 2]

    side_errors = [
        check["mean_absolute_side_error_cm"]
        for item in best_results
        for check in item["marker_checks"].values()
    ]

    metrics = {
        "mean_camera_position_cm": (
            positions.mean(axis=0).tolist()
        ),
        "camera_position_std_cm": (
            positions.std(axis=0).tolist()
        ),
        "mean_camera_height_cm": float(
            heights.mean()
        ),
        "mean_absolute_height_error_cm": float(
            np.mean(abs(heights - expected_height))
        ),
        "mean_reprojection_rms_px": float(
            np.mean([
                item["reprojection_rms_px"]
                for item in best_results
            ])
        ),
        "mean_marker_side_error_cm": float(
            np.mean(side_errors)
        ),
    }

    report = {
        "version": "V405.4.6",
        "model": model,
        "units": "cm",
        "status": "PRELIMINARY",
        "camera_matrix": K.tolist(),
        "distortion_coefficients": D.tolist(),
        "expected_camera_height_cm": expected_height,
        "metrics": metrics,
        "captures": results,
        "physical_validation_completed": False,
        "navigation_authorized": False,
    }

    save_json(
        OUTPUT / f"extrinsics_{model}.json",
        report,
    )

    summary[model] = metrics


save_json(
    OUTPUT / "extrinsics_comparison.json",
    summary,
)

print("\n" + "=" * 90)
print("FINAL COMPARISON")
print("=" * 90)

print(json.dumps(summary, indent=2))

print("\nRESULT: COMPUTATION COMPLETED")
print("PHYSICAL VALIDATION: PENDING")
print("NAVIGATION AUTHORIZED: FALSE")

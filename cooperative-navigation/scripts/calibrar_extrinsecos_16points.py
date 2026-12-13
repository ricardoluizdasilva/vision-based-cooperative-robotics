"""V405.4.8 - Extrinsic calibration using 16 ArUco corners."""

import json
import math
from itertools import permutations
from pathlib import Path

import cv2
import numpy as np


ROOT = Path(__file__).resolve().parents[1]

GEOMETRY = ROOT / "config/geometry_v405_100x130.json"

INTRINSICS = (
    ROOT / "calibration/intrinsics/results_expanded"
)

PREVIOUS = ROOT / "calibration/extrinsics"

CAPTURES = (
    ROOT / "evidencias/repetibilidade/EXP13/full"
)

OUTPUT = ROOT / "calibration/extrinsics_16points"

OUTPUT.mkdir(parents=True, exist_ok=True)

MODELS = ["A_radial_k1", "D_standard"]

IDS = [10, 11, 12, 13]

CAPTURE_IDS = [1, 3, 4, 5]

geometry = json.loads(GEOMETRY.read_text())

side = float(
    geometry["aruco"]["fixed_marker_coded_size_cm"]
)

expected_height = float(
    geometry["camera"]["height_cm"]
)

width = float(
    geometry["physical_arena"]["width_cm"]
)

length = float(
    geometry["physical_arena"]["length_cm"]
)

theta = math.atan2(length, width) - math.pi / 4

ANGLES = {
    10: theta,
    11: -theta,
    12: theta,
    13: -theta,
}


def save_json(path, data):
    path.write_text(
        json.dumps(data, indent=2, allow_nan=False),
        encoding="utf-8",
    )


def marker_world_corners(marker_id):

    center = np.array(
        geometry["aruco"]["fixed_markers"][
            str(marker_id)
        ],
        dtype=np.float64,
    )

    h = side / 2

    local = np.array([
        [-h, -h],
        [h, -h],
        [h, h],
        [-h, h],
    ], dtype=np.float64)

    angle = ANGLES[marker_id]

    rotation = np.array([
        [math.cos(angle), -math.sin(angle)],
        [math.sin(angle), math.cos(angle)],
    ])

    xy = local @ rotation.T + center[:2]

    return np.column_stack([
        xy,
        np.full(4, center[2]),
    ])


def project(world, rvec, tvec, K, D):

    pixels, _ = cv2.projectPoints(
        world,
        rvec,
        tvec,
        K,
        D,
    )

    return pixels.reshape(-1, 2)


def match_corners(observed, expected):

    options = list(permutations(range(4)))

    best_order = min(
        options,
        key=lambda order: np.sum(
            (
                observed[list(order)]
                - expected
            ) ** 2
        ),
    )

    return observed[list(best_order)]


def calculate_pose(world, image, K, D, rvec, tvec):

    success, rotation, translation = cv2.solvePnP(
        world,
        image,
        K,
        D,
        rvec.copy(),
        tvec.copy(),
        useExtrinsicGuess=True,
        flags=cv2.SOLVEPNP_ITERATIVE,
    )

    if not success:
        raise RuntimeError("Pose estimation failed")

    rotation, translation = cv2.solvePnPRefineLM(
        world,
        image,
        K,
        D,
        rotation,
        translation,
    )

    R, _ = cv2.Rodrigues(rotation)

    C = (-R.T @ translation).reshape(3)

    depths = (
        R @ world.T + translation
    )[2]

    if C[2] <= 0 or np.any(depths <= 0):
        raise RuntimeError("Invalid physical pose")

    predicted = project(
        world, rotation, translation, K, D
    )

    residuals = np.linalg.norm(
        image - predicted,
        axis=1,
    )

    axis = R.T @ np.array([0.0, 0.0, 1.0])

    tilt = math.degrees(
        math.acos(np.clip(-axis[2], -1, 1))
    )

    return {
        "rvec": rotation,
        "tvec": translation,
        "R": R,
        "C": C,
        "tilt_deg": tilt,
        "rms_px": float(
            np.sqrt(np.mean(residuals ** 2))
        ),
        "max_error_px": float(residuals.max()),
        "residuals_px": residuals,
    }


def plane_homography(K, R, tvec, height):

    third_column = (
        tvec.reshape(3) + height * R[:, 2]
    )

    H = K @ np.column_stack([
        R[:, 0],
        R[:, 1],
        third_column,
    ])

    return {
        "height_cm": height,
        "input_coordinates": "undistorted_pixels",
        "world_to_image": H.tolist(),
        "image_to_world": np.linalg.inv(H).tolist(),
    }


def serialize_pose(pose):
    return {
        "rotation_vector": pose["rvec"].reshape(3).tolist(),
        "translation_vector_cm": (
            pose["tvec"].reshape(3).tolist()
        ),
        "rotation_matrix": pose["R"].tolist(),
        "camera_position_cm": pose["C"].tolist(),
        "camera_height_cm": float(pose["C"][2]),
        "height_error_cm": float(
            abs(pose["C"][2] - expected_height)
        ),
        "tilt_deg": pose["tilt_deg"],
        "rms_px": pose["rms_px"],
        "max_error_px": pose["max_error_px"],
        "residuals_px": pose["residuals_px"].tolist(),
    }


world_by_marker = {
    i: marker_world_corners(i)
    for i in IDS
}

world = np.concatenate([
    world_by_marker[i] for i in IDS
])

save_json(
    OUTPUT / "world_corners_cm.json",
    {
        str(i): world_by_marker[i].tolist()
        for i in IDS
    },
)

print("=" * 90)
print("V405.4.8 - EXTRINSIC CALIBRATION - 16 POINTS")
print("=" * 90)

print("Marker side:", side, "cm")
print("Expected camera height:", expected_height, "cm")
print("Marker rotation:", math.degrees(theta), "deg")
print("World points:", len(world))

summary = {}

for model in MODELS:

    print("\n" + "=" * 70)
    print("MODEL:", model)
    print("=" * 70)

    intrinsics = json.loads(
        (INTRINSICS / f"{model}.json").read_text()
    )

    previous = json.loads(
        (
            PREVIOUS / f"extrinsics_{model}.json"
        ).read_text()
    )

    K = np.array(
        intrinsics["camera_matrix"],
        dtype=np.float64,
    )

    D = np.array(
        intrinsics["distortion_coefficients"],
        dtype=np.float64,
    )

    observations = []

    for number in CAPTURE_IDS:

        name = f"capture_{number:02d}.json"

        data = json.loads(
            (CAPTURES / name).read_text()
        )

        markers = {
            int(m["id"]): m
            for m in data["markers"]
        }

        aligned = []

        for marker_id in IDS:

            observed = np.array(
                markers[marker_id]["corners_px"],
                dtype=np.float64,
            )

            old_capture = next(
                item for item in previous["captures"]
                if item["capture"] == name
            )

            initial = (
                old_capture[
                    "lowest_reprojection_candidate"
                ]
            )

            rvec = np.array(
                initial["rotation_vector"],
                dtype=np.float64,
            ).reshape(3, 1)

            tvec = np.array(
                initial["translation_vector_cm"],
                dtype=np.float64,
            ).reshape(3, 1)

            expected = project(
                world_by_marker[marker_id],
                rvec,
                tvec,
                K,
                D,
            )

            aligned.append(
                match_corners(observed, expected)
            )

        observations.append(
            np.concatenate(aligned)
        )

    observations = np.array(observations)

    median_pixels = np.median(
        observations,
        axis=0,
    )

    initial = previous["captures"][0][
        "lowest_reprojection_candidate"
    ]

    rvec = np.array(
        initial["rotation_vector"],
        dtype=np.float64,
    ).reshape(3, 1)

    tvec = np.array(
        initial["translation_vector_cm"],
        dtype=np.float64,
    ).reshape(3, 1)

    capture_results = []

    print(
        f"{'CAPTURE':<12}"
        f"{'RMS PX':>12}"
        f"{'HEIGHT CM':>14}"
        f"{'HEIGHT ERR':>14}"
    )

    for number, image in zip(
        CAPTURE_IDS, observations
    ):

        pose = calculate_pose(
            world, image, K, D, rvec, tvec
        )

        result = serialize_pose(pose)

        result["capture"] = number

        capture_results.append(result)

        print(
            f"{number:<12}"
            f"{pose['rms_px']:>12.3f}"
            f"{pose['C'][2]:>14.3f}"
            f"{result['height_error_cm']:>14.3f}"
        )

    pose = calculate_pose(
        world, median_pixels, K, D, rvec, tvec
    )

    predicted = project(
        world,
        pose["rvec"],
        pose["tvec"],
        K,
        D,
    )

    print("\nMEDIAN OBSERVATIONS")

    print(
        "Camera position:",
        pose["C"].round(3),
    )

    print(
        "RMS:",
        round(pose["rms_px"], 3),
        "px",
    )

    marker_metrics = {}

    for index, marker_id in enumerate(IDS):

        sl = slice(index * 4, index * 4 + 4)

        observed = observations[:, sl, :]

        median = median_pixels[sl]

        dispersion = np.linalg.norm(
            observed - median,
            axis=2,
        )

        residuals = np.linalg.norm(
            predicted[sl] - median,
            axis=1,
        )

        marker_metrics[str(marker_id)] = {
            "mean_dispersion_px": float(
                dispersion.mean()
            ),
            "max_dispersion_px": float(
                dispersion.max()
            ),
            "reprojection_rms_px": float(
                np.sqrt(np.mean(residuals ** 2))
            ),
        }

        print(
            f"ID {marker_id} | "
            f"Dispersion: "
            f"{dispersion.mean():.3f} px | "
            f"RMS: "
            f"{np.sqrt(np.mean(residuals ** 2)):.3f} px"
        )

    homographies = {
        str(height): plane_homography(
            K,
            pose["R"],
            pose["tvec"],
            height,
        )
        for height in [0.0, 5.0, 20.0]
    }

    result = {
        "version": "V405.4.8",
        "model": model,
        "units": "cm",
        "status": "EXPERIMENTAL_CANDIDATE",
        "camera_matrix": K.tolist(),
        "distortion_coefficients": D.tolist(),
        "image_width": 4056,
        "image_height": 3040,
        "world_points_cm": world.tolist(),
        "median_image_points_px": (
            median_pixels.tolist()
        ),
        "observations_px": observations.tolist(),
        "capture_results": capture_results,
        "median_pose": serialize_pose(pose),
        "marker_metrics": marker_metrics,
        "homographies": homographies,
        "physical_validation_completed": False,
        "navigation_authorized": False,
    }

    save_json(
        OUTPUT / f"extrinsics_{model}.json",
        result,
    )

    summary[model] = {
        "camera_position_cm": pose["C"].tolist(),
        "camera_height_cm": float(pose["C"][2]),
        "height_error_cm": float(
            abs(pose["C"][2] - expected_height)
        ),
        "tilt_deg": pose["tilt_deg"],
        "rms_px": pose["rms_px"],
        "max_error_px": pose["max_error_px"],
        "marker_metrics": marker_metrics,
    }

save_json(
    OUTPUT / "comparison_16points.json",
    summary,
)

print("\n" + "=" * 90)
print("FINAL COMPARISON - 16 POINTS")
print("=" * 90)

print(json.dumps(summary, indent=2))

print("\nRESULT: COMPUTATION COMPLETED")
print("PHYSICAL VALIDATION: PENDING")
print("NAVIGATION AUTHORIZED: FALSE")

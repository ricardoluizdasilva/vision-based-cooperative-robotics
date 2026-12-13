"""V405.5 - Geometric robot localization."""

import argparse
import json
import math
from itertools import permutations
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]

parser = argparse.ArgumentParser()

parser.add_argument(
    "--detection",
    default=(
        "evidencias/capturas/"
        "V405_EXP14_dual_robot.json"
    ),
)

parser.add_argument("--camera-x", type=float)
parser.add_argument("--camera-y", type=float)

args = parser.parse_args()

if (args.camera_x is None) != (args.camera_y is None):
    parser.error("Provide both camera coordinates")

geometry = json.loads(
    (ROOT / "config/geometry_v405_100x130.json")
    .read_text()
)

detection = json.loads(
    (ROOT / args.detection).read_text()
)

assert detection["image_width_px"] == 4056
assert detection["image_height_px"] == 3040

markers = {
    int(m["id"]): np.array(
        m["corners_px"], dtype=np.float64
    )
    for m in detection["markers"]
}

if detection.get("duplicate_ids"):
    raise RuntimeError("Duplicated marker IDs")

fixed_ids = [
    i for i in [10, 11, 12, 13]
    if i in markers
]

assert len(fixed_ids) >= 3
assert 0 in markers and 1 in markers

HEIGHT = float(geometry["camera"]["height_cm"])

FOLDER = ROOT / "calibration/extrinsics_16points"

OUTPUT = ROOT / "evidencias/localizacao"
OUTPUT.mkdir(parents=True, exist_ok=True)

models = {
    "A_radial_k1": "A_radial_k1",
    "D_standard": "D_standard",
    "RAW": "D_standard",
}

robots = {
    0: ("Thymio", 5.0),
    1: ("Keyestudio", 20.0),
}


def transform(points, H):

    return cv2.perspectiveTransform(
        np.asarray(points, dtype=np.float64)
        .reshape(-1, 1, 2),
        H,
    ).reshape(-1, 2)


def center_of_marker(points):

    p = np.column_stack([
        points, np.ones(4)
    ])

    c = np.cross(
        np.cross(p[0], p[2]),
        np.cross(p[1], p[3]),
    )

    if abs(c[2]) < 1e-12:
        raise RuntimeError("Invalid marker center")

    return c[:2] / c[2]


def match_corners(observed, reference):

    # Remove translation before matching.
    a = observed - observed.mean(axis=0)
    b = reference - reference.mean(axis=0)

    order = min(
        permutations(range(4)),
        key=lambda p: np.sum(
            (a[list(p)] - b) ** 2
        ),
    )

    return observed[list(order)]


report = {
    "version": "V405.5",
    "image": args.detection,
    "fixed_markers_used": fixed_ids,
    "camera_height_cm": HEIGHT,
    "models": {},
    "physical_validation_completed": False,
    "navigation_authorized": False,
}

print("=" * 70)
print("V405.5 - GEOMETRIC ROBOT LOCALIZATION")
print("=" * 70)

print("Fixed references:", fixed_ids)
print("Correspondences:", 4 * len(fixed_ids))

for name, source in models.items():

    previous = json.loads(
        (FOLDER / f"extrinsics_{source}.json")
        .read_text()
    )

    K = np.array(
        previous["camera_matrix"],
        dtype=np.float64,
    )

    D = np.array(
        previous["distortion_coefficients"],
        dtype=np.float64,
    )

    old_pixels = np.array(
        previous["median_image_points_px"]
    )

    old_world = np.array(
        previous["world_points_cm"]
    )

    if args.camera_x is not None:

        C = np.array([
            args.camera_x,
            args.camera_y,
        ])

        camera_source = "physical_measurement"

    else:

        C = np.array(
            previous["median_pose"]
            ["camera_position_cm"][:2]
        )

        camera_source = "previous_pose_estimate"

    def correct(points, *, name=name, K=K, D=D):

        points = np.asarray(
            points, dtype=np.float64
        ).reshape(-1, 1, 2)

        if name == "RAW":
            return points.reshape(-1, 2)

        return cv2.undistortPoints(
            points, K, D, P=K
        ).reshape(-1, 2)

    image_points = []
    world_points = []

    for marker_id in fixed_ids:

        index = [10, 11, 12, 13].index(
            marker_id
        )

        sl = slice(index * 4, index * 4 + 4)

        observed = match_corners(
            markers[marker_id],
            old_pixels[sl],
        )

        image_points.extend(correct(observed))
        world_points.extend(old_world[sl, :2])

    image_points = np.array(image_points)
    world_points = np.array(world_points)

    # Homography from image pixels to arena cm.
    H, _ = cv2.findHomography(
        image_points,
        world_points,
        method=0,
    )

    if H is None or not np.all(np.isfinite(H)):
        raise RuntimeError("Invalid homography")

    reconstructed = transform(image_points, H)

    errors = np.linalg.norm(
        reconstructed - world_points,
        axis=1,
    )

    fit_rms = float(
        np.sqrt(np.mean(errors ** 2))
    )

    print("\n" + "=" * 70)
    print("MODEL:", name)
    print("=" * 70)

    print("Camera XY:", C.round(3))
    print("Camera XY source:", camera_source)
    print("Ground fit RMS:", round(fit_rms, 3), "cm")

    result = {
        "camera_xy_cm": C.tolist(),
        "camera_xy_source": camera_source,
        "homography_image_to_ground": H.tolist(),
        "reference_fit_rms_cm": fit_rms,
        "reference_max_error_cm": float(errors.max()),
        "robots": {},
    }

    for marker_id, (robot, height) in robots.items():

        corrected = correct(markers[marker_id])

        center_px = center_of_marker(corrected)

        ground_center = transform(
            [center_px], H
        )[0]

        ground_corners = transform(corrected, H)

        factor = 1.0 - height / HEIGHT

        position = C + factor * (
            ground_center - C
        )

        corners = C + factor * (
            ground_corners - C
        )

        direction = corners[1] - corners[0]

        angle = math.degrees(
            math.atan2(direction[1], direction[0])
        ) % 360.0

        sides = np.linalg.norm(
            corners - np.roll(corners, -1, axis=0),
            axis=1,
        )

        print(f"\n{robot} (ID {marker_id})")
        print("Ground projection:", ground_center.round(3))
        print("Corrected position:", position.round(3))
        print("Marker angle:", round(angle, 2), "deg")
        print("Recovered sides:", sides.round(3), "cm")

        result["robots"][str(marker_id)] = {
            "name": robot,
            "marker_height_cm": height,
            "height_correction_factor": factor,
            "ground_projection_cm": ground_center.tolist(),
            "marker_position_cm": position.tolist(),
            "marker_edge_angle_deg": angle,
            "marker_corners_cm": corners.tolist(),
            "recovered_marker_sides_cm": sides.tolist(),
            "inside_arena": bool(
                0 <= position[0] <= 100
                and 0 <= position[1] <= 130
            ),
        }

    report["models"][name] = result

output = OUTPUT / (
    Path(args.detection).stem
    + "_geometric_localization.json"
)

output.write_text(
    json.dumps(report, indent=2, allow_nan=False)
)

print("\n" + "=" * 70)
print("RESULT: LOCALIZATION COMPUTED")
print("PHYSICAL VALIDATION: PENDING")
print("NAVIGATION AUTHORIZED: FALSE")
print("Report:", output)

"""V405.8 - Continuous visual localization."""



def detect_half_refined(detector, gray):
    """Experimental multiresolution ArUco detection."""

    import cv2
    import numpy as np

    if gray.ndim != 2 or gray.shape != (3040, 4056):
        raise RuntimeError("UNEXPECTED_IMAGE_GEOMETRY")

    reduced = cv2.resize(
        gray,
        (2028, 1520),
        interpolation=cv2.INTER_AREA,
    )

    corners, ids, rejected = detector.detectMarkers(
        reduced
    )

    criteria = (
        cv2.TERM_CRITERIA_EPS
        + cv2.TERM_CRITERIA_MAX_ITER,
        30,
        0.01,
    )

    refined = []

    for corner in corners:

        restored = np.ascontiguousarray(
            (corner + 0.5) * 2.0 - 0.5,
            dtype=np.float32,
        )

        restored = cv2.cornerSubPix(
            gray,
            restored.reshape(-1, 1, 2),
            (5, 5),
            (-1, -1),
            criteria,
        ).reshape(1, 4, 2)

        refined.append(restored)

    rejected_full = [
        np.ascontiguousarray(
            (corner + 0.5) * 2.0 - 0.5,
            dtype=np.float32,
        )
        for corner in rejected
    ]

    return refined, ids, rejected_full



import argparse
import json
import math
import time
from itertools import permutations
from pathlib import Path

import cv2
import numpy as np
from picamera2 import Picamera2

ROOT = Path(__file__).resolve().parents[1]

parser = argparse.ArgumentParser()

parser.add_argument(
    "--frames",
    type=int,
    default=100,
)

args = parser.parse_args()

if args.frames < 1:
    parser.error("--frames must be positive")

WIDTH = 4056
HEIGHT = 3040

geometry = json.loads(
    (ROOT / "config/geometry_v405_100x130.json")
    .read_text()
)

calibration = json.loads(
    (
        ROOT
        / "calibration/extrinsics_16points"
        / "extrinsics_D_standard.json"
    ).read_text()
)

K = np.array(
    calibration["camera_matrix"],
    dtype=np.float64,
)

D = np.array(
    calibration["distortion_coefficients"],
    dtype=np.float64,
)

CAMERA_XY = np.array(
    calibration["median_pose"]
    ["camera_position_cm"][:2],
    dtype=np.float64,
)

CAMERA_HEIGHT = float(
    geometry["camera"]["height_cm"]
)

WORLD_CORNERS = np.array(
    calibration["world_points_cm"],
    dtype=np.float64,
)

REFERENCE_PIXELS = np.array(
    calibration["median_image_points_px"],
    dtype=np.float64,
)

kinematics = json.loads(
    (
        ROOT / "config/robots/kinematics_v421.json"
    ).read_text()
)

HEADING_OFFSETS = {
    int(marker_id): float(
        robot["heading_offset_deg"]
    )
    for marker_id, robot
    in kinematics["robots"].items()
}

FIXED_IDS = [10, 11, 12, 13]
ACTIVE_IDS = [10, 11, 12, 13]

BOOTSTRAP_FRAMES = 10
MAX_REFERENCE_DRIFT_CM = 2.0

bootstrap_observations = []
stable_homography = None
stable_reference_pixels = None
geometry_fault = False

ROBOTS = {
    int(rid): {
        "name": robot["name"],
        "height_cm": robot["marker_height_cm"],
        "marker_size_cm": robot["marker_size_cm"],
    }
    for rid, robot in kinematics["robots"].items()
}

RUNTIME = ROOT / "runtime"

EVIDENCE = (
    ROOT / "evidencias/localizacao/continuous_exp60c"
)

RUNTIME.mkdir(parents=True, exist_ok=True)
EVIDENCE.mkdir(parents=True, exist_ok=True)

STATE_FILE = RUNTIME / "robot_poses_exp60c.json"

SESSION = time.strftime("%Y%m%d_%H%M%S")

LOG_FILE = EVIDENCE / f"session_{SESSION}.jsonl"

dictionary = cv2.aruco.getPredefinedDictionary(
    cv2.aruco.DICT_4X4_50
)

parameters = cv2.aruco.DetectorParameters()

parameters.cornerRefinementMethod = (
    cv2.aruco.CORNER_REFINE_SUBPIX
)

detector = cv2.aruco.ArucoDetector(
    dictionary,
    parameters,
)


def publish(state):

    temporary = STATE_FILE.with_suffix(".tmp")

    temporary.write_text(
        json.dumps(
            state,
            indent=2,
            allow_nan=False,
        ),
        encoding="utf-8",
    )

    temporary.replace(STATE_FILE)


def invalid_state(reason, frame_id):

    return {
        "version": "V421.0-exp60c",
        "session": SESSION,
        "frame_id": frame_id,
        "timestamp_unix": time.time(),
        "timestamp_monotonic_ns": time.monotonic_ns(),
        "localization_valid": False,
        "reason": reason,
        "robots": {},
        "navigation_authorized": False,
    }


def undistort(points):

    points = np.asarray(
        points,
        dtype=np.float64,
    ).reshape(-1, 1, 2)

    return cv2.undistortPoints(
        points,
        K,
        D,
        P=K,
    ).reshape(-1, 2)


def transform(points, H):

    points = np.asarray(
        points,
        dtype=np.float64,
    ).reshape(-1, 1, 2)

    output = cv2.perspectiveTransform(
        points,
        H,
    ).reshape(-1, 2)

    if not np.all(np.isfinite(output)):
        raise RuntimeError("Invalid transformation")

    return output


def marker_center(points):

    homogeneous = np.column_stack([
        points,
        np.ones(4),
    ])

    center = np.cross(
        np.cross(homogeneous[0], homogeneous[2]),
        np.cross(homogeneous[1], homogeneous[3]),
    )

    if abs(center[2]) < 1e-12:
        raise RuntimeError("Invalid marker center")

    return center[:2] / center[2]


def match_corners(observed, reference):

    a = observed - observed.mean(axis=0)
    b = reference - reference.mean(axis=0)

    order = min(
        permutations(range(4)),
        key=lambda p: np.sum(
            (a[list(p)] - b) ** 2
        ),
    )

    return observed[list(order)]


def localize(frame, frame_id):

    global stable_homography
    global stable_reference_pixels
    global geometry_fault

    if geometry_fault:
        return invalid_state(
            "GEOMETRY_FAULT_LATCHED",
            frame_id,
        )

    gray = cv2.cvtColor(
        frame,
        cv2.COLOR_BGR2GRAY,
    )

    corners, ids, _ = detect_half_refined(detector, gray)

    if ids is None:
        return invalid_state(
            "NO_MARKERS", frame_id
        )

    identifiers = [
        int(i) for i in ids.reshape(-1)
    ]

    if len(identifiers) != len(set(identifiers)):
        return invalid_state(
            "DUPLICATE_IDS", frame_id
        )

    markers = {
        marker_id: np.asarray(
            corner,
            dtype=np.float64,
        ).reshape(4, 2)
        for marker_id, corner in zip(
            identifiers, corners
        )
    }

    fixed = [
        i for i in ACTIVE_IDS
        if i in markers
    ]

    if len(fixed) != len(ACTIVE_IDS):

        result = invalid_state(
            "INSUFFICIENT_REFERENCES",
            frame_id,
        )

        result["detected_ids"] = sorted(identifiers)

        result["fixed_references"] = sorted(fixed)

        result["missing_references"] = sorted(
            set(ACTIVE_IDS) - set(fixed)
        )

        result["missing_robots"] = sorted(
            set(ROBOTS) - set(identifiers)
        )

        return result

    if any(i not in markers for i in ROBOTS):

        result = invalid_state(
            "ROBOT_NOT_DETECTED",
            frame_id,
        )

        result["detected_ids"] = sorted(identifiers)

        result["fixed_references"] = sorted(fixed)

        result["missing_references"] = sorted(
            set(ACTIVE_IDS) - set(fixed)
        )

        result["missing_robots"] = sorted(
            set(ROBOTS) - set(identifiers)
        )

        return result

    image_points = []
    world_points = []

    for marker_id in fixed:

        index = FIXED_IDS.index(marker_id)

        sl = slice(index * 4, index * 4 + 4)

        ordered = match_corners(
            markers[marker_id],
            REFERENCE_PIXELS[sl],
        )

        image_points.extend(
            undistort(ordered)
        )

        world_points.extend(
            WORLD_CORNERS[sl, :2]
        )

    image_points = np.asarray(image_points)
    world_points = np.asarray(world_points)

    if stable_homography is None:

        bootstrap_observations.append(
            image_points.copy()
        )

        if len(bootstrap_observations) < BOOTSTRAP_FRAMES:
            return invalid_state(
                "HOMOGRAPHY_INITIALIZING",
                frame_id,
            )

        stable_reference_pixels = np.median(
            np.asarray(bootstrap_observations),
            axis=0,
        )

        candidate, _ = cv2.findHomography(
            stable_reference_pixels,
            world_points,
            method=0,
        )

        if (
            candidate is None
            or not np.all(np.isfinite(candidate))
            or np.linalg.matrix_rank(candidate) < 3
        ):
            geometry_fault = True
            return invalid_state(
                "INVALID_INITIAL_HOMOGRAPHY",
                frame_id,
            )

        stable_homography = candidate

        print(
            "Stable homography initialized",
            flush=True,
        )

    H = stable_homography

    current_reference_cm = transform(
        image_points, H
    )

    initial_reference_cm = transform(
        stable_reference_pixels, H
    )

    reference_drift = np.linalg.norm(
        current_reference_cm
        - initial_reference_cm,
        axis=1,
    )

    max_drift = float(reference_drift.max())

    if max_drift > MAX_REFERENCE_DRIFT_CM:

        geometry_fault = True

        state = invalid_state(
            "REFERENCE_GEOMETRY_CHANGED",
            frame_id,
        )

        state["reference_max_drift_cm"] = max_drift

        return state

    if (
        H is None
        or not np.all(np.isfinite(H))
        or np.linalg.matrix_rank(H) < 3
    ):
        return invalid_state(
            "INVALID_HOMOGRAPHY",
            frame_id,
        )

    reconstructed = transform(
        image_points, H
    )

    residuals = np.linalg.norm(
        reconstructed - world_points,
        axis=1,
    )

    rms = float(
        np.sqrt(np.mean(residuals ** 2))
    )

    robots = {}

    for marker_id, robot in ROBOTS.items():

        corrected = undistort(
            markers[marker_id]
        )

        center = marker_center(corrected)

        ground = transform([center], H)[0]

        ground_corners = transform(
            corrected, H
        )

        factor = (
            1.0
            - robot["height_cm"] / CAMERA_HEIGHT
        )

        position = CAMERA_XY + factor * (
            ground - CAMERA_XY
        )

        corners_cm = CAMERA_XY + factor * (
            ground_corners - CAMERA_XY
        )

        direction = (
            corners_cm[1] - corners_cm[0]
        )

        angle = math.degrees(
            math.atan2(
                direction[1],
                direction[0],
            )
        ) % 360.0

        sides = np.linalg.norm(
            corners_cm
            - np.roll(corners_cm, -1, axis=0),
            axis=1,
        )

        inside = bool(
            0 <= position[0] <= 100
            and 0 <= position[1] <= 130
        )

        robots[str(marker_id)] = {
            "name": robot["name"],
            "x_cm": float(position[0]),
            "y_cm": float(position[1]),
            "marker_edge_angle_deg": angle,
            "robot_heading_deg": (
                angle + HEADING_OFFSETS[marker_id]
            ) % 360.0,
            "heading_offset_deg": (
                HEADING_OFFSETS[marker_id]
            ),
            "position_reference": "marker_center",
            "heading_status": "PROVISIONAL",
            "marker_height_cm": (
                robot["height_cm"]
            ),
            "expected_marker_size_cm": (
                robot["marker_size_cm"]
            ),
            "recovered_marker_size_cm": float(
                sides.mean()
            ),
            "inside_arena": inside,
        }

    valid = all(
        item["inside_arena"]
        for item in robots.values()
    )

    return {
        "version": "V421.0-exp60c",
        "session": SESSION,
        "frame_id": frame_id,
        "timestamp_unix": time.time(),
        "timestamp_monotonic_ns": time.monotonic_ns(),
        "model": "D_standard",
        "detected_ids": sorted(identifiers),
        "fixed_references": fixed,
        "reference_rms_cm": rms,
        "reference_max_drift_cm": max_drift,
        "homography_mode": "FIXED_SESSION",
        "excluded_reference_ids": [],
        "geometry_experimental": True,
        "geometry_source": "geometry_v405_100x130.json",
        "physical_position_validated": False,
        "simulation_only": True,
        "localization_valid": valid,
        "reason": (
            "ESTIMATE_AVAILABLE"
            if valid else "OUTSIDE_ARENA"
        ),
        "robots": robots,
        "orientation_validated": False,
        "navigation_authorized": False,
    }


camera = None
started = False
records = []
frame_id = 0

publish(invalid_state("STARTING", 0))

try:

    camera = Picamera2()

    modes = [
        mode for mode in camera.sensor_modes
        if tuple(mode["size"]) == (WIDTH, HEIGHT)
    ]

    if not modes:
        raise RuntimeError(
            "Full-resolution sensor mode unavailable"
        )

    mode = modes[0]

    config = camera.create_video_configuration(
        main={
            "size": (WIDTH, HEIGHT),
            "format": "RGB888",
        },
        sensor={
            "output_size": mode["size"],
            "bit_depth": mode["bit_depth"],
        },
        controls={
            "FrameRate": 10.0,
        },
        buffer_count=3,
        queue=False,
        display=None,
    )

    camera.configure(config)

    print("Camera configuration:")
    print(camera.camera_configuration())

    camera.start()
    started = True

    time.sleep(2)

    print("\n" + "=" * 70)
    print("V421 EXP60C - EXPERIMENTAL LOCALIZATION")
    print("=" * 70)

    print("OpenCV:", cv2.__version__)
    print("Resolution:", WIDTH, "x", HEIGHT)
    print("Frames:", args.frames)
    print("Model: D_standard")
    print("Motor control: DISABLED")

    session_start = time.monotonic()

    with LOG_FILE.open("w") as log:

        for frame_id in range(1, args.frames + 1):

            start = time.monotonic()

            request = camera.capture_request()

            try:
                frame = request.make_array("main")
                metadata = request.get_metadata()
            finally:
                request.release()

            acquired = time.monotonic()

            if frame.shape[:2] != (HEIGHT, WIDTH):
                raise RuntimeError(
                    "Unexpected frame resolution"
                )

            try:
                state = localize(frame, frame_id)

            except (RuntimeError, cv2.error) as error:

                state = invalid_state(
                    str(error),
                    frame_id,
                )

            state["sensor_timestamp_ns"] = int(
                metadata.get("SensorTimestamp", 0)
            )

            state["scaler_crop"] = list(
                metadata.get("ScalerCrop", [])
            )

            state["capture_ms"] = (
                acquired - start
            ) * 1000

            state["processing_ms"] = (
                time.monotonic() - acquired
            ) * 1000

            state["cycle_ms"] = (
                time.monotonic() - start
            ) * 1000

            publish(state)

            log.write(
                json.dumps(
                    state,
                    allow_nan=False,
                ) + "\n"
            )

            log.flush()

            records.append(state)

            if state["localization_valid"]:

                t = state["robots"]["0"]
                k = state["robots"]["1"]

                print(
                    f"Frame {frame_id:03d} | "
                    f"T=({t['x_cm']:.2f},"
                    f"{t['y_cm']:.2f}) | "
                    f"K=({k['x_cm']:.2f},"
                    f"{k['y_cm']:.2f}) | "
                    f"T_heading={t['robot_heading_deg']:.2f} | "
                    f"K_heading={k['robot_heading_deg']:.2f} | "
                    f"RMS={state['reference_rms_cm']:.3f} | "
                    f"{state['cycle_ms']:.1f} ms",
                    flush=True,
                )

            else:

                print(
                    f"Frame {frame_id:03d} | "
                    f"INVALID | {state['reason']}",
                    flush=True,
                )

    elapsed = time.monotonic() - session_start

    accepted = [
        item for item in records
        if item["localization_valid"]
    ]

    summary = {
        "version": "V421.0-exp60c",
        "session": SESSION,
        "total_frames": len(records),
        "valid_frames": len(accepted),
        "invalid_frames": (
            len(records) - len(accepted)
        ),
        "valid_rate_percent": (
            100 * len(accepted) / len(records)
        ),
        "effective_fps": len(records) / elapsed,
        "mean_cycle_ms": float(np.mean([
            item["cycle_ms"]
            for item in records
        ])),
        "robots": {},
        "navigation_authorized": False,
    }

    for marker_id in ["0", "1"]:

        positions = np.array([
            [
                item["robots"][marker_id]["x_cm"],
                item["robots"][marker_id]["y_cm"],
            ]
            for item in accepted
        ])

        if len(positions):

            summary["robots"][marker_id] = {
                "mean_position_cm": (
                    positions.mean(axis=0).tolist()
                ),
                "std_position_cm": (
                    positions.std(axis=0).tolist()
                ),
                "min_position_cm": (
                    positions.min(axis=0).tolist()
                ),
                "max_position_cm": (
                    positions.max(axis=0).tolist()
                ),
            }

    output = (
        EVIDENCE / f"summary_{SESSION}.json"
    )

    output.write_text(
        json.dumps(summary, indent=2)
    )

    print("\n" + "=" * 70)
    print("SESSION SUMMARY")
    print("=" * 70)

    print(json.dumps(summary, indent=2))

    print("\nReport:", output)

except KeyboardInterrupt:

    print("\nSession interrupted.")

finally:

    publish(
        invalid_state(
            "LOCALIZATION_STOPPED",
            frame_id,
        )
    )

    if camera is not None:

        if started:
            camera.stop()

        camera.close()

    print("NAVIGATION AUTHORIZED: FALSE")

"""V421.0.2 experimental continuous metric localization.

No physical actuation or navigation authorization.
"""

import argparse
import json
import math
import signal
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
from picamera2 import Picamera2

ROOT = Path(__file__).resolve().parents[1]

CONFIG = json.loads(
    (
        ROOT
        / "config/robots/kinematics_v421_corrected.json"
    ).read_text()
)

GEOMETRY = json.loads(
    (
        ROOT
        / "config/geometry_v421_corrected_100x130.json"
    ).read_text()
)

REFERENCE_IDS = (10, 11, 12, 13)
REQUIRED_IDS = {0, 1, *REFERENCE_IDS}

WORLD = np.asarray([
    GEOMETRY["aruco"]["fixed_markers"][str(rid)][:2]
    for rid in REFERENCE_IDS
], dtype=np.float64)

HEIGHTS = {0: 5.0, 1: 19.45}
SIZES = {0: 10.0, 1: 10.5}

CAMERA_HEIGHT = 105.0

CAMERA_XY = np.asarray([
    50.0,
    -50.930246416,
])

MAX_SENSOR_AGE_MS = 500.0

OUTPUT = ROOT / "runtime/robot_poses_experimental_v42105.json"

OUTPUT.parent.mkdir(
    parents=True,
    exist_ok=True,
)

running = True


def boottime_ns():

    return time.clock_gettime_ns(
        time.CLOCK_BOOTTIME
    )


def terminate(signum, frame):

    global running

    running = False


def require(condition, reason):

    if not condition:
        raise RuntimeError(reason)


def center(corners):

    p = np.column_stack([
        corners,
        np.ones(4),
    ])

    c = np.cross(
        np.cross(p[0], p[2]),
        np.cross(p[1], p[3]),
    )

    require(
        abs(c[2]) > 1e-12,
        "INVALID_MARKER_CENTER",
    )

    return c[:2] / c[2]


def atomic_write(state):

    temporary = OUTPUT.with_suffix(".tmp")

    temporary.write_text(
        json.dumps(
            state,
            indent=2,
            allow_nan=False,
        ) + "\n"
    )

    temporary.replace(OUTPUT)


def make_detector():

    dictionary = (
        cv2.aruco.getPredefinedDictionary(
            cv2.aruco.DICT_4X4_50
        )
    )

    parameters = cv2.aruco.DetectorParameters()

    parameters.cornerRefinementMethod = (
        cv2.aruco.CORNER_REFINE_SUBPIX
    )

    return cv2.aruco.ArucoDetector(
        dictionary,
        parameters,
    )


def detect(image, detector):

    gray = cv2.cvtColor(
        image,
        cv2.COLOR_RGB2GRAY,
    )

    small = cv2.resize(
        gray,
        None,
        fx=0.5,
        fy=0.5,
        interpolation=cv2.INTER_AREA,
    )

    corners, ids, _ = detector.detectMarkers(
        small
    )

    if ids is None:
        return {}

    result = {}

    for rid, points in zip(
        ids.ravel(), corners
    ):

        rid = int(rid)

        if rid not in REQUIRED_IDS:
            continue

        require(
            rid not in result,
            "DUPLICATE_MARKER_ID",
        )

        points = (
            points.reshape(4, 2)
            .astype(np.float32) * 2.0
        )

        cv2.cornerSubPix(
            gray,
            points,
            (5, 5),
            (-1, -1),
            (
                cv2.TERM_CRITERIA_EPS
                | cv2.TERM_CRITERIA_MAX_ITER,
                30,
                0.01,
            ),
        )

        result[rid] = points.astype(
            np.float64
        )

    return result


def estimate(markers):

    require(
        REQUIRED_IDS.issubset(markers),
        "REQUIRED_MARKER_MISSING",
    )

    reference_centers = np.asarray([
        center(markers[rid])
        for rid in REFERENCE_IDS
    ])

    require(
        cv2.isContourConvex(
            reference_centers.astype(
                np.float32
            )
        ),
        "INVALID_REFERENCE_LAYOUT",
    )

    H, _ = cv2.findHomography(
        reference_centers,
        WORLD,
        method=0,
    )

    require(
        H is not None
        and np.isfinite(H).all(),
        "INVALID_HOMOGRAPHY",
    )

    require(
        np.linalg.matrix_rank(H) == 3,
        "SINGULAR_HOMOGRAPHY",
    )

    all_pixels = np.vstack([
        markers[rid]
        for rid in REQUIRED_IDS
    ])

    denominators = (
        np.column_stack([
            all_pixels,
            np.ones(len(all_pixels)),
        ]) @ H[2]
    )

    require(
        np.all(denominators > 0)
        or np.all(denominators < 0),
        "PROJECTIVE_POLE",
    )

    robots = {}
    references = {}

    for rid in REFERENCE_IDS:

        projected = cv2.perspectiveTransform(
            markers[rid].reshape(-1, 1, 2),
            H,
        ).reshape(4, 2)

        sides = np.linalg.norm(
            projected
            - np.roll(projected, -1, axis=0),
            axis=1,
        )

        references[str(rid)] = {
            "mean_size_cm": float(
                sides.mean()
            ),
            "size_max_error_percent": float(
                np.max(
                    np.abs(
                        100 * (sides / 10.0 - 1)
                    )
                )
            ),
        }

    for rid in (0, 1):

        ground = cv2.perspectiveTransform(
            markers[rid].reshape(-1, 1, 2),
            H,
        ).reshape(4, 2)

        factor = (
            1.0 - HEIGHTS[rid] / CAMERA_HEIGHT
        )

        plane = CAMERA_XY + factor * (
            ground - CAMERA_XY
        )

        position = center(plane)

        direction = plane[1] - plane[0]

        heading = (
            math.degrees(
                math.atan2(
                    direction[1],
                    direction[0],
                )
            )
            + CONFIG["robots"][str(rid)][
                "heading_offset_deg"
            ]
        ) % 360

        sides = np.linalg.norm(
            plane
            - np.roll(plane, -1, axis=0),
            axis=1,
        )

        x, y = map(float, position)

        require(
            all(map(math.isfinite, (x, y, heading))),
            "NONFINITE_ROBOT_POSE",
        )

        robots[str(rid)] = {
            "x_cm": x,
            "y_cm": y,
            "robot_heading_deg": heading,
            "marker_height_cm": HEIGHTS[rid],
            "marker_size_cm": SIZES[rid],
            "marker_sides_cm": [
                float(value) for value in sides
            ],
            "observed_marker_size_cm": float(
                sides.mean()
            ),
            "marker_size_max_error_percent": float(
                np.max(
                    np.abs(
                        100 * (
                            sides / SIZES[rid] - 1
                        )
                    )
                )
            ),
            "inside_arena": bool(
                0 <= x <= 100
                and 0 <= y <= 130
            ),
            "position_reference": "marker_center",
        }

    return robots, references, H


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--frames",
        type=int,
        default=100,
    )

    args = parser.parse_args()

    require(
        args.frames > 0,
        "INVALID_FRAME_LIMIT",
    )

    signal.signal(signal.SIGINT, terminate)
    signal.signal(signal.SIGTERM, terminate)

    session = datetime.now().strftime(
        "%Y%m%d_%H%M%S_%f"
    )

    folder = (
        ROOT
        / "evidencias/localizacao"
        / "continuous_operational"
    )

    folder.mkdir(
        parents=True,
        exist_ok=True,
    )

    log = folder / f"session_{session}.jsonl"

    detector = make_detector()

    camera = Picamera2()

    config = camera.create_video_configuration(
        main={
            "size": (4056, 3040),
            "format": "RGB888",
        },
        controls={
            "FrameRate": 10.0,
        },
        queue=False,
    )

    camera.configure(config)

    valid_count = 0
    invalid_count = 0
    ages = []
    frame_id = 0
    last_sensor_timestamp = 0

    def base_state():

        return {
            "version": "V421.0.2-experimental",
            "model": "GROUND_RAW_DYNAMIC",
            "session": session,
            "frame_id": frame_id,
            "timestamp_monotonic_ns": (
                time.monotonic_ns()
            ),
            "geometry_experimental": True,
            "physical_position_validated": False,
            "orientation_validated": False,
            "navigation_authorized": False,
            "physical_commands_sent": 0,
        }

    atomic_write({
        **base_state(),
        "localization_valid": False,
        "reason": "STARTING",
    })

    started = False

    try:

        camera.start()
        started = True

        time.sleep(2)

        with log.open("x") as stream:

            while running and frame_id < args.frames:

                frame_id += 1

                state = base_state()

                try:

                    request = camera.capture_request()

                    try:

                        metadata = request.get_metadata()

                        sensor_timestamp = int(
                            metadata["SensorTimestamp"]
                        )

                        image = request.make_array("main")

                    finally:

                        request.release()

                    require(
                        sensor_timestamp
                        > last_sensor_timestamp,
                        "SENSOR_TIMESTAMP_REGRESSION",
                    )

                    last_sensor_timestamp = (
                        sensor_timestamp
                    )

                    markers = detect(
                        image,
                        detector,
                    )

                    robots, references, H = estimate(
                        markers
                    )

                    age_ms = (
                        boottime_ns()
                        - sensor_timestamp
                    ) / 1e6

                    require(
                        0 <= age_ms <= MAX_SENSOR_AGE_MS,
                        "STALE_SENSOR_FRAME",
                    )

                    require(
                        all(
                            r["inside_arena"]
                            for r in robots.values()
                        ),
                        "ROBOT_OUTSIDE_ARENA",
                    )

                    state.update({
                        "timestamp_monotonic_ns":
                            time.monotonic_ns(),
                        "sensor_timestamp_ns":
                            sensor_timestamp,
                        "sensor_age_ms": age_ms,
                        "localization_valid": True,
                        "fixed_references":
                            list(REFERENCE_IDS),
                        "robots": robots,
                        "reference_metrics":
                            references,
                        "homography_image_to_ground":
                            H.tolist(),
                        "reason":
                            "EXPERIMENTAL_ESTIMATE_AVAILABLE",
                    })

                    valid_count += 1
                    ages.append(age_ms)

                # Fail closed: invalidate perception on any processing error.
                except Exception as error:  # noqa: BLE001

                    state.update({
                        "localization_valid": False,
                        "reason": str(error),
                    })

                    invalid_count += 1

                atomic_write(state)

                stream.write(
                    json.dumps(
                        state,
                        allow_nan=False,
                    ) + "\n"
                )

                stream.flush()

                if frame_id == 1 or frame_id % 10 == 0:

                    print(
                        "FRAME:", frame_id,
                        "VALID:",
                        state["localization_valid"],
                    )

                    if state["localization_valid"]:

                        for rid, pose in (
                            state["robots"].items()
                        ):

                            print(
                                "ROBOT:", rid,
                                "X:", round(pose["x_cm"], 3),
                                "Y:", round(pose["y_cm"], 3),
                                "HEADING:", round(
                                    pose["robot_heading_deg"],
                                    3,
                                ),
                                "SIZE ERROR %:", round(
                                    pose[
                                        "marker_size_max_error_percent"
                                    ],
                                    3,
                                ),
                            )

                        print(
                            "SENSOR AGE MS:",
                            round(age_ms, 3),
                        )

                    else:

                        print("REASON:", state["reason"])

    finally:

        atomic_write({
            **base_state(),
            "localization_valid": False,
            "reason": "LOCALIZATION_STOPPED",
        })

        try:
            if started:
                camera.stop()
        finally:
            camera.close()

    print("\n========== LOCALIZATION SUMMARY ==========")

    print("SESSION:", session)
    print("VALID FRAMES:", valid_count)
    print("INVALID FRAMES:", invalid_count)

    if ages:

        print(
            "SENSOR AGE MEDIAN MS:",
            round(float(np.median(ages)), 3),
        )

        print(
            "SENSOR AGE MAX MS:",
            round(max(ages), 3),
        )

    print("LOG:", log)
    print("RUNTIME:", OUTPUT)
    print("PHYSICAL COMMANDS SENT: 0")
    print("NAVIGATION AUTHORIZED: FALSE")

    print(
        "RESULT:",
        "PASS" if (
            valid_count == args.frames
            and invalid_count == 0
        ) else "FAIL",
    )


if __name__ == "__main__":
    main()

"""V421 rapid stationary metric validation."""

import json
import math
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
from picamera2 import Picamera2

FOLDER = Path("evidencias/seguranca/metricas")

JOINT = json.loads(
    (
        FOLDER
        / "V421_EXP60E_CORRECTED_JOINT_GEOMETRY_20261209_145014_131663.json"
    ).read_text()
)

KINEMATICS = json.loads(
    Path(
        "config/robots/kinematics_v421_corrected.json"
    ).read_text()
)

IDS = [10, 11, 12, 13]

WORLD = np.array([
    [-7.5, -7.0],
    [107.5, -7.0],
    [107.5, 137.0],
    [-7.5, 137.0],
], dtype=float)

HEIGHTS = {0: 5.0, 1: 19.8}
SIZES = {0: 10.0, 1: 10.5}

MODELS = {
    "GROUND_RAW": (
        None,
        None,
        np.array([50.0, -50.930246416]),
    ),
}

for name in ("RADIAL_K1", "RADIAL_K1_K2"):
    model = JOINT["models"][name]
    MODELS[name] = (
        np.array(model["camera_matrix"]),
        np.array(model["distortion_coefficients"]),
        np.array(model["camera_position_cm"][:2]),
    )

PLAN = [
    ("C01", (25, 30), (75, 30), 90),
    ("C02", (25, 47), (75, 46), 90),
    ("C03", (25, 65), (75, 63), 90),
]

STAMP = datetime.now().strftime("%Y%m%d_%H%M%S_%f")

IMAGE_DIR = Path(
    f"evidencias/localizacao/EXP60F_corridor_{STAMP}"
)

IMAGE_DIR.mkdir(parents=True, exist_ok=False)

REPORT = FOLDER / (
    f"V421_EXP60F_CORRIDOR_VALIDATION_{STAMP}.json"
)

dictionary = cv2.aruco.getPredefinedDictionary(
    cv2.aruco.DICT_4X4_50
)

parameters = cv2.aruco.DetectorParameters()
parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX

detector = cv2.aruco.ArucoDetector(
    dictionary, parameters
)


def center(corners):
    p = np.column_stack([corners, np.ones(4)])
    c = np.cross(
        np.cross(p[0], p[2]),
        np.cross(p[1], p[3]),
    )
    if abs(c[2]) < 1e-12:
        raise RuntimeError("INVALID_MARKER_CENTER")
    return c[:2] / c[2]


def detect(image):
    gray = cv2.cvtColor(image, cv2.COLOR_RGB2GRAY)
    corners, ids, _ = detector.detectMarkers(gray)

    if ids is None:
        return {}

    return {
        int(rid): points.reshape(4, 2).astype(float)
        for rid, points in zip(ids.ravel(), corners)
    }


def estimate(markers, model):
    K, D, camera_xy = model

    if K is not None:
        markers = {
            rid: cv2.undistortPoints(
                corners.reshape(-1, 1, 2),
                K,
                D,
                P=K,
            ).reshape(4, 2)
            for rid, corners in markers.items()
        }

    centers = np.array([
        center(markers[rid])
        for rid in IDS
    ])

    if not cv2.isContourConvex(
        centers.astype(np.float32)
    ):
        raise RuntimeError("INVALID_REFERENCE_LAYOUT")

    H, _ = cv2.findHomography(
        centers, WORLD, method=0
    )

    if H is None or not np.isfinite(H).all():
        raise RuntimeError("INVALID_HOMOGRAPHY")

    if np.linalg.matrix_rank(H) != 3:
        raise RuntimeError("SINGULAR_HOMOGRAPHY")

    pixels = np.vstack(list(markers.values()))

    denominators = (
        np.column_stack([
            pixels,
            np.ones(len(pixels)),
        ]) @ H[2]
    )

    if not (
        np.all(denominators > 0)
        or np.all(denominators < 0)
    ):
        raise RuntimeError("PROJECTIVE_POLE")

    results = {}

    for rid in (0, 1):

        ground = cv2.perspectiveTransform(
            markers[rid].reshape(-1, 1, 2),
            H,
        ).reshape(4, 2)

        factor = 1 - HEIGHTS[rid] / 105.0

        plane = camera_xy + factor * (
            ground - camera_xy
        )

        position = center(plane)

        direction = plane[1] - plane[0]

        heading = (
            math.degrees(math.atan2(
                direction[1],
                direction[0],
            ))
            + KINEMATICS["robots"][str(rid)][
                "heading_offset_deg"
            ]
        ) % 360

        sides = np.linalg.norm(
            plane - np.roll(plane, -1, axis=0),
            axis=1,
        )

        results[str(rid)] = {
            "position_cm": position.tolist(),
            "heading_deg": heading,
            "marker_sides_cm": sides.tolist(),
            "mean_size_cm": float(sides.mean()),
            "maximum_size_error_percent": float(
                np.max(
                    np.abs(
                        100 * (sides / SIZES[rid] - 1)
                    )
                )
            ),
        }

    return results


def measured_pose(name, nominal, heading):
    while True:
        prompt = (
            f"{name}: introduza X Y HEADING "
            f"[nominal: {nominal[0]} "
            f"{nominal[1]} {heading}]: "
        )

        try:
            values = [
                float(x.replace(",", "."))
                for x in input(prompt).split()
            ]

            if len(values) != 3:
                raise ValueError

            x, y, angle = values

            if not all(map(math.isfinite, values)):
                raise ValueError

            if not (
                0 <= x <= 100
                and 0 <= y <= 130
                and 0 <= angle < 360
            ):
                raise ValueError

            return values

        except ValueError:
            print("Introduza tres valores validos.")


report = {
    "experiment": "EXP60F_CORRIDOR_VALIDATION",
    "version": "V421.0-experimental",
    "physical_commands_sent": 0,
    "navigation_authorized": False,
    "geometry_validated": False,
    "acquisitions": [],
    "summary": {},
    "result": "INCOMPLETE",
}


def save():
    temporary = REPORT.with_suffix(".tmp")

    temporary.write_text(
        json.dumps(
            report,
            indent=2,
            allow_nan=False,
        ) + "\n"
    )

    temporary.replace(REPORT)


save()

camera = Picamera2()

config = camera.create_video_configuration(
    main={
        "size": (4056, 3040),
        "format": "RGB888",
    },
    controls={"FrameRate": 10.0},
    queue=False,
)

camera.configure(config)
camera.start()

try:

    time.sleep(2)

    for label, t_nominal, k_nominal, angle in PLAN:

        print("\n" + "=" * 65)
        print("ACQUISITION:", label)
        print("THYMIO:", t_nominal)
        print("KEYESTUDIO:", k_nominal)
        print("HEADING:", angle)
        print("=" * 65)

        expected = {
            "0": measured_pose(
                "THYMIO", t_nominal, angle
            ),
            "1": measured_pose(
                "KEYESTUDIO", k_nominal, angle
            ),
        }

        input(
            "Robos imoveis e motores desativados. "
            "Prima ENTER para capturar."
        )

        capture_boundary_ns = time.clock_gettime_ns(
            time.CLOCK_BOOTTIME
        )

        last_sensor_ns = capture_boundary_ns
        frames = []

        for attempt in range(30):

            request = camera.capture_request()

            try:
                metadata = request.get_metadata()
                sensor_ns = int(metadata["SensorTimestamp"])
                image = request.make_array("main")
            finally:
                request.release()

            now_ns = time.clock_gettime_ns(
                time.CLOCK_BOOTTIME
            )

            age_ms = (now_ns - sensor_ns) / 1e6

            if (
                sensor_ns <= capture_boundary_ns
                or sensor_ns <= last_sensor_ns
                or not 0 <= age_ms <= 500
            ):
                print("REJECTED: OLD SENSOR FRAME")
                continue

            last_sensor_ns = sensor_ns

            print(
                "FRESH SENSOR FRAME:",
                sensor_ns,
                "AGE MS:",
                round(age_ms, 3),
            )

            markers = detect(image)

            if not {0, 1, *IDS}.issubset(markers):
                print(
                    "MISSING MARKERS:",
                    sorted(
                        {0, 1, *IDS} - set(markers)
                    ),
                )
                continue

            try:
                predictions = {
                    name: estimate(markers, model)
                    for name, model in MODELS.items()
                }
            except RuntimeError as error:
                print("REJECTED:", error)
                continue

            for robots in predictions.values():

                for rid, result in robots.items():

                    truth = expected[rid]

                    result["position_error_cm"] = math.dist(
                        result["position_cm"],
                        truth[:2],
                    )

                    result["heading_error_deg"] = abs(
                        (
                            result["heading_deg"]
                            - truth[2] + 180
                        ) % 360 - 180
                    )

            filename = IMAGE_DIR / (
                f"{label}_{len(frames)+1}.jpg"
            )

            if not cv2.imwrite(
                str(filename),
                cv2.cvtColor(
                    image, cv2.COLOR_RGB2BGR
                ),
            ):
                raise RuntimeError("IMAGE_WRITE_FAILED")

            frames.append({
                "image": str(filename),
                "sensor_timestamp_ns": sensor_ns,
                "capture_boundary_ns": capture_boundary_ns,
                "sensor_age_at_capture_ms": age_ms,
                "marker_corners_px": {
                    str(rid): corners.tolist()
                    for rid, corners in markers.items()
                },
                "models": predictions,
            })

            print(
                "CAPTURE:",
                len(frames),
                "/ 3",
            )

            if len(frames) == 3:
                break

        if len(frames) != 3:
            raise RuntimeError(
                "INSUFFICIENT_VALID_FRAMES"
            )

        report["acquisitions"].append({
            "acquisition": label,
            "expected_poses": expected,
            "frames": frames,
        })

        save()

        for name in MODELS:

            print("\nMODEL:", name)

            for rid in ("0", "1"):

                observations = [
                    frame["models"][name][rid]
                    for frame in frames
                ]

                errors = [
                    item["position_error_cm"]
                    for item in observations
                ]

                print(
                    "ROBOT:", rid,
                    "POSITION:",
                    np.mean([
                        item["position_cm"]
                        for item in observations
                    ], axis=0).round(3).tolist(),
                    "RMSE:",
                    round(
                        float(
                            np.sqrt(
                                np.mean(np.square(errors))
                            )
                        ),
                        3,
                    ),
                    "HEADING MAX:",
                    round(max(
                        item["heading_error_deg"]
                        for item in observations
                    ), 3),
                )

    for name in MODELS:

        report["summary"][name] = {}

        for rid in ("0", "1"):

            observations = [
                frame["models"][name][rid]
                for acquisition in report["acquisitions"]
                for frame in acquisition["frames"]
            ]

            errors = [
                item["position_error_cm"]
                for item in observations
            ]

            metrics = {
                "position_rmse_cm": float(
                    np.sqrt(
                        np.mean(np.square(errors))
                    )
                ),
                "position_max_cm": max(errors),
                "heading_max_error_deg": max(
                    item["heading_error_deg"]
                    for item in observations
                ),
                "maximum_size_error_percent": max(
                    item["maximum_size_error_percent"]
                    for item in observations
                ),
            }

            metrics["pass"] = (
                metrics["position_rmse_cm"] <= 1
                and metrics["position_max_cm"] <= 2
                and metrics["heading_max_error_deg"] <= 5
                and metrics["maximum_size_error_percent"] <= 5
            )

            report["summary"][name][rid] = metrics

    report["result"] = "COMPLETE"

    print("\n========== FINAL SUMMARY ==========")

    print(json.dumps(
        report["summary"],
        indent=2,
    ))

finally:

    camera.stop()
    camera.close()

    save()

    print("REPORT:", REPORT)
    print("PHYSICAL COMMANDS SENT: 0")
    print("NAVIGATION AUTHORIZED: FALSE")
    print("RESULT:", report["result"])

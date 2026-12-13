"""M4 live positioning assistant. No actuator or network access."""

import json
import math
import time
from pathlib import Path

import numpy as np
from picamera2 import Picamera2

from observar_m4_v422 import (
    detector,
    record_markers,
    estimate_frame,
    SIZE,
    CROP,
)

from recuperar_calibracao_v422 import recover
from src.navigation.localization_v422 import FrozenLocalization

ROOT = Path(__file__).resolve().parents[1]

NOMINAL = {
    "0": (24.0, 27.0),
    "1": (72.0, 39.0),
}

NAMES = {
    "0": "THYMIO",
    "1": "KEYESTUDIO",
}

LIMITS = {"0": 6.0, "1": 8.0}


def main():

    loc = FrozenLocalization.load(ROOT)

    geo = json.loads(
        (ROOT / "config/geometry_v422_100x130.json").read_text()
    )

    world = np.array([
        geo["aruco"]["fixed_markers"][str(i)][:2]
        for i in (10, 11, 12, 13)
    ], dtype=np.float32)

    camera = np.array([50, -45, 105], dtype=float)

    det = detector()
    cam = Picamera2()
    started = False

    def capture():

        req = cam.capture_request()

        try:
            md = req.get_metadata()
            image = req.make_array("main").copy()
        finally:
            req.release()

        row = record_markers(image, md, det)

        if row["scaler_crop"] != CROP:
            raise RuntimeError("INVALID_CROP")

        return row

    try:

        cam.configure(
            cam.create_video_configuration(
                main={"size": SIZE, "format": "RGB888"},
                controls={"FrameRate": 10.0},
                queue=False,
            )
        )

        cam.start()
        started = True
        time.sleep(5)

        fit = [capture() for _ in range(5)]

        H, ref, quality = recover(fit, world)

        if not all(q["pass"] for q in quality):
            raise RuntimeError("RECOVERY_FIT_UNSTABLE")

        print("M4 RECOVERY: PASS", flush=True)
        print("MANUAL POSITIONING ONLY")
        print("PHYSICAL COMMANDS SENT: 0")
        print("Press CTRL+C to finish.")

        consecutive_pass = 0

        while True:

            try:
                record = capture()
                row = estimate_frame(
                    record, loc, H, ref, camera
                )

                if not (
                    row["geometry_quality"]["SESSION_RECOVERED"]["pass"]
                    and row["experimental_geometry_pass"]
                ):
                    raise RuntimeError("INVALID_GEOMETRY")

                all_pass = True

                print("\033[2J\033[H", end="")

                print("=" * 60)
                print("V422 - LIVE ROBOT POSITIONING")
                print("=" * 60)

                for rid in ("0", "1"):

                    robot = row["robots"][rid]

                    x = robot["x_cm"]
                    y = robot["y_cm"]
                    h = robot["robot_heading_deg"]
                    size = robot["marker_size_max_error_percent"]

                    dx = NOMINAL[rid][0] - x
                    dy = NOMINAL[rid][1] - y
                    dh = (90 - h + 180) % 360 - 180

                    distance = math.hypot(dx, dy)

                    pos_ok = distance <= 2
                    heading_ok = 85 <= h <= 95
                    size_ok = 0 <= size <= LIMITS[rid]

                    passed = (
                        pos_ok
                        and heading_ok
                        and size_ok
                        and robot["inside_arena"] is True
                    )

                    all_pass = all_pass and passed

                    print("\nROBOT:", NAMES[rid])
                    print("-" * 50)

                    print(f"X:           {x:8.3f} cm")
                    print(f"Y:           {y:8.3f} cm")
                    print(f"HEADING:     {h:8.3f} deg")
                    print(f"POS ERROR:   {distance:8.3f} cm")
                    print(f"SIZE ERROR:  {size:8.3f} %")

                    print()
                    print(f"ADJUST X:    {dx:+8.3f} cm")
                    print(f"ADJUST Y:    {dy:+8.3f} cm")
                    print(f"ADJUST ANGLE:{dh:+8.3f} deg")

                    print()
                    print("POSITION:", "PASS" if pos_ok else "FAIL")
                    print("HEADING: ", "PASS" if heading_ok else "FAIL")
                    print("SIZE:    ", "PASS" if size_ok else "FAIL")

                    print(
                        "ROBOT RESULT:",
                        "PASS" if passed else "FAIL",
                    )

                consecutive_pass = (
                    consecutive_pass + 1 if all_pass else 0
                )

                print("\n" + "=" * 60)
                print(
                    "CONSECUTIVE VALID OBSERVATIONS:",
                    consecutive_pass,
                )

                if consecutive_pass >= 5:
                    print("BOTH ROBOTS IN INITIAL REGION: PASS")
                else:
                    print("MANUAL POSITIONING REQUIRED")

                print("PHYSICAL COMMANDS SENT: 0")
                print("CTRL+C to finish.", flush=True)

            except (RuntimeError, ValueError, KeyError) as exc:

                consecutive_pass = 0
                print("OBSERVATION REJECTED:", str(exc), flush=True)

            time.sleep(0.3)

    except KeyboardInterrupt:
        print("\nPOSITIONING ASSISTANT CLOSED")

    finally:
        try:
            if started:
                cam.stop()
        finally:
            cam.close()

    print("CAMERA CLOSED")
    print("PHYSICAL COMMANDS SENT: 0")


if __name__ == "__main__":
    main()


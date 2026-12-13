"""EXP65F static arrival-region validation. Camera only."""

import argparse
import hashlib
import json
import math
import time
from pathlib import Path
from datetime import datetime

import numpy as np

ROOT = Path(__file__).resolve().parents[1]

SOURCES = {
    "scripts/observar_m4_v422.py":
        "19bead449c3416c8ff1562ef85952275fc6a60090f81e5a247cd2d05d0c08b6d",
    "scripts/recuperar_calibracao_v422.py":
        "b3786c1a32c8e04f8c47dc25457f5ee6c8058c9814134ae025be62c96dfbeeb5",
    "src/navigation/localization_v422.py":
        "41084fdea132151c16dd413922fe9cdc801d200ccaf6af894697180de9c2327e",
    "config/geometry_v422_100x130.json":
        "a9734fab4c98574344cc7c2e18d51826192f26d13bcef81048963598dd5215c5",
}


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def angular_error(a, b):
    return (a - b + 180) % 360 - 180


def main():
    parser = argparse.ArgumentParser()

    parser.add_argument("--label", required=True)

    parser.add_argument(
        "--thymio", nargs=3, type=float, required=True
    )

    parser.add_argument(
        "--keyestudio", nargs=3, type=float, required=True
    )

    args = parser.parse_args()

    require(
        args.label in ("arrival", "intermediate", "restored"),
        "INVALID_LABEL",
    )

    references = {
        "0": args.thymio,
        "1": args.keyestudio,
    }

    for rid, (x, y, heading) in references.items():
        require(
            all(math.isfinite(v) for v in (x, y, heading))
            and 0 <= x <= 100
            and 0 <= y <= 130
            and 0 <= heading < 360,
            "INVALID_REFERENCE:" + rid,
        )

    for name, sha in SOURCES.items():
        require(
            digest(ROOT / name) == sha,
            "SOURCE_CHANGED:" + name,
        )

    print("SOURCE INTEGRITY: PASS")
    print("MEASURED REFERENCES:", references)
    print("CAMERA ONLY — NO ACTUATION")

    require(
        input(
            "Both motor supplies OFF; "
            "references independently measured. "
            "Type READY: "
        ) == "READY",
        "OPERATOR_CONFIRMATION_REQUIRED",
    )

    from picamera2 import Picamera2

    from observar_m4_v422 import (
        detector,
        record_markers,
        estimate_frame,
        SIZE,
        CROP,
    )

    from recuperar_calibracao_v422 import recover

    from src.navigation.localization_v422 import (
        FrozenLocalization,
    )

    loc = FrozenLocalization.load(ROOT)

    geo = json.loads(
        (ROOT / "config/geometry_v422_100x130.json")
        .read_text()
    )

    world = np.array([
        geo["aruco"]["fixed_markers"][str(i)][:2]
        for i in (10, 11, 12, 13)
    ], dtype=np.float32)

    camera_xyz = np.array([50, -45, 105], dtype=float)

    det = detector()
    cam = Picamera2()
    started = False
    last = -1

    def capture():
        nonlocal last

        req = cam.capture_request()

        try:
            md = req.get_metadata()
            ts = int(md["SensorTimestamp"])
            image = req.make_array("main").copy()
        finally:
            req.release()

        require(ts > last, "TIMESTAMP_REGRESSION")
        last = ts

        record = record_markers(image, md, det)

        require(record["valid"], "INVALID_MARKERS")

        require(
            record["scaler_crop"] == CROP,
            "CROP_CHANGED",
        )

        record["sensor_timestamp_ns"] = ts

        age = (
            time.clock_gettime_ns(time.CLOCK_BOOTTIME)
            - ts
        )

        require(
            0 <= age <= 500_000_000,
            "INVALID_FRAME_AGE",
        )

        return record

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")

    folder = ROOT / "evidencias/seguranca/v422" / (
        "exp65f_static_" + args.label + "_" + stamp
    )

    folder.mkdir(parents=True, exist_ok=False)

    report = {
        "experiment": "EXP65F_STATIC_REFERENCE",
        "label": args.label,
        "result": "FAIL",
        "references": references,
        "sources": SOURCES,
        "frames": [],
        "robots": {},
        "physical_commands_sent": 0,
        "navigation_authorized": False,
        "uncertainty_bound_certified": False,
        "continuous_corridor_validated": False,
        "rotation_sweep_certified": False,
    }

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

        report["fit"] = fit
        report["fit_quality"] = quality
        report["homography"] = H.tolist()

        require(
            all(q["pass"] for q in quality),
            "RECOVERY_FIT_UNSTABLE",
        )

        for i in range(1, 31):
            raw = capture()

            row = estimate_frame(
                raw, loc, H, ref, camera_xyz
            )

            report["frames"].append({
                "frame_id": i,
                "record": raw,
                "row": row,
            })

            print(
                "FRAME:", i,
                "| GEOMETRY:",
                row["experimental_geometry_pass"],
                flush=True,
            )

        limits = {
            "0": (1.0, 6.0),
            "1": (5.0, 12.0),
        }

        for rid in ("0", "1"):
            x, y, heading = references[rid]

            poses = [
                f["row"]["robots"][rid]
                for f in report["frames"]
            ]

            xy = np.array([
                [p["x_cm"], p["y_cm"]]
                for p in poses
            ])

            errors = np.linalg.norm(
                xy - np.array([x, y]), axis=1
            )

            mean = xy.mean(axis=0)

            drift = np.linalg.norm(
                xy - mean, axis=1
            )

            angular = [
                angular_error(
                    p["robot_heading_deg"], heading
                )
                for p in poses
            ]

            sizes = [
                p["marker_size_max_error_percent"]
                for p in poses
            ]

            pos_limit, size_limit = limits[rid]

            report["robots"][rid] = {
                "mean_xy_cm": mean.tolist(),
                "position_rmse_cm": float(
                    np.sqrt(np.mean(errors**2))
                ),
                "position_max_error_cm": float(
                    errors.max()
                ),
                "temporal_rms_cm": float(
                    np.sqrt(np.mean(drift**2))
                ),
                "heading_mean_error_deg": float(
                    np.mean(angular)
                ),
                "heading_max_abs_error_deg": max(
                    abs(a) for a in angular
                ),
                "marker_size_max_error_percent": max(
                    sizes
                ),
                "position_pass_frames": int(
                    np.sum(errors <= pos_limit)
                ),
                "dimensional_pass_frames": sum(
                    0 <= s <= size_limit for s in sizes
                ),
            }

        report["geometry_pass_frames"] = sum(
            f["row"]["experimental_geometry_pass"]
            for f in report["frames"]
        )

        report["inside_arena_frames"] = sum(
            f["row"]["inside_arena"]
            for f in report["frames"]
        )

        passed = (
            report["geometry_pass_frames"] == 30
            and report["inside_arena_frames"] == 30
            and all(
                r["position_pass_frames"] == 30
                and r["dimensional_pass_frames"] == 30
                for r in report["robots"].values()
            )
        )

        report["result"] = "PASS" if passed else "FAIL"

    except BaseException as exc:
        report["error"] = repr(exc)

    finally:
        try:
            if started:
                cam.stop()
        finally:
            cam.close()

        output = folder / "summary.json"

        with output.open("x") as f:
            json.dump(
                report, f, indent=2, allow_nan=False
            )

    print("\n========== EXP65F STATIC SUMMARY ==========")

    print(json.dumps({
        k: v for k, v in report.items()
        if k not in ("frames", "fit", "homography")
    }, indent=2))

    print("REPORT:", output)
    print("SHA256:", digest(output))
    print("PHYSICAL COMMANDS SENT: 0")
    print("NAVIGATION AUTHORIZED: FALSE")

    return int(report["result"] != "PASS")


if __name__ == "__main__":
    raise SystemExit(main())

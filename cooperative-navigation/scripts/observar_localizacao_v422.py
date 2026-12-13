"""V422 camera-only shadow observation. Never publishes operational poses."""
import argparse
import hashlib
import json
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
SIZE = (4056, 3040)
CROP = "(8, 16, 4056, 3040)"
IDS = [0, 1, 10, 11, 12, 13]
MAX_AGE_MS = 500.0


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def boottime_ns():
    return time.clock_gettime_ns(time.CLOCK_BOOTTIME)


def detector():
    p = cv2.aruco.DetectorParameters()
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return cv2.aruco.ArucoDetector(
        cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), p
    )


def record_markers(image, metadata, det):
    require(image.shape == (3040, 4056, 3), "INVALID_IMAGE_SHAPE")
    # Match the BGR conversion used for V422 calibration captures.
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    cs, ids, _ = det.detectMarkers(gray)
    ids = [] if ids is None else ids.ravel().tolist()
    require(sorted(ids) == IDS, "INVALID_MARKER_SET:" + str(ids))
    return {"valid": True, "scaler_crop": str(metadata.get("ScalerCrop")),
            "detected_ids": ids, "marker_corners_px": {
                str(i): np.asarray(c, dtype=float).reshape(4, 2).tolist()
                for i, c in zip(ids, cs)}}


def summarize(rows, elapsed):
    estimated = [r for r in rows if r.get("estimate_available")]
    result = {"frames": len(rows), "estimates": len(estimated),
              "fresh_frames": sum(r.get("fresh", False) for r in estimated),
              "experimental_geometry_pass_frames": sum(r["experimental_geometry_pass"] for r in estimated),
              "historical_alert_frames": sum(r["historical_baseline_alert"] for r in estimated),
              "marker_size_pass_frames": sum(r["marker_size_pass"] for r in estimated),
              "inside_arena_frames": sum(r["inside_arena"] for r in estimated),
              "fps": len(rows) / elapsed if elapsed > 0 else None,
              "robots": {}}
    if estimated:
        for field in ("sensor_age_ms", "processing_ms"):
            vals = [r[field] for r in estimated]
            result[field] = {"median": float(np.median(vals)), "p95": float(np.percentile(vals, 95)), "max": max(vals)}
        for rid in ("0", "1"):
            poses = [r["robots"][rid] for r in estimated]
            xy = np.array([[p["x_cm"], p["y_cm"]] for p in poses])
            mean = xy.mean(axis=0)
            delta = np.linalg.norm(xy-mean, axis=1)
            a = np.radians([p["robot_heading_deg"] for p in poses])
            heading = float(np.degrees(np.arctan2(np.sin(a).mean(), np.cos(a).mean())) % 360)
            angular = (np.degrees(a)-heading+180) % 360-180
            errors = [p["marker_size_max_error_percent"] for p in poses]
            result["robots"][rid] = {"mean_xy_cm": mean.tolist(),
                "position_temporal_rms_cm": float(np.sqrt(np.mean(delta**2))),
                "position_temporal_max_cm": float(delta.max()),
                "mean_heading_deg": heading,
                "heading_temporal_max_deg": float(np.max(np.abs(angular))),
                "marker_size_max_error_percent": max(errors),
                "marker_size_failed_frames": sum(e > 5 for e in errors)}
    result["observation_complete"] = bool(rows) and len(estimated) == len(rows)
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--frames", type=int, default=60)
    args = parser.parse_args()
    require(1 <= args.frames <= 1000, "INVALID_FRAME_COUNT")
    require(digest(ROOT / "src/navigation/localization_v422.py") ==
            "41084fdea132151c16dd413922fe9cdc801d200ccaf6af894697180de9c2327e", "LOCALIZER_HASH_MISMATCH")
    from src.navigation.localization_v422 import FrozenLocalization
    from picamera2 import Picamera2
    loc = FrozenLocalization.load(ROOT)
    det = detector()
    print("========== V422 LIVE SHADOW OBSERVATION ==========")
    print("OPENCV:", cv2.__version__)
    print("PROVENANCE: PASS")
    print("NO MOTOR CONTROL / NO OPERATIONAL STATE PUBLICATION")
    require(input("Confirm both robots stationary, motors disabled (READY): ") == "READY", "CONFIRMATION_REQUIRED")
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    folder = ROOT / "evidencias/localizacao/v422/shadow" / stamp
    folder.mkdir(parents=True, exist_ok=False)
    rows = []
    warmup = []
    last_ts = -1
    error = None
    camera = None
    started = False
    start = None
    elapsed = 0.0
    first_image = None
    try:
        camera = Picamera2()
        camera.configure(camera.create_video_configuration(main={"size": SIZE, "format": "RGB888"}, controls={"FrameRate": 10.0}, queue=False))
        camera.start()
        started = True
        time.sleep(5)
        for i in range(5):
            req = camera.capture_request()
            try:
                md = req.get_metadata()
                warmup.append({"sensor_timestamp_ns": int(md["SensorTimestamp"]), "scaler_crop": str(md.get("ScalerCrop"))})
            finally:
                req.release()
            time.sleep(.7)
        require(all(r["scaler_crop"] == CROP for r in warmup), "INVALID_WARMUP_CROP")
        require(all(b["sensor_timestamp_ns"] > a["sensor_timestamp_ns"] for a,b in zip(warmup,warmup[1:])), "WARMUP_TIMESTAMP_REGRESSION")
        last_ts = warmup[-1]["sensor_timestamp_ns"]
        start = time.monotonic()
        with (folder / "observations.jsonl").open("x") as log:
            for i in range(1, args.frames + 1):
                row = {"frame_id": i, "session": stamp, "localization_valid": False,
                       "navigation_authorized": False, "physical_commands_sent": 0,
                       "estimate_available": False, "fresh": False}
                try:
                    req = camera.capture_request()
                    try:
                        md = req.get_metadata()
                        image = req.make_array("main").copy()
                    finally:
                        req.release()
                    process_start = time.monotonic_ns()
                    ts = int(md["SensorTimestamp"])
                    row["sensor_timestamp_ns"] = ts
                    require(ts > last_ts, "SENSOR_TIMESTAMP_REGRESSION")
                    last_ts = ts
                    row["scaler_crop"] = str(md.get("ScalerCrop"))
                    require(row["scaler_crop"] == CROP, "INVALID_CROP")
                    observation = record_markers(image, md, det)
                    row.update(observation)
                    row.update(loc.estimate_frame(observation))
                    row["processing_ms"] = (time.monotonic_ns() - process_start)/1e6
                    row["sensor_age_ms"] = (boottime_ns()-ts)/1e6
                    row["fresh"] = 0 <= row["sensor_age_ms"] <= MAX_AGE_MS
                    row["estimate_available"] = True
                    row["reason"] = "SHADOW_ONLY" if row["fresh"] else "STALE_SENSOR_FRAME"
                    if first_image is None:
                        first_image = image
                except Exception as exc:
                    row["reason"] = str(exc)
                finally:
                    # Even a successful estimate must never satisfy the executor contract.
                    row.update(localization_valid=False, navigation_authorized=False, physical_commands_sent=0)
                rows.append(row)
                log.write(json.dumps(row, allow_nan=False)+"\n")
                log.flush()
                if i == 1 or i % 10 == 0:
                    print("FRAME:", i, "ESTIMATE:", row["estimate_available"], "FRESH:", row["fresh"], "REASON:", row["reason"])
        elapsed = time.monotonic() - start
    except (Exception, KeyboardInterrupt) as exc:
        error = repr(exc)
    finally:
        if start is not None and not elapsed:
            elapsed = time.monotonic() - start
        if camera is not None:
            try:
                if started:
                    camera.stop()
            finally:
                camera.close()
    if first_image is not None:
        require(cv2.imwrite(str(folder / "first_estimated_frame.png"), first_image), "IMAGE_WRITE_FAILED")
    summary = summarize(rows, elapsed)
    report = {"experiment": "V422_LIVE_SHADOW", "opencv": cv2.__version__, "requested_frames": args.frames,
              "warmup": warmup, "summary": summary, "error": error,
              "localization_valid": False, "navigation_authorized": False, "physical_commands_sent": 0}
    path = folder / "summary.json"
    with path.open("x") as f:
        json.dump(report, f, indent=2, allow_nan=False)
    print("\n========== SHADOW SUMMARY ==========")
    print(json.dumps(summary, indent=2))
    print("ERROR:", error)
    print("REPORT:", path)
    print("SHA256:", digest(path))
    print("PHYSICAL COMMANDS SENT: 0")
    print("NAVIGATION AUTHORIZED: False")
    return 0 if error is None and len(rows) == args.frames and summary["observation_complete"] else 1


if __name__ == "__main__":
    raise SystemExit(main())

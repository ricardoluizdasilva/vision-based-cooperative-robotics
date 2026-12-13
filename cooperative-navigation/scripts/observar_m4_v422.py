"""Recovered M4 live shadow + static robot/boundary supervisor. No actuation."""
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


def load_candidate(path, expected_digest, loc):
    from recuperar_calibracao_v422 import load_capture, recover
    from src.navigation.localization_v422 import matrix, project, drift
    require(digest(path) == expected_digest, "CANDIDATE_HASH_MISMATCH")
    c = json.loads(path.read_text())
    require(c["experiment"] == "V422_M4_SESSION_RECOVERY" and c["model"] == "M4_DIRECT_RAW_HEIGHT", "WRONG_MODEL")
    require(c["candidate_only"] is True and c["candidate_point_checks_pass"] is True, "CANDIDATE_CHECKS_FAILED")
    require(c["reference_stability_pass"] is True and c["independent_validation"]["session_pass"] is True, "INVALID_SESSION")
    for key in ("localization_valid", "navigation_authorized", "active_models_modified", "safety_limits_modified", "robot_positions_used_for_fitting", "continuous_corridor_validated"):
        require(c[key] is False, "UNEXPECTED_FLAG:" + key)
    require(c["physical_commands_sent"] == 0 and c["ground_metric_validation_pending"] is True, "INVALID_EVIDENCE")
    require(c["crop"] == CROP and c["resolution"] == list(SIZE), "CONFIG_MISMATCH")
    require(c["marker_heights_cm"] == loc.heights and c["marker_sizes_cm"] == loc.sizes and c["heading_offsets_deg"] == loc.offsets, "ROBOT_CONFIG_MISMATCH")
    geo = ROOT / "config/geometry_v422_100x130.json"
    require(digest(geo) == c["geometry_sha256"], "GEOMETRY_HASH_MISMATCH")
    require(digest(ROOT / "scripts/recuperar_calibracao_v422.py") == c["script_sha256"], "RECOVERY_SCRIPT_MISMATCH")
    for key in ("reference", "validation"):
        require(digest(ROOT / c[key]) == c[key + "_sha256"], "SOURCE_HASH_MISMATCH:" + key)
    require(c["reference_sha256"] != c["validation_sha256"], "DUPLICATE_REFERENCE")
    H = matrix(c["homography"])
    camera = np.array(c["camera_xyz_cm"], dtype=float)
    ref = np.array(c["fixed_reference_px"], dtype=float)
    require(camera.shape == (3,) and np.isfinite(camera).all() and camera[2] > max(loc.heights.values()), "INVALID_CAMERA")
    world = np.array([json.loads(geo.read_text())["aruco"]["fixed_markers"][str(i)][:2] for i in (10,11,12,13)], dtype=np.float32)
    H2, ref2, quality = recover(load_capture(ROOT / c["reference"]), world)
    require(np.allclose(H,H2,rtol=0,atol=1e-10) and np.allclose(ref,ref2,rtol=0,atol=1e-9) and all(q["pass"] for q in quality), "RECOVERY_REPRODUCTION_FAILED")
    project([[0,0],[4055,0],[4055,3039],[0,3039]], H)
    return H, ref, camera


def estimate_frame(record, loc, H, ref, camera):
    from recuperar_calibracao_v422 import estimate, fixed
    from src.navigation.localization_v422 import drift, center
    require(record["valid"] is True and record["scaler_crop"] == CROP and sorted(record["detected_ids"]) == IDS, "INVALID_CAPTURE")
    current = fixed(record)
    require(cv2.isContourConvex(np.array([center(c) for c in current], dtype=np.float32)), "INVALID_REFERENCE_LAYOUT")
    quality = {name: drift(current, val) for name,val in loc.fixed.items()}
    quality["SESSION_RECOVERED"] = drift(current, ref)
    robots = {}
    for rid in ("0", "1"):
        e = estimate(rid, record, H, loc, camera)
        robots[rid] = {"x_cm": e["xy_cm"][0], "y_cm": e["xy_cm"][1], "robot_heading_deg": e["heading_deg"],
                       "marker_size_max_error_percent": e["size_error_percent"], "marker_sides_cm": e["sides_cm"],
                       "inside_arena": e["inside_arena"], "position_reference": "marker_center", "model": "M4_DIRECT_RAW_HEIGHT"}
    return {"robots":robots,"geometry_quality":quality,"historical_baseline_alert":not quality["ORIGINAL"]["pass"],
            "experimental_geometry_pass":quality["SESSION_RECOVERED"]["pass"],
            "marker_size_pass":all(p["marker_size_max_error_percent"] <= 5 for p in robots.values()),
            "inside_arena":all(p["inside_arena"] for p in robots.values())}


def evaluate_shadow(row, footprints):
    from src.navigation.conservative_supervisor_v422 import evaluate_static
    # No target geometry has been validated for this session; scope explicitly restricted.
    result = evaluate_static(row["robots"], footprints, {})
    result["scope"] = "ARENA_AND_ROBOT_SEPARATION_ONLY_NO_OBJECTS"
    return result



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
    parser.add_argument("--candidate", type=Path, required=True)
    parser.add_argument("--sha256", required=True)
    args = parser.parse_args()
    require(1 <= args.frames <= 1000, "INVALID_FRAME_COUNT")
    require(digest(ROOT / "src/navigation/localization_v422.py") ==
            "41084fdea132151c16dd413922fe9cdc801d200ccaf6af894697180de9c2327e", "LOCALIZER_HASH_MISMATCH")
    from src.navigation.localization_v422 import FrozenLocalization
    from picamera2 import Picamera2
    loc = FrozenLocalization.load(ROOT)
    from src.navigation.geometry_safety_v42105 import Footprint
    from src.navigation import conservative_supervisor_v422 as supervisor
    require(digest(ROOT / "src/navigation/conservative_supervisor_v422.py") == "91974e04ceefa58ea86c4c64d3b2786a2d4aadc3cc720904786830f489a0b7e6", "SUPERVISOR_HASH_MISMATCH")
    require(supervisor.ADDITIONAL_MARGIN_CM == 3.0 and supervisor.POSITION_UNCERTAINTY_CM == 5.0, "SAFETY_CONFIG_MISMATCH")
    H, ref, camera_xyz = load_candidate(args.candidate, args.sha256, loc)
    geometry_path = ROOT / "config/robots/physical_geometry_v42105.json"
    geometry = json.loads(geometry_path.read_text())
    require(geometry["position_reference"] == "aruco_marker_center" and geometry["arena"] == {"width_cm":100.0,"length_cm":130.0}, "FOOTPRINT_CONFIG_MISMATCH")
    footprints = {rid: Footprint(*(v[k] for k in ("front_cm","rear_cm","left_cm","right_cm"))) for rid,v in geometry["robots"].items()}
    require(set(footprints) == {"0","1"}, "INVALID_FOOTPRINTS")
    det = detector()
    print("========== V422 RECOVERED M4 LIVE SHADOW ==========")
    print("OPENCV:", cv2.__version__)
    print("PROVENANCE: PASS")
    print("NO MOTOR CONTROL / NO OPERATIONAL STATE PUBLICATION")
    require(input("Confirm robots stationary, motors disabled, arena without objects (READY): ") == "READY", "CONFIRMATION_REQUIRED")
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
                    row.update(estimate_frame(observation, loc, H, ref, camera_xyz))
                    row["static_supervisor"] = evaluate_shadow(row, footprints)
                    row["processing_ms"] = (time.monotonic_ns() - process_start)/1e6
                    row["sensor_age_ms"] = (boottime_ns()-ts)/1e6
                    row["fresh"] = 0 <= row["sensor_age_ms"] <= MAX_AGE_MS
                    row["estimate_available"] = True
                    row["point_checks_pass"] = bool(row["fresh"] and row["experimental_geometry_pass"] and row["marker_size_pass"] and row["inside_arena"])
                    row["reason"] = ("SHADOW_ONLY" if row["point_checks_pass"] else "SHADOW_POINT_CHECK_FAILED")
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
    checked = [r for r in rows if r.get("estimate_available")]
    summary["recovered_geometry_pass_frames"] = sum(r["experimental_geometry_pass"] for r in checked)
    summary["shadow_point_checks_pass_frames"] = sum(r.get("point_checks_pass",False) for r in checked)
    summary["static_supervisor_pass_frames"] = sum(r["static_supervisor"]["conservative_pass"] for r in checked)
    summary["joint_shadow_checks_pass_frames"] = sum(r.get("point_checks_pass",False) and r["static_supervisor"]["conservative_pass"] for r in checked)
    summary["static_minimum_margin_cm"] = min((r["static_supervisor"]["minimum_margin_cm"] for r in checked), default=None)
    summary["dominant_constraints"] = sorted(set(r["static_supervisor"]["dominant_constraint"] for r in checked))
    summary["session_rms_max_px"] = max((r["geometry_quality"]["SESSION_RECOVERED"]["rms_px"] for r in checked), default=None)
    summary["session_corner_max_px"] = max((r["geometry_quality"]["SESSION_RECOVERED"]["maximum_px"] for r in checked), default=None)
    summary["shadow_checks_pass"] = bool(len(rows) == args.frames and summary["joint_shadow_checks_pass_frames"] == args.frames and error is None)
    report = {"experiment": "V422_M4_LIVE_SHADOW", "candidate": str(args.candidate), "candidate_sha256": args.sha256, "physical_geometry_sha256": digest(geometry_path), "supervisor_scope": "ARENA_AND_ROBOT_SEPARATION_ONLY_NO_OBJECTS", "ground_metric_validation_pending": True, "continuous_corridor_validated": False, "uncertainty_bound_certified": False, "opencv": cv2.__version__, "requested_frames": args.frames,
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
    return 0 if summary["shadow_checks_pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())

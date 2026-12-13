"""Frozen V422 planar localization, offline only. No actuation or runtime IO."""
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np

IDS = (10, 11, 12, 13)
MODELS = {"0": "ELEVATED_A", "1": "ELEVATED_RAW"}
CROP = "(8, 16, 4056, 3040)"
BASE = "evidencias/calibracao/v422/"
ORIGINAL = BASE + "20261210_213944_110353/"
OLD = BASE + "elevated_planes/"
NEW = BASE + "elevated_planes_revalidation/"
E00 = BASE + "empty_reference_checks/E00_20261210_232041_953814/"
METRIC = E00 + "metric_review_20261210_232251_892818/"
COMPARISON = OLD + "model_comparison_20261210_225801_038829.json"
PREVIOUS = OLD + "independent_validation_20261210_231332_439964.json"
REVALIDATION = NEW + "frozen_model_revalidation_20261210_234447_298472.json"
HASHES = {
    COMPARISON: "ed4c5a2b45b5006726557b717e18833a828903d7b928b72ae59277f56abdf80a",
    PREVIOUS: "8df34126e014d89fb2cfcbdc6ab2d177871f3c70d9a7aa7b605a2f01e4ae36d6",
    REVALIDATION: "c86c9d05c3932b6ed588b0ffebf2ace24c4801e76c6306ddd466a68e307badf4",
}


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def read(path, digest=None):
    if digest is not None:
        require(sha256(path) == digest, f"HASH_MISMATCH:{path}")
    return json.loads(Path(path).read_text())


def corners(value):
    a = np.asarray(value, dtype=float)
    require(a.shape == (4, 2) and np.isfinite(a).all(), "INVALID_CORNERS")
    require(cv2.isContourConvex(a.astype(np.float32)), "NONCONVEX_MARKER")
    return a


def center(value):
    p = np.column_stack([corners(value), np.ones(4)])
    c = np.cross(np.cross(p[0], p[2]), np.cross(p[1], p[3]))
    require(abs(c[2]) > 1e-12, "INVALID_CENTER")
    return c[:2] / c[2]


def matrix(value):
    h = np.asarray(value, dtype=float)
    require(h.shape == (3, 3) and np.isfinite(h).all(), "INVALID_MATRIX")
    require(np.linalg.matrix_rank(h) == 3, "SINGULAR_MATRIX")
    return h


def project(points, H):
    p = np.asarray(points, dtype=float).reshape(-1, 2)
    require(np.isfinite(p).all(), "NONFINITE_POINTS")
    d = np.column_stack([p, np.ones(len(p))]) @ H[2]
    require(np.all(d > 1e-12) or np.all(d < -1e-12), "PROJECTIVE_POLE")
    result = cv2.perspectiveTransform(p.reshape(-1, 1, 2), H).reshape(-1, 2)
    require(np.isfinite(result).all(), "NONFINITE_PROJECTION")
    return result


def drift(current, reference):
    current, reference = np.asarray(current), np.asarray(reference)
    require(current.shape == reference.shape == (4, 4, 2), "INVALID_DRIFT_SHAPE")
    e = np.linalg.norm(current - reference, axis=-1)
    require(np.isfinite(e).all(), "INVALID_DRIFT")
    rms, maximum = float(np.sqrt(np.mean(e**2))), float(e.max())
    return {"rms_px": rms, "maximum_px": maximum, "pass": rms <= 3.0 and maximum <= 6.0}


def fixed_mean(data):
    a = np.array([[r["marker_corners_px"][str(i)] for i in IDS]
                  for r in data["records"] if r["valid"]], dtype=float)
    require(a.shape == (10, 4, 4, 2) and np.isfinite(a).all(), "INVALID_REFERENCE_DATA")
    return a.mean(axis=0)


@dataclass
class FrozenLocalization:
    K: np.ndarray
    D: np.ndarray
    ground: np.ndarray
    elevated: dict
    offsets: dict
    fixed: dict
    heights: dict
    sizes: dict

    @classmethod
    def load(cls, root):
        root = Path(root)
        comp, old, new = (read(root / p, HASHES[p]) for p in (COMPARISON, PREVIOUS, REVALIDATION))
        require(old["comparison_sha256"] == HASHES[COMPARISON], "OLD_COMPARISON_MISMATCH")
        require(new["comparison_sha256"] == HASHES[COMPARISON], "NEW_COMPARISON_MISMATCH")
        require(new["previous_validation_sha256"] == HASHES[PREVIOUS], "OLD_VALIDATION_MISMATCH")
        geometry = read(root / "config/geometry_v422_100x130.json", comp["geometry_sha256"])
        markers = read(root / "config/robots/marker_geometry_v42105.json", comp["marker_geometry_sha256"])
        original = read(root / (ORIGINAL + "acquisition.json"), comp["baseline_sha256"])
        ex = read(root / (ORIGINAL + "extrinsic_candidates.json"), comp["extrinsics_sha256"])
        A = next(x for x in ex["results"] if x["model"] == "A_radial_k1")
        review = read(root / (METRIC + "visual_review_result.json"))
        metric = read(root / (METRIC + "metric_revalidation.json"), review["parent_report_sha256"])
        require(review["visual_review_pending"] is False, "E00_VISUAL_REVIEW_PENDING")
        require(metric["geometry_sha256"] == comp["geometry_sha256"], "GEOMETRY_MISMATCH")
        e00 = read(root / (E00 + "acquisition.json"), metric["e00_acquisition_sha256"])
        a01 = comp["sources"]["A01"]
        a01_data = read(root / a01["path"], a01["sha256"])
        require(geometry["physical_arena"]["width_cm"] == 100 and geometry["physical_arena"]["length_cm"] == 130, "ARENA_MISMATCH")
        return cls(
            matrix(A["camera_matrix"]), np.asarray(A["distortion_coefficients"], dtype=float),
            matrix(metric["models"]["OPTICAL_A_E00"]["homography"]),
            {rid: matrix(comp["robots"][rid]["homographies"][name]) for rid, name in MODELS.items()},
            {rid: next(m["heading_offset_deg"] for m in old["robots"][rid]["ranking"] if m["model"] == name) for rid, name in MODELS.items()},
            {"ORIGINAL": fixed_mean(original), "A01": fixed_mean(a01_data), "E00": fixed_mean(e00)},
            {rid: markers["robots"][rid]["marker_height_cm"] for rid in MODELS},
            {rid: markers["robots"][rid]["marker_size_cm"] for rid in MODELS},
        )

    def optical(self, points):
        a = np.asarray(points, dtype=float).reshape(-1, 1, 2)
        require(np.isfinite(a).all(), "NONFINITE_PIXELS")
        return cv2.undistortPoints(a, self.K, self.D, P=self.K).reshape(-1, 2)

    def ground_xy(self, raw_pixels):
        """Only ground-plane contact points, in original 4056x3040 pixel coordinates."""
        return project(self.optical(raw_pixels), self.ground)

    def estimate_robot(self, rid, value):
        require(rid in MODELS, "UNKNOWN_ROBOT")
        p = corners(value)
        plane = project(self.optical(p) if rid == "0" else p, self.elevated[rid])
        xy = center(plane)
        direction = ((plane[1] - plane[0]) + (plane[2] - plane[3])) / 2
        require(np.linalg.norm(direction) > 1e-12, "INVALID_HEADING")
        heading = float((np.degrees(np.arctan2(direction[1], direction[0])) + self.offsets[rid]) % 360)
        sides = np.linalg.norm(plane - np.roll(plane, -1, axis=0), axis=1)
        size_error = float(np.max(np.abs(100 * (sides / self.sizes[rid] - 1))))
        x, y = map(float, xy)
        return {"x_cm": x, "y_cm": y, "robot_heading_deg": heading,
                "marker_height_cm": self.heights[rid], "marker_size_cm": self.sizes[rid],
                "marker_sides_cm": sides.tolist(), "observed_marker_size_cm": float(sides.mean()),
                "marker_size_max_error_percent": size_error,
                "inside_arena": 0 <= x <= 100 and 0 <= y <= 130,
                "position_reference": "marker_center", "model": MODELS[rid]}

    def estimate_frame(self, record):
        require(record.get("valid") is True and record.get("scaler_crop") == CROP, "INVALID_CAPTURE")
        detected = record["detected_ids"]
        require(sorted(detected) == [0, 1, 10, 11, 12, 13], "INVALID_MARKER_SET")
        points = record["marker_corners_px"]
        current = np.array([corners(points[str(i)]) for i in IDS])
        require(cv2.isContourConvex(np.array([center(c) for c in current], dtype=np.float32)), "INVALID_REFERENCE_LAYOUT")
        quality = {name: drift(current, ref) for name, ref in self.fixed.items()}
        robots = {rid: self.estimate_robot(rid, points[rid]) for rid in MODELS}
        size_pass = all(0 <= p["marker_size_max_error_percent"] <= 5 for p in robots.values())
        inside = all(p["inside_arena"] for p in robots.values())
        return {"robots": robots, "geometry_quality": quality,
                "historical_baseline_alert": not quality["ORIGINAL"]["pass"],
                "experimental_geometry_pass": quality["A01"]["pass"] and quality["E00"]["pass"],
                "marker_size_pass": size_pass, "inside_arena": inside,
                "localization_valid": False, "navigation_authorized": False,
                "physical_commands_sent": 0, "reason": "OFFLINE_REPLAY_ONLY"}

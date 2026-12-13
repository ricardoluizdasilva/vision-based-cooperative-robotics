"""Synthetic unit tests; no camera, network or physical devices."""
import unittest
import numpy as np
from src.navigation.localization_v422 import FrozenLocalization, center, drift, project, matrix


class LocalizationTests(unittest.TestCase):
    def setUp(self):
        self.square = np.array([[20., 20.], [30., 20.], [30., 30.], [20., 30.]])
        fixed = np.array([self.square + shift for shift in ([0,0], [50,0], [50,70], [0,70])])
        self.loc = FrozenLocalization(np.eye(3), np.zeros(5), np.eye(3),
            {"0": np.eye(3), "1": np.eye(3)}, {"0": 90., "1": 0.},
            {"ORIGINAL": fixed - [4,0], "A01": fixed, "E00": fixed},
            {"0": 5., "1": 19.45}, {"0": 10., "1": 10.5})
        self.record = {"valid": True, "scaler_crop": "(8, 16, 4056, 3040)",
            "detected_ids": [10,11,12,13,0,1],
            "marker_corners_px": {**{str(i): c.tolist() for i,c in zip((10,11,12,13),fixed)},
                "0": self.square.tolist(), "1": (self.square + [30,0]).tolist()}}

    def test_center(self):
        np.testing.assert_allclose(center(self.square), [25,25])

    def test_ground(self):
        np.testing.assert_allclose(self.loc.ground_xy([[20.,30.]]), [[20,30]])

    def test_robot_offsets(self):
        p = self.loc.estimate_robot("0", self.square)
        self.assertAlmostEqual(p["robot_heading_deg"], 90)
        self.assertAlmostEqual(p["x_cm"], 25)
        self.assertAlmostEqual(p["marker_size_max_error_percent"], 0)

    def test_frame_never_authorizes(self):
        r = self.loc.estimate_frame(self.record)
        self.assertTrue(r["experimental_geometry_pass"])
        self.assertTrue(r["historical_baseline_alert"])
        self.assertFalse(r["localization_valid"])
        self.assertFalse(r["navigation_authorized"])

    def test_duplicate(self):
        self.record["detected_ids"].append(1)
        with self.assertRaises(ValueError):
            self.loc.estimate_frame(self.record)

    def test_crop(self):
        self.record["scaler_crop"] = "wrong"
        with self.assertRaises(ValueError):
            self.loc.estimate_frame(self.record)

    def test_drift_last_axis(self):
        a = np.zeros((4,4,2)); b = a.copy(); b[0,0] = [3,4]
        self.assertAlmostEqual(drift(a,b)["maximum_px"], 5)
        self.assertAlmostEqual(drift(a,b)["rms_px"], 1.25)

    def test_drift_limits(self):
        a = np.zeros((4,4,2))
        self.assertTrue(drift(a, a+[3,0])["pass"])
        self.assertFalse(drift(a,a+[3.01,0])["pass"])
        b = a.copy(); b[0,0] = [6.01,0]
        self.assertFalse(drift(a,b)["pass"])

    def test_invalid_matrix(self):
        with self.assertRaises(ValueError):
            matrix(np.zeros((3,3)))

    def test_projective_pole(self):
        h = np.array([[1.,0,0],[0,1,0],[1,0,-1]])
        with self.assertRaises(ValueError):
            project([[1,2]], h)

    def test_degenerate_marker(self):
        with self.assertRaises(ValueError):
            center(np.zeros((4,2)))

    def test_size_failure(self):
        self.record["marker_corners_px"]["1"] = (self.square * 2).tolist()
        self.assertFalse(self.loc.estimate_frame(self.record)["marker_size_pass"])


if __name__ == "__main__":
    unittest.main()

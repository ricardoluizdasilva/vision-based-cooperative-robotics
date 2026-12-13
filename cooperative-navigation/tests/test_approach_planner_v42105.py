"""Experimental approach planner regression tests."""

import copy
import unittest

from src.navigation.approach_planner_v42105 import (
    evaluate_forward,
)
from src.navigation.clearance_model_v42105 import (
    ClearanceModel,
)
from src.navigation.experimental_motion_model import (
    ExperimentalMotionModel,
)
from src.navigation.geometry_safety_v42105 import (
    Footprint,
)


class TestApproachPlannerV42105(unittest.TestCase):

    def setUp(self):

        self.poses = {
            "0": {
                "x_cm": 25.6,
                "y_cm": 55.0,
                "robot_heading_deg": 85.7,
            },
            "1": {
                "x_cm": 70.1,
                "y_cm": 51.7,
                "robot_heading_deg": 90.0,
            },
        }

        self.footprints = {
            "0": Footprint(5.6, 5.2, 5.5, 5.5),
            "1": Footprint(10.8, 12.7, 8.0, 8.0),
        }

        self.targets = {
            "cup": {
                "measured_center_cm": [29.0, 84.0],
                "nominal_radius_cm": 5.75,
            },
            "coca_cola": {
                "measured_center_cm": [74.0, 84.0],
                "nominal_radius_cm": 2.6,
            },
        }

        self.models = {
            "0": ClearanceModel(
                -0.9766267015599968,
                74.13056902743556,
                45.186732,
                64.641453,
                0.46317648639132614,
            ),
            "1": ClearanceModel(
                -1.007533643909777,
                69.57326391090682,
                43.247453,
                59.127816,
                0.44158030764589995,
            ),
        }

        self.motion = {
            "0": ExperimentalMotionModel(
                "config/robots/"
                "motion_model_thymio_v409.json"
            ),
            "1": ExperimentalMotionModel(
                "config/robots/"
                "motion_model_keyestudio_v407.json"
            ),
        }

    def evaluate(self, rid, poses=None):

        return evaluate_forward(
            robot_id=rid,
            poses=self.poses if poses is None else poses,
            motion_model=self.motion[rid],
            footprints=self.footprints,
            targets=self.targets,
            clearance_model=self.models[rid],
        )

    def assert_rejected(self, result, reason=None):

        self.assertEqual(result["action"], "STOP")
        self.assertFalse(result["candidate_accepted"])
        self.assertFalse(
            result["physical_motion_authorized"]
        )

        if reason is not None:
            self.assertEqual(result["reason"], reason)

    def test_valid_candidates(self):

        for rid in ("0", "1"):

            with self.subTest(robot=rid):

                result = self.evaluate(rid)

                self.assertEqual(
                    result["action"], "FORWARD"
                )

                self.assertTrue(
                    result["candidate_accepted"]
                )

                self.assertGreaterEqual(
                    result[
                        "candidate_continuous_margin_cm"
                    ],
                    0.5,
                )

                self.assertFalse(
                    result["physical_motion_authorized"]
                )

    def test_wrong_heading(self):

        for rid in ("0", "1"):

            with self.subTest(robot=rid):

                poses = copy.deepcopy(self.poses)
                poses[rid]["robot_heading_deg"] = 270

                self.assert_rejected(
                    self.evaluate(rid, poses),
                    "HEADING_OUTSIDE_CORRIDOR",
                )

    def test_outside_model_domain(self):

        for rid in ("0", "1"):

            with self.subTest(robot=rid):

                poses = copy.deepcopy(self.poses)

                poses[rid]["y_cm"] = (
                    self.models[rid].maximum_y_cm + 1
                )

                self.assert_rejected(
                    self.evaluate(rid, poses),
                    "MODEL_DOMAIN_EXCEEDED",
                )

    def test_arena_boundary(self):

        for rid, x in (("0", 3.0), ("1", 97.0)):

            with self.subTest(robot=rid):

                poses = copy.deepcopy(self.poses)
                poses[rid]["x_cm"] = x

                self.assert_rejected(
                    self.evaluate(rid, poses),
                    "GEOMETRIC_MARGIN",
                )

    def test_insufficient_robot_separation(self):

        poses = copy.deepcopy(self.poses)

        poses["1"]["x_cm"] = (
            poses["0"]["x_cm"] + 20
        )

        self.assert_rejected(
            self.evaluate("0", poses),
            "GEOMETRIC_MARGIN",
        )

    def test_insufficient_object_clearance(self):

        self.targets["cup"][
            "measured_center_cm"
        ] = [26.0, 65.0]

        self.assert_rejected(
            self.evaluate("0"),
            "GEOMETRIC_MARGIN",
        )

    def test_missing_robot(self):

        poses = copy.deepcopy(self.poses)
        del poses["1"]

        with self.assertRaises((KeyError, ValueError)):
            self.evaluate("0", poses)

    def test_nonfinite_position(self):

        poses = copy.deepcopy(self.poses)
        poses["0"]["x_cm"] = float("nan")

        try:
            result = self.evaluate("0", poses)

        except (ValueError, RuntimeError):
            return

        self.assert_rejected(result)

    def test_nonfinite_heading(self):

        poses = copy.deepcopy(self.poses)
        poses["0"]["robot_heading_deg"] = float("nan")

        self.assert_rejected(
            self.evaluate("0", poses)
        )

    def test_transit_without_extrapolation(self):

        poses = copy.deepcopy(self.poses)

        poses["0"]["y_cm"] = 30.0
        poses["1"]["y_cm"] = 30.0

        for rid in ("0", "1"):

            with self.subTest(robot=rid):

                result = self.evaluate(rid, poses)

                self.assertEqual(
                    result["action"], "FORWARD"
                )

                self.assertEqual(
                    result["phase"],
                    "GEOMETRIC_TRANSIT",
                )

                self.assertIsNone(
                    result["predicted_clearance_cm"]
                )

    def test_input_poses_not_modified(self):

        original = copy.deepcopy(self.poses)

        self.evaluate("0")
        self.evaluate("1")

        self.assertEqual(self.poses, original)


if __name__ == "__main__":
    unittest.main()

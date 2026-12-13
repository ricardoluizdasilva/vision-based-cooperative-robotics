"""Synthetic offline tests; no camera, network or motor access."""
import copy
import math
import unittest
from src.navigation.geometry_safety_v42105 import Footprint
from src.navigation import conservative_supervisor_v42105 as old
from src.navigation import conservative_supervisor_v422 as new


def pose(x, y, h=90):
    return dict(x_cm=x, y_cm=y, robot_heading_deg=h)


class SupervisorTests(unittest.TestCase):
    def setUp(self):
        self.bodies = {"0": Footprint(5.6, 5.2, 5.5, 5.5),
                       "1": Footprint(10.8, 12.7, 8, 8)}
        self.poses = {"0": pose(22, 30), "1": pose(70, 30)}
        self.targets = {"cup": dict(measured_center_cm=[29, 84], nominal_radius_cm=5.75),
                        "coca_cola": dict(measured_center_cm=[74, 84], nominal_radius_cm=2.6)}

    def decision(self, rid, after):
        return dict(robot_id=rid, action="FORWARD", candidate_accepted=True,
                    predicted_pose=after, physical_motion_authorized=False)

    def test_static_never_weaker(self):
        for y in (30, 40, 50, 60):
            p = copy.deepcopy(self.poses)
            p["1"]["y_cm"] = y
            a = old.evaluate_static(p, self.bodies, self.targets)
            b = new.evaluate_static(p, self.bodies, self.targets)
            for k, v in a["constraints_cm"].items():
                self.assertLessEqual(b["constraints_cm"][k], v)

    def test_angular_increment(self):
        a = old.evaluate_static(self.poses, self.bodies, self.targets)
        b = new.evaluate_static(self.poses, self.bodies, self.targets)
        delta = 2*self.bodies["1"].bounding_radius*(math.sin(math.radians(4))-math.sin(math.radians(2.5)))
        self.assertAlmostEqual(a["constraints_cm"]["1:BOUNDARY"]-b["constraints_cm"]["1:BOUNDARY"], delta)
        self.assertAlmostEqual(a["constraints_cm"]["1:OBJECT:cup"]-b["constraints_cm"]["1:OBJECT:cup"], delta)
        self.assertEqual(a["constraints_cm"]["0:BOUNDARY"], b["constraints_cm"]["0:BOUNDARY"])
        self.assertEqual(a["constraints_cm"]["1:ROBOT_SEPARATION"], b["constraints_cm"]["1:ROBOT_SEPARATION"])

    def test_nominal_candidate(self):
        r = new.evaluate_candidate("1", self.poses, self.decision("1", pose(70, 31)), self.bodies, self.targets)
        self.assertTrue(r["candidate_accepted"])
        self.assertFalse(r["physical_motion_authorized"])
        self.assertFalse(r["navigation_authorized"])

    def test_stricter_candidate_stop(self):
        p = {"0": pose(25, 30), "1": pose(70, 103.65)}
        d = self.decision("1", pose(70, 104.65))
        a = old.evaluate_candidate("1", p, d, self.bodies, {})
        b = new.evaluate_candidate("1", p, d, self.bodies, {})
        self.assertTrue(a["candidate_accepted"])
        self.assertFalse(b["candidate_accepted"])
        self.assertEqual(b["action"], "STOP")

    def test_original_rejection_preserved(self):
        d = dict(robot_id="1", action="STOP", candidate_accepted=False, reason="CLEARANCE_THRESHOLD")
        r = new.evaluate_candidate("1", self.poses, d, self.bodies, self.targets)
        self.assertFalse(r["candidate_accepted"])
        self.assertEqual(r["reason"], "CLEARANCE_THRESHOLD")

    def test_excessive_step_rejected(self):
        with self.assertRaises(RuntimeError):
            new.evaluate_candidate("1", self.poses, self.decision("1", pose(70, 33)), self.bodies, self.targets)

    def test_turn_rejected(self):
        d = self.decision("1", pose(70, 31)); d["action"] = "TURN_RIGHT"
        with self.assertRaises(RuntimeError):
            new.evaluate_candidate("1", self.poses, d, self.bodies, self.targets)

    def test_nonfinite_rejected(self):
        self.poses["1"]["x_cm"] = float("nan")
        with self.assertRaisesRegex((RuntimeError, ValueError), "NONFINITE_POSE"):
            new.evaluate_static(self.poses, self.bodies, self.targets)

    def test_inputs_preserved(self):
        p = copy.deepcopy(self.poses)
        d = self.decision("1", pose(70, 31)); d0 = copy.deepcopy(d)
        new.evaluate_candidate("1", self.poses, d, self.bodies, self.targets)
        self.assertEqual(p, self.poses); self.assertEqual(d0, d)

if __name__ == "__main__":
    unittest.main()

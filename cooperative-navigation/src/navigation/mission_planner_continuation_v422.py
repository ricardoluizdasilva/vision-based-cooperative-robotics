"""EXP64D2: dual prediction check; offline only, never authorizes motion."""
import copy
import math
from src.navigation.mission_planner_v422 import MissionPlannerV422

SCALES = {"0": 1.04, "1": 1.48}

class ContinuationPlanner(MissionPlannerV422):
    def __init__(self, supervisor, predict, motion, bodies, targets, observed, center):
        super().__init__(supervisor, predict, motion, bodies,
                         {"coca_cola": copy.deepcopy(targets["coca_cola"])},
                         {"coca_cola": copy.deepcopy(observed["coca_cola"])})
        if len(center) != 2 or not all(math.isfinite(x) for x in center):
            raise RuntimeError("INVALID_GOAL")
        self.center = tuple(center)

    def distance(self, rid, pose):
        if rid == "1":
            return math.dist((pose["x_cm"], pose["y_cm"]), self.center)
        return super().distance(rid, pose)

    def decide(self, rid, poses):
        result = super().decide(rid, poses)
        if result["action"] != "FORWARD":
            return result
        before = poses[rid]
        amplified = copy.deepcopy(result["predicted_pose"])
        for k in ("x_cm", "y_cm"):
            amplified[k] = before[k] + SCALES[rid] * (amplified[k] - before[k])
        result["amplified_pose"] = amplified
        result["amplified_evaluations"] = {}
        def reject(reason):
            result.update(action="STOP", reason=reason, candidate_accepted=False,
                          conservative_pass=False)
            return result
        if not all(math.isfinite(amplified[k]) for k in ("x_cm", "y_cm", "robot_heading_deg")):
            raise RuntimeError("NONFINITE_AMPLIFIED_POSE")
        if self.distance(rid, before) - self.distance(rid, amplified) < .2:
            return reject("AMPLIFIED_INSUFFICIENT_PROGRESS")
        margins = [result["conservative_margin_cm"]]
        for name, objects in self.scenes.items():
            candidate = dict(robot_id=rid, action="FORWARD", candidate_accepted=True,
                             predicted_pose=copy.deepcopy(amplified), physical_motion_authorized=False)
            try:
                q = self.supervisor.evaluate_candidate(rid, poses, candidate, self.bodies, objects)
            except RuntimeError as exc:
                if str(exc) != "INVALID_CANDIDATE_MOTION":
                    raise
                return reject("AMPLIFIED_MOTION_ENVELOPE_LIMIT")
            if q["physical_motion_authorized"] is not False or q["navigation_authorized"] is not False:
                raise RuntimeError("UNEXPECTED_AUTHORIZATION")
            result["amplified_evaluations"][name] = q
            if q["candidate_accepted"] is not True or q["conservative_pass"] is not True:
                return reject("AMPLIFIED_GEOMETRIC_MARGIN:" + name + ":" + str(q.get("dominant_constraint")))
            if q["action"] != "FORWARD" or not math.isfinite(q["conservative_margin_cm"]):
                raise RuntimeError("INVALID_AMPLIFIED_RESULT")
            margins.append(q["conservative_margin_cm"])
        result["nominal_margin_cm"] = margins[0]
        result["conservative_margin_cm"] = min(margins)
        return result

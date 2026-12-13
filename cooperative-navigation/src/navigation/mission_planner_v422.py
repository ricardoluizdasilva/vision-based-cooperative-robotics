"""EXP64A offline mission planning. No actuator or network access."""

import copy
import math

RIDS = ("0", "1")

TARGET_FOR = {
    "0": "coca_cola",
    "1": "cup",
}


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


class MissionPlannerV422:

    def __init__(
        self, supervisor, predict, motion,
        bodies, targets, observed,
    ):
        self.supervisor = supervisor
        self.predict = predict
        self.motion = motion
        self.bodies = bodies
        self.targets = targets

        self.scenes = {
            "MEASURED": targets,
            "OBSERVED_HISTORICAL": observed,
        }

    def distance(self, rid, pose):

        target = self.targets[
            TARGET_FOR[rid]
        ]["measured_center_cm"]

        return math.dist(
            (pose["x_cm"], pose["y_cm"]),
            target,
        )

    def validate_scene(self, poses):

        require(
            set(poses) == set(RIDS),
            "INVALID_ROBOT_SET",
        )

        for p in poses.values():

            require(
                all(math.isfinite(p[k]) for k in (
                    "x_cm", "y_cm",
                    "robot_heading_deg",
                )),
                "NONFINITE_POSE",
            )

        checks = {}

        for name, objects in self.scenes.items():

            result = self.supervisor.evaluate_static(
                poses, self.bodies, objects,
            )

            require(
                result["physical_motion_authorized"] is False
                and result["navigation_authorized"] is False,
                "UNEXPECTED_AUTHORIZATION",
            )

            require(
                result["conservative_pass"] is True,
                "STATIC_REJECTED:" + name,
            )

            checks[name] = result

        return checks

    def decide(self, rid, poses):

        require(rid in RIDS, "INVALID_ROBOT")

        self.validate_scene(poses)

        before = poses[rid]

        after = self.predict(
            self.motion[rid], before,
        )

        result = {
            "robot_id": rid,
            "action": "STOP",
            "candidate_accepted": False,
            "conservative_pass": False,
            "physical_motion_authorized": False,
            "navigation_authorized": False,
            "predicted_pose": after,
            "evaluations": {},
        }

        require(
            all(math.isfinite(after[k]) for k in (
                "x_cm", "y_cm",
                "robot_heading_deg",
            )),
            "NONFINITE_PREDICTION",
        )

        if not (
            80 <= before["robot_heading_deg"] <= 100
            and 80 <= after["robot_heading_deg"] <= 100
        ):
            result["reason"] = "HEADING_LIMIT"
            return result

        progress = (
            self.distance(rid, before)
            - self.distance(rid, after)
        )

        result["predicted_progress_cm"] = progress

        if progress < 0.2:

            result["reason"] = "INSUFFICIENT_TARGET_PROGRESS"
            return result

        candidate = {
            "robot_id": rid,
            "action": "FORWARD",
            "candidate_accepted": True,
            "predicted_pose": after,
            "physical_motion_authorized": False,
        }

        margins = []

        for name, objects in self.scenes.items():

            try:

                q = self.supervisor.evaluate_candidate(
                    rid, poses,
                    copy.deepcopy(candidate),
                    self.bodies, objects,
                )

            except RuntimeError as exc:

                if str(exc) != "INVALID_CANDIDATE_MOTION":
                    raise

                result["reason"] = "MOTION_ENVELOPE_LIMIT"
                return result

            require(
                q["physical_motion_authorized"] is False
                and q["navigation_authorized"] is False,
                "UNEXPECTED_AUTHORIZATION",
            )

            result["evaluations"][name] = q

            if not (
                q["candidate_accepted"] is True
                and q["conservative_pass"] is True
            ):

                result["reason"] = (
                    "GEOMETRIC_MARGIN:" + name + ":"
                    + str(q.get("dominant_constraint"))
                )

                return result

            require(
                q["action"] == "FORWARD",
                "INVALID_ACCEPTED_ACTION",
            )

            margins.append(
                q["conservative_margin_cm"]
            )

        result.update(
            action="FORWARD",
            reason="CANDIDATE_ACCEPTED",
            candidate_accepted=True,
            conservative_pass=True,
            conservative_margin_cm=min(margins),
        )

        return result

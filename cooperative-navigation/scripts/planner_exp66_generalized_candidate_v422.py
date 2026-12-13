"""EXP65F physical-decision candidate.

Read-only planning.
No actuator access.
No physical authorization.
"""

import math

from planner_exp65e_simulated import build
from simular_exp61g_v422 import Footprint

from src.navigation import (
    conservative_supervisor_v422 as s0,
)

import json

RIDS = ("0", "1")

LIMITS = {
    "0": 6.0,
    "1": 12.0,
}

MAX_ACTIONS = 25


class GeneralizedDecisionCandidate:

    def __init__(self, root, integrated):
        self.decide, self.reached, self.clearance, self.distance, self.estimate = (
            build(root, integrated)
        )

        config = json.loads(
            (root / "config/robots/physical_geometry_v42105.json")
            .read_text()
        )

        self.bodies = {
            rid: Footprint(*(
                config["robots"][rid][key + "_cm"]
                for key in ("front", "rear", "left", "right")
            ))
            for rid in RIDS
        }

        self.scenes = {
            name: {
                "coca_cola": {
                    "measured_center_cm": center,
                    "nominal_radius_cm": 2.6,
                }
            }
            for name, center
            in integrated["scene_centers"].items()
        }

    def evaluate(self, row, rid, attempts):
        result = {
            "robot_id": rid,
            "action": "STOP",
            "candidate_accepted": False,
            "safety_accepted": False,
            "physical_motion_authorized": False,
            "navigation_authorized": False,
            "estimated_goal": False,
            "reason": None,
        }

        if rid not in RIDS:
            result["reason"] = "INVALID_ROBOT"
            return result

        if (
            row["experimental_geometry_pass"] is not True
            or row["inside_arena"] is not True
        ):
            result["reason"] = "INVALID_GEOMETRY"
            return result

        poses = row["robots"]

        for r in RIDS:
            p = poses[r]

            if not all(
                math.isfinite(p[key])
                for key in (
                    "x_cm",
                    "y_cm",
                    "robot_heading_deg",
                    "marker_size_max_error_percent",
                )
            ):
                result["reason"] = "NONFINITE_POSE:" + r
                return result

            if not (
                0 <= p["marker_size_max_error_percent"]
                <= LIMITS[r]
            ):
                result["reason"] = "DIMENSIONAL_BLOCK:" + r
                return result

        result["static_supervisor"] = {
            name: s0.evaluate_static(
                poses, self.bodies, targets
            )
            for name, targets in self.scenes.items()
        }

        result["estimated_goal"] = bool(
            self.reached(rid, poses[rid])
        )

        if result["estimated_goal"]:
            result["reason"] = "ESTIMATED_GOAL"
            return result

        if attempts >= MAX_ACTIONS:
            result["reason"] = "PULSE_BUDGET"
            return result

        try:
            candidate = self.decide(rid, poses)
        except RuntimeError as exc:
            result["reason"] = str(exc)
            return result

        result["candidate"] = candidate

        if candidate["action"] in (
            "TURN_LEFT", "TURN_RIGHT"
        ):
            from rotation_envelope_exp66_r2_v422 import (
                evaluate_rotation,
            )

            rotation = evaluate_rotation(
                rid,
                poses,
                candidate,
                self.bodies,
                self.scenes,
            )

            result["rotation_evaluation"] = rotation

            result["candidate_accepted"] = (
                rotation["candidate_accepted"]
            )

            result["safety_accepted"] = (
                rotation["conservative_pass"]
            )

            result["rotation_sweep_certified"] = False

            if not result["safety_accepted"]:
                result["reason"] = rotation["reason"]
                return result

            result["proposed_action"] = candidate["action"]
            result["reason"] = "ROTATION_PREFLIGHT_ONLY"

            return result

        if candidate["action"] != "FORWARD":
            result["reason"] = "UNSUPPORTED_ACTION"
            return result

        result["candidate_accepted"] = True

        # Preserve the original supervisor.
        # Evaluate both predicted endpoints.
        evaluations = {}

        for name, targets in self.scenes.items():
            evaluations[name] = {}

            for key in (
                "predicted_pose",
                "amplified_pose",
            ):
                decision = {
                    "robot_id": rid,
                    "action": candidate["action"],
                    "predicted_pose": candidate[key],
                    "candidate_accepted": True,
                    "physical_motion_authorized": False,
                }

                evaluations[name][key] = (
                    s0.evaluate_candidate(
                        rid,
                        poses,
                        decision,
                        self.bodies,
                        targets,
                    )
                )

        result["supervisor_evaluations"] = evaluations

        result["safety_accepted"] = (
            all(
                q["conservative_pass"] is True
                for q in result["static_supervisor"].values()
            )
            and all(
                q["candidate_accepted"] is True
                and q["conservative_pass"] is True
                for scene in evaluations.values()
                for q in scene.values()
            )
        )

        if not result["safety_accepted"]:
            result["reason"] = "ORIGINAL_SUPERVISOR_BLOCK"
            return result

        result["proposed_action"] = candidate["action"]
        result["reason"] = "PREFLIGHT_ONLY"

        return result

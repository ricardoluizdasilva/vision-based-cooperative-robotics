"""Offline-only V422 conservative supervisor. Never authorizes physical motion.

Preserves all V421.0.5 constraints and adds an 8-degree heading envelope
for robot 1. Position/heading uncertainty are simulation assumptions only.
"""
import copy
import math

from src.navigation.geometry_safety_v42105 import analyze_pose
from src.navigation.conservative_supervisor_v42105 import (
    ADDITIONAL_MARGIN_CM, MINIMUM_RESIDUAL_CM, SUBDIVISIONS,
    evaluate_static as legacy_static,
    evaluate_candidate as legacy_candidate,
)

HEADING_UNCERTAINTY_DEG = {"0": 5.0, "1": 8.0}
POSITION_UNCERTAINTY_CM = 5.0


def evaluate_static(poses, footprints, targets):
    """Apply both the original and the explicit V422 geometry constraints."""
    old = legacy_static(poses, footprints, targets)
    constraints = dict(old["constraints_cm"])
    for rid in ("0", "1"):
        result = analyze_pose(
            rid, poses, footprints, targets,
            position_uncertainty=POSITION_UNCERTAINTY_CM,
            extra_clearance=2.0, maximum_step=2.5,
            heading_uncertainty_deg=HEADING_UNCERTAINTY_DEG[rid],
            arena_width=100.0, arena_length=130.0,
        )
        updated = {
            f"{rid}:BOUNDARY": result["boundary_clearance_cm"]
            - result["required_boundary_clearance_cm"] - ADDITIONAL_MARGIN_CM,
            f"{rid}:ROBOT_SEPARATION": result["robot_separation_cm"]
            - result["required_robot_separation_cm"] - 2 * ADDITIONAL_MARGIN_CM,
        }
        for name, obj in result["objects"].items():
            updated[f"{rid}:OBJECT:{name}"] = (
                obj["remaining_margin_cm"] - ADDITIONAL_MARGIN_CM
            )
        for key, value in updated.items():
            if not math.isfinite(value):
                raise RuntimeError("NONFINITE_V422_CONSTRAINT")
            constraints[key] = min(constraints[key], value)
    dominant = min(constraints, key=constraints.get)
    margin = constraints[dominant]
    return {
        "constraints_cm": constraints,
        "dominant_constraint": dominant,
        "minimum_margin_cm": margin,
        "legacy_minimum_margin_cm": old["minimum_margin_cm"],
        "conservative_pass": old["conservative_pass"] and margin >= MINIMUM_RESIDUAL_CM,
        "simulation_only": True,
        "uncertainty_bound_certified": False,
        "physical_motion_authorized": False,
        "navigation_authorized": False,
    }


def evaluate_candidate(robot_id, poses, decision, footprints, targets):
    """Retain legacy FORWARD/corridor checks and tighten the sampled sweep."""
    result = legacy_candidate(robot_id, poses, decision, footprints, targets)
    result.update(simulation_only=True, physical_motion_authorized=False,
                  navigation_authorized=False, uncertainty_bound_certified=False)
    if result["candidate_accepted"] is not True:
        return result
    before, after = poses[robot_id], result["predicted_pose"]
    dx = after["x_cm"] - before["x_cm"]
    dy = after["y_cm"] - before["y_cm"]
    rotation = (after["robot_heading_deg"] - before["robot_heading_deg"] + 180) % 360 - 180
    minimum, dominant = math.inf, None
    for i in range(SUBDIVISIONS + 1):
        ratio = i / SUBDIVISIONS
        scene = copy.deepcopy(poses)
        scene[robot_id].update(
            x_cm=before["x_cm"] + ratio * dx,
            y_cm=before["y_cm"] + ratio * dy,
            robot_heading_deg=(before["robot_heading_deg"] + ratio * rotation) % 360,
        )
        static = evaluate_static(scene, footprints, targets)
        if static["minimum_margin_cm"] < minimum:
            minimum = static["minimum_margin_cm"]
            dominant = static["dominant_constraint"]
    allowance = (math.hypot(dx, dy) + footprints[robot_id].bounding_radius
                 * abs(math.radians(rotation))) / SUBDIVISIONS
    margin = minimum - allowance
    if result["conservative_margin_cm"] < margin:
        margin = result["conservative_margin_cm"]
        dominant = result["dominant_constraint"]
    result.update(conservative_margin_cm=margin, dominant_constraint=dominant,
                  conservative_pass=margin >= MINIMUM_RESIDUAL_CM)
    if not result["conservative_pass"]:
        result.update(action="STOP", reason="GEOMETRIC_MARGIN", candidate_accepted=False)
    return result

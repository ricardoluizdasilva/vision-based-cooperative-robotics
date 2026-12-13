"""Read-only experimental Keyestudio rotation envelope. No actuation.

The assumed continuous bounds are NOT established by endpoint measurements.
All original S0 static constraints are retained, in every scene.
"""
import math
from src.navigation import conservative_supervisor_v422 as s0

MAX_TRANSLATION_CM = 0.5
MAX_ANGLE_DEG = 3.0
MIN_ANGLE_DEG = 0.5


def evaluate_right(poses, candidate, footprints, scenes):
    result = dict(robot_id='1', action='STOP', candidate_accepted=False,
                  conservative_pass=False, physical_motion_authorized=False,
                  navigation_authorized=False, rotation_sweep_certified=False,
                  uncertainty_bound_certified=False, reason=None)
    def reject(reason):
        result['reason'] = reason
        return result
    if set(poses) != {'0','1'} or set(footprints) != {'0','1'}:
        return reject('INVALID_ROBOT_SET')
    if set(scenes) != {'MEASURED','OBSERVED_HISTORICAL','OBSERVED_CURRENT_M4'}:
        return reject('INVALID_SCENE_SET')
    if (candidate.get('action') != 'TURN_RIGHT'
            or candidate.get('physical_motion_authorized') is not False
            or candidate.get('navigation_authorized') is not False):
        return reject('INVALID_ROTATION_CANDIDATE')
    keys = ('x_cm','y_cm','robot_heading_deg')
    for p in poses.values():
        if not all(math.isfinite(p[k]) for k in keys):
            return reject('NONFINITE_POSE')
    before = poses['1']
    endpoints = {}
    for key in ('predicted_pose','amplified_pose'):
        after = candidate[key]
        if not all(math.isfinite(after[k]) for k in keys):
            return reject('NONFINITE_CANDIDATE')
        d = math.hypot(after['x_cm']-before['x_cm'], after['y_cm']-before['y_cm'])
        a = (after['robot_heading_deg']-before['robot_heading_deg']+180)%360-180
        endpoints[key] = dict(displacement_cm=d, rotation_deg=a)
        if not (-MAX_ANGLE_DEG <= a <= -MIN_ANGLE_DEG and d <= MAX_TRANSLATION_CM):
            return reject('ROTATION_ENDPOINT_OUTSIDE_EXPERIMENTAL_ENVELOPE')
    # Hausdorff displacement of any point of the rotating rectangle, provided
    # the center and angle remain within these bounds THROUGHOUT the impulse.
    # Static S0 already accounts for assumed localization uncertainty, extra
    # clearance, step allowance and additional margins. Deduct this extra
    # envelope globally, even for constraints that do not depend on robot 1.
    allowance = MAX_TRANSLATION_CM + 2*footprints['1'].bounding_radius*math.sin(math.radians(MAX_ANGLE_DEG)/2)
    evaluations = {}
    for name, targets in scenes.items():
        q = s0.evaluate_static(poses, footprints, targets)
        margin = q['minimum_margin_cm'] - allowance
        evaluations[name] = dict(static_margin_cm=q['minimum_margin_cm'],
                                 envelope_margin_cm=margin,
                                 dominant_constraint=q['dominant_constraint'],
                                 passed=q['conservative_pass'] is True and margin>=s0.MINIMUM_RESIDUAL_CM)
    result.update(endpoint_metrics=endpoints, assumed_max_translation_cm=MAX_TRANSLATION_CM,
                  assumed_max_angle_deg=MAX_ANGLE_DEG, envelope_allowance_cm=allowance,
                  scenes=evaluations, minimum_margin_cm=min(q['envelope_margin_cm'] for q in evaluations.values()))
    if not all(q['passed'] for q in evaluations.values()):
        return reject('ROTATION_ENVELOPE_GEOMETRIC_MARGIN')
    result.update(candidate_accepted=True, conservative_pass=True, reason='ROTATION_PREFLIGHT_ONLY', proposed_action='TURN_RIGHT')
    return result

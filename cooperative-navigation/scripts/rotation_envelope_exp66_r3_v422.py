"""Read-only experimental two-robot rotation envelope. No actuation.

The assumed continuous bounds are NOT established by endpoint measurements.
All original S0 static constraints are retained, in every scene.
"""
import math
from src.navigation import conservative_supervisor_v422 as s0

# (minimum signed endpoint angle, maximum signed endpoint angle,
# assumed maximum translation throughout the impulse).
# These are experimental assumptions, NOT certified continuous bounds.
from types import MappingProxyType
LIMITS = MappingProxyType({
    ('0', 'TURN_LEFT'): (12.0, 22.0, 1.0),
    ('0', 'TURN_RIGHT'): (-22.0, -12.0, 1.0),
    ('1', 'TURN_LEFT'): (1.0, 5.0, 0.5),
    ('1', 'TURN_RIGHT'): (-3.0, -0.5, 0.5),
})


def evaluate_rotation(robot_id, poses, candidate, footprints, scenes):
    result = dict(robot_id=robot_id, action='STOP', candidate_accepted=False,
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
    if not isinstance(candidate, dict):
        return reject('INVALID_ROTATION_CANDIDATE')
    action = candidate.get('action')
    if not isinstance(action, str):
        return reject('INVALID_ROTATION_CANDIDATE')
    if robot_id not in ('0', '1'):
        return reject('INVALID_ROBOT_ID')
    if ((robot_id, action) not in LIMITS
            or candidate.get('robot_id', robot_id) != robot_id
            or candidate.get('physical_motion_authorized') is not False
            or candidate.get('navigation_authorized') is not False):
        return reject('INVALID_ROTATION_CANDIDATE')
    keys = ('x_cm','y_cm','robot_heading_deg')
    for p in poses.values():
        if not isinstance(p, dict) or not all(type(p.get(k)) in (int, float) and math.isfinite(p[k]) for k in keys):
            return reject('NONFINITE_POSE')
    minimum_angle, maximum_angle, max_translation = LIMITS[(robot_id, action)]
    max_angle = max(abs(minimum_angle), abs(maximum_angle))
    before = poses[robot_id]
    endpoints = {}
    for key in ('predicted_pose','amplified_pose'):
        after = candidate.get(key)
        if not isinstance(after, dict) or not all(type(after.get(k)) in (int, float) and math.isfinite(after[k]) for k in keys):
            return reject('NONFINITE_CANDIDATE')
        d = math.hypot(after['x_cm']-before['x_cm'], after['y_cm']-before['y_cm'])
        a = (after['robot_heading_deg']-before['robot_heading_deg']+180)%360-180
        endpoints[key] = dict(displacement_cm=d, rotation_deg=a)
        if not (minimum_angle <= a <= maximum_angle and d <= max_translation):
            return reject('ROTATION_ENDPOINT_OUTSIDE_EXPERIMENTAL_ENVELOPE')
    # Hausdorff displacement of any point of the rotating rectangle, provided
    # the center and angle remain within these bounds THROUGHOUT the impulse.
    # Static S0 already accounts for assumed localization uncertainty, extra
    # clearance, step allowance and additional margins. Deduct the extra
    # envelope from affected constraints only; preserve stationary constraints.
    radius = footprints[robot_id].bounding_radius
    if not math.isfinite(radius) or radius <= 0:
        return reject('INVALID_FOOTPRINT')
    allowance = max_translation + 2*radius*math.sin(math.radians(max_angle)/2)
    evaluations = {}
    for name, targets in scenes.items():
        q = s0.evaluate_static(poses, footprints, targets)
        # Only the moving body changes. Both separation constraints depend
        # on both robots; retain the full allowance there as well.
        constraints = q['constraints_cm']
        expected = {f'{r}:BOUNDARY' for r in ('0','1')} | {f'{r}:ROBOT_SEPARATION' for r in ('0','1')} | {f'{r}:OBJECT:{obj}' for r in ('0','1') for obj in targets}
        if set(constraints) != expected or not all(math.isfinite(v) for v in constraints.values()):
            return reject('INVALID_STATIC_CONSTRAINT_SET')
        adjusted = {}
        deductions = {}
        for key, value in constraints.items():
            affected = key.startswith(robot_id+':') or key.endswith(':ROBOT_SEPARATION')
            deductions[key] = allowance if affected else 0.0
            adjusted[key] = value - deductions[key]
        dominant = min(adjusted, key=adjusted.get)
        margin = adjusted[dominant]
        evaluations[name] = dict(static_margin_cm=q['minimum_margin_cm'],
                                 envelope_margin_cm=margin,
                                 dominant_constraint=dominant,
                                 static_constraints_cm=constraints,
                                 deductions_cm=deductions,
                                 envelope_constraints_cm=adjusted,
                                 passed=q['conservative_pass'] is True and margin>=s0.MINIMUM_RESIDUAL_CM)
    result.update(endpoint_metrics=endpoints, assumed_max_translation_cm=max_translation,
                  assumed_max_angle_deg=max_angle, endpoint_angle_limits_deg=[minimum_angle, maximum_angle], envelope_allowance_cm=allowance,
                  scenes=evaluations, minimum_margin_cm=min(q['envelope_margin_cm'] for q in evaluations.values()))
    if not all(q['passed'] for q in evaluations.values()):
        return reject('ROTATION_ENVELOPE_GEOMETRIC_MARGIN')
    result.update(candidate_accepted=True, conservative_pass=True, reason='ROTATION_PREFLIGHT_ONLY', proposed_action=action)
    return result


def evaluate_right(poses, candidate, footprints, scenes):
    """Compatibility wrapper, strictly limited to Keyestudio RIGHT."""
    if not isinstance(candidate, dict) or candidate.get('action') != 'TURN_RIGHT':
        return evaluate_rotation('1', poses, {}, footprints, scenes)
    return evaluate_rotation('1', poses, candidate, footprints, scenes)

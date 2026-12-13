"""EXP66K candidate adapter. No physical authorization or actuator imports."""
import math
from run_exp66j_offline import OfflinePlanner, RIDS
from src.navigation import conservative_supervisor_v422 as s0
from rotation_envelope_exp66_r3_v422 import evaluate_rotation

LIVE_LIMITS = {'0': 6., '1': 12.}
ACTIONS = ('FORWARD', 'TURN_LEFT', 'TURN_RIGHT')

class CandidatePlanner:
    def __init__(self, root, integrated, corrected=False):
        self.model = OfflinePlanner(root, integrated, corrected)
        self.corrected = corrected

    def evaluate(self, row, rid, attempts=0):
        if rid not in RIDS or type(attempts) is not int or attempts < 0:
            raise ValueError('INVALID_REQUEST')
        if any(row.get(k) is not True for k in ('feedback_checks_pass','experimental_geometry_pass','inside_arena')) or any(row.get(k) is not False for k in ('navigation_authorized','localization_valid')):
            raise RuntimeError('INVALID_SHADOW_FEEDBACK')
        poses = row['robots']
        for r in RIDS:
            p = poses[r]
            if p.get('inside_arena') is not True or not all(math.isfinite(p[k]) for k in ('x_cm','y_cm','robot_heading_deg','marker_size_max_error_percent')):
                raise RuntimeError('INVALID_POSE:'+r)
            if not 0 <= p['marker_size_max_error_percent'] <= LIVE_LIMITS[r]:
                raise RuntimeError('LIVE_DIMENSIONAL_BLOCK:'+r)
        q = self.model.evaluate(poses, rid)
        a = q['action']
        d = dict(robot_id=rid, action='STOP', proposed_action=None, candidate_accepted=False,
                 safety_accepted=False, estimated_goal=q['state']=='GOAL_ESTIMATED', reason=q['reason'],
                 physical_motion_authorized=False, navigation_authorized=False, goal_verified=False,
                 hypothesis_only=self.corrected, rotation_sweep_certified=False,
                 static_supervisor={n:s0.evaluate_static(poses,self.model.bodies,g) for n,g in self.model.scenes.items()},
                 original_static_supervisor={n:s0.evaluate_static(poses,self.model.bodies,g) for n,g in self.model.original.items()},
                 candidate=None, rotation_evaluation=None, offline=q)
        if not a:
            return d
        if a not in ACTIONS or not math.isfinite(q['margin_cm']) or q['margin_cm'] < .5:
            raise RuntimeError('INVALID_CANDIDATE')
        c=dict(robot_id=rid, action=a, candidate_accepted=True, predicted_pose=q['predicted_pose'], amplified_pose=q['amplified_pose'], margin_cm=q['margin_cm'], physical_motion_authorized=False,navigation_authorized=False)
        if a != 'FORWARD':
            rot=evaluate_rotation(rid,poses,c,self.model.bodies,self.model.scenes)
            if not rot['conservative_pass']:
                raise RuntimeError('ROTATION_RECHECK_FAILED')
            d['rotation_evaluation']=rot
        d.update(proposed_action=a,candidate_accepted=True,safety_accepted=True,candidate=c,reason='OFFLINE_HYPOTHESIS_ONLY' if self.corrected else 'OFFLINE_CANDIDATE_ONLY')
        return d

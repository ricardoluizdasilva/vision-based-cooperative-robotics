"""EXP66J: offline comparison only. No camera, TCP, motor or authorization API.
Physical-center policy is a hypothesis; S0/R3 assumptions remain unchanged.
"""
import copy
import hashlib
import json
import math
from pathlib import Path
from src.navigation.geometry_safety_v42105 import Footprint
from src.navigation import conservative_supervisor_v422 as s0
from src.navigation.experimental_motion_model import ExperimentalMotionModel
from src.navigation.incremental_controller import Action, Pose, normalize_angle
from rotation_envelope_exp66_r3_v422 import evaluate_rotation
from planner_exp66_hysteresis_v422 import AngularHysteresis

BASE = 'exp64_exp66h_rotation_validation_20261213_091135_096105/summary.json'
BASE_SHA = '3191284e75d898e3664c43e9be9fb3f8f3c11c9eb9bce661c358a528cb8203aa'
INTEGRATED = 'exp64d2_integrated_simulated_20261212_205634_277779/summary.json'
INTEGRATED_SHA = 'ca7e4bec496aec22625d83cf3a71c2f8d47c028b576a3c8237bb107638088ebd'
RIDS = ('0', '1')
CENTER = (29., 84.5)
RADIUS = 2.75
SCALES = {'0': 1.04, '1': 1.48}
KEYS = ('x_cm', 'y_cm', 'robot_heading_deg')


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def verified(path, sha):
    raw = path.read_bytes()
    require(hashlib.sha256(raw).hexdigest() == sha, 'HASH_MISMATCH: '+str(path))
    return json.loads(raw)


def geometry(center, radius):
    return {'coca_cola': {'measured_center_cm': list(center), 'nominal_radius_cm': radius}}


class OfflinePlanner:
    def __init__(self, root, integrated, corrected):
        config = json.loads((root/'config/robots/physical_geometry_v42105.json').read_text())
        self.bodies = {r: Footprint(*(config['robots'][r][k+'_cm'] for k in ('front','rear','left','right'))) for r in RIDS}
        self.models = {r: ExperimentalMotionModel(root/'config/robots'/n) for r,n in [('0','motion_model_thymio_v409.json'),('1','motion_model_keyestudio_v407.json')]}
        self.goal = {'0': CENTER, '1': integrated['goal_center_cm']}
        require(tuple(integrated['scene_centers']['MEASURED']) == CENTER, 'CENTER_CHANGED')
        self.original = {n: geometry(c, 2.6) for n,c in integrated['scene_centers'].items()}
        require(set(self.original) == {'MEASURED','OBSERVED_HISTORICAL','OBSERVED_CURRENT_M4'}, 'SCENES_CHANGED')
        self.corrected = corrected
        # R3 requires exactly three named inputs. In corrected mode they are
        # aliases of ONE measured-center hypothesis, not three measurements.
        self.scenes = {n: geometry(CENTER,RADIUS) for n in self.original} if corrected else self.original
        self.hysteresis = AngularHysteresis()

    def clearance(self, p):
        return self.bodies['0'].circle_clearance(*(p[k] for k in KEYS), CENTER, RADIUS)

    def distance(self, rid, p):
        return math.dist((p['x_cm'], p['y_cm']), self.goal[rid])

    def error(self, rid, p):
        x,y = self.goal[rid]
        return normalize_angle(math.degrees(math.atan2(y-p['y_cm'],x-p['x_cm']))-p['robot_heading_deg'])

    def endpoint(self, rid, p, a, scale):
        q = self.models[rid].predict(Pose(*(p[k] for k in KEYS)), a)
        return dict(x_cm=p['x_cm']+scale*(q.x_cm-p['x_cm']), y_cm=p['y_cm']+scale*(q.y_cm-p['y_cm']), robot_heading_deg=q.heading_deg)

    def evaluate(self, poses, rid):
        p = poses[rid]
        static = {n:s0.evaluate_static(poses,self.bodies,g) for n,g in self.scenes.items()}
        base = dict(robot_id=rid, action=None, physical_motion_authorized=False, navigation_authorized=False,
                    goal_verified=False, static_margin_cm=min(q['minimum_margin_cm'] for q in static.values()))
        def stop(state, reason, **kw):
            return dict(base, state=state, reason=reason, **kw)
        if not all(q['conservative_pass'] for q in static.values()):
            return stop('BLOCKED','STATIC_S0')
        e=self.error(rid,p)
        if (rid=='0' and 8<=self.clearance(p)<=12 and abs(e)<=12) or (rid=='1' and self.distance(rid,p)<=2):
            return stop('GOAL_ESTIMATED','MODEL_ONLY')
        actions=[Action.FORWARD]
        if self.hysteresis.update(rid,e):
            actions.insert(0,Action.TURN_LEFT if e>0 else Action.TURN_RIGHT)
        rejected=[]
        for a in actions:
            ends=[self.endpoint(rid,p,a,k) for k in (1.,SCALES[rid])]
            if a==Action.FORWARD and any(self.distance(rid,p)-self.distance(rid,z)<.2 for z in ends):
                rejected.append([a.value,'INSUFFICIENT_PROGRESS']); continue
            if a!=Action.FORWARD and any(abs(self.error(rid,z))>=abs(e) for z in ends):
                rejected.append([a.value,'ANGULAR_ERROR_NOT_REDUCED']); continue
            if rid=='0' and any(self.clearance(z)<8 for z in ends):
                rejected.append([a.value,'GOAL_CLEARANCE_FLOOR']); continue
            if rid=='1' and any(.15465642*z['y_cm']-.91924466>12 for z in ends):
                rejected.append([a.value,'DIMENSIONAL_EXTRAPOLATION_LIMIT']); continue
            c=dict(robot_id=rid, action=a.value,candidate_accepted=True,predicted_pose=ends[0],amplified_pose=ends[1],physical_motion_authorized=False,navigation_authorized=False)
            if a==Action.FORWARD:
                try:
                    checks=[s0.evaluate_candidate(rid,poses,dict(c,predicted_pose=z),self.bodies,g) for z in ends for g in self.scenes.values()]
                except RuntimeError as err:
                    if str(err)!='INVALID_CANDIDATE_MOTION': raise
                    rejected.append([a.value,str(err)]); continue
                passed=all(q['conservative_pass'] for q in checks)
                margin=min(q['conservative_margin_cm'] for q in checks)
            else:
                q=evaluate_rotation(rid,poses,c,self.bodies,self.scenes)
                passed=q['conservative_pass']; margin=q.get('minimum_margin_cm')
            if not passed:
                rejected.append([a.value,'S0_R3_MARGIN',margin]); continue
            return dict(base,state='NAVIGATION',reason='OFFLINE_CANDIDATE',action=a.value,margin_cm=margin,predicted_pose=ends[0],amplified_pose=ends[1],rejected=rejected)
        return stop('APPROACH_BLOCKED' if rid=='0' else 'BLOCKED','NO_ADMISSIBLE_ACTION',rejected=rejected)


def project(root, integrated, initial, corrected):
    planner=OfflinePlanner(root,integrated,corrected)
    poses=copy.deepcopy(initial)
    terminal={}; trace=[]
    for _ in range(25):
        for rid in RIDS:
            if rid in terminal: continue
            q=planner.evaluate(poses,rid)
            q['clearance_thymio_cm']=planner.clearance(poses['0'])
            q['distance_keyestudio_cm']=planner.distance('1',poses['1'])
            trace.append(q)
            if not q['action']:
                terminal[rid]=q['state']; continue
            poses[rid].update(q['predicted_pose'])
        if len(terminal)==2: break
    return dict(policy='PHYSICAL_CENTER_HYPOTHESIS' if corrected else 'ORIGINAL_S0_SCENES',trace=trace,terminal={r:terminal.get(r,'BUDGET_EXHAUSTED') for r in RIDS},final=poses,clearance_thymio_cm=planner.clearance(poses['0']),distance_keyestudio_cm=planner.distance('1',poses['1']),physical_commands_sent=0,navigation_authorized=False,goal_verified=False)


def main():
    root=Path.cwd(); evidence=root/'evidencias/seguranca/v422'
    for name,sha in [('src/navigation/conservative_supervisor_v422.py','91974e04ceefa58ea86c4c64d3b2786a2d4aadc3cc720904786830f489a0b7e6'),('scripts/rotation_envelope_exp66_r3_v422.py','90162a4358eb12462ce1e06e9e0776887071a85987f6c5cade135b8424bb821a'),('scripts/planner_exp66_hysteresis_v422.py','3496e8665164a1d6cc087d54b1183ab6ff9420feb0994e23b3d9ca682c09e8f9')]:
        require(hashlib.sha256((root/name).read_bytes()).hexdigest()==sha,'SOURCE_CHANGED:'+name)
    report=verified(evidence/BASE,BASE_SHA); integrated=verified(evidence/INTEGRATED,INTEGRATED_SHA)
    require(report['result']=='PASS_ENDPOINTS_ONLY' and report['completed_pulses']=={'0':0,'1':1} and report['cleanup_completed'] is True,'BASE_INVALID')
    row=report['rows'][-1]; require(row['frame_id']==6,'FRAME_INVALID')
    for rid,limit in [('0',6),('1',8)]:
        require(row['robots'][rid]['marker_size_max_error_percent']<=limit,'BASE_DIMENSIONAL_REJECTION')
    print('SOURCE AND BASE INTEGRITY: PASS')
    for corrected in (False,True):
        r=project(root,integrated,row['robots'],corrected)
        print(json.dumps(r,indent=2))
        print('POLICY:',r['policy'],'TERMINAL:',r['terminal'],'COUNTS:',{rid:sum(q['robot_id']==rid and q['action'] is not None for q in r['trace']) for rid in RIDS})
    print('OFFLINE ONLY; FUTURE DIMENSIONS NOT MEASURED; NO AUTHORIZATION')

if __name__=='__main__': main()

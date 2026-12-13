"""EXP65E planner: simulation only, U1.0 hypothesis. No actuator access."""
import argparse
import copy
import hashlib
import json
import math
from pathlib import Path
from datetime import datetime
from src.navigation.geometry_safety_v42105 import Footprint
from src.navigation import conservative_supervisor_v422 as s0
from src.navigation.experimental_motion_model import ExperimentalMotionModel
from src.navigation.incremental_controller import Action, Pose, normalize_angle

BASE_SHA = '1e7b450b7d95f51791b762c0be2fc3bcf748a3e2eb3edf252fefeeeded22d8be'
R2_SHA = 'ca7e4bec496aec22625d83cf3a71c2f8d47c028b576a3c8237bb107638088ebd'
RIDS = ('0', '1')
SCALES = {'0': 1.04, '1': 1.48}

def verified(path, sha):
    raw = Path(path).read_bytes()
    if hashlib.sha256(raw).hexdigest() != sha:
        raise RuntimeError('HASH_MISMATCH: ' + str(path))
    return json.loads(raw)

def build(repo, integrated):
    root = repo / 'config/robots'
    config = json.loads((root / 'physical_geometry_v42105.json').read_text())
    bodies = {r: Footprint(*(config['robots'][r][k+'_cm'] for k in ('front','rear','left','right'))) for r in RIDS}
    motion = {r: ExperimentalMotionModel(root / n) for r,n in [('0','motion_model_thymio_v409.json'),('1','motion_model_keyestudio_v407.json')]}
    centers = integrated['scene_centers']
    scenes = {n:{'coca_cola':{'measured_center_cm':c,'nominal_radius_cm':2.6}} for n,c in centers.items()}
    goal = {'0':centers['MEASURED'], '1':integrated['goal_center_cm']}
    def clearance(p):
        return bodies['0'].circle_clearance(p['x_cm'],p['y_cm'],p['robot_heading_deg'],goal['0'],2.6)
    def distance(r,p):
        return math.dist((p['x_cm'],p['y_cm']),goal[r])
    def error(r,p):
        return normalize_angle(math.degrees(math.atan2(goal[r][1]-p['y_cm'],goal[r][0]-p['x_cm']))-p['robot_heading_deg'])
    def reached(r,p):
        return (8 <= clearance(p) <= 12 and abs(error(r,p)) <= 12) if r=='0' else distance(r,p)<=2
    def estimate(p):
        return .15465642*p['y_cm']-.91924466
    def static(poses, name, assumed):
        # All original constraints remain, except the Thymio/own-target
        # constraint in the explicitly hypothetical measured-target case.
        q = s0.evaluate_static(poses,bodies,scenes[name])
        cs = dict(q['constraints_cm'])
        if assumed is not None and name == 'MEASURED':
            # Separate assumed robot and target position error, in cm.
            # Keep original extra, step, angular and additional reserves.
            ang = 2*bodies['0'].bounding_radius*math.sin(math.radians(5)/2)
            cs['0:OBJECT:coca_cola'] = clearance(poses['0']) - (assumed+0.5+2+2.5+ang+3)
        elif assumed is not None:
            # Historical visual centers are not treated as actual obstacle
            # positions for Thymio ONLY in this hypothetical policy.
            # All other constraints remain unchanged.
            del cs['0:OBJECT:coca_cola']
        return min(cs.values())
    def predict(r,p,action,scale):
        z=motion[r].predict(Pose(p['x_cm'],p['y_cm'],p['robot_heading_deg']),action)
        return dict(x_cm=p['x_cm']+scale*(z.x_cm-p['x_cm']),y_cm=p['y_cm']+scale*(z.y_cm-p['y_cm']),robot_heading_deg=z.heading_deg)
    def swept(r,poses,end,assumed):
        start=poses[r]; dx=end['x_cm']-start['x_cm']; dy=end['y_cm']-start['y_cm']; da=normalize_angle(end['robot_heading_deg']-start['robot_heading_deg'])
        vals=[]
        for i in range(21):
            t=i/20; q=copy.deepcopy(poses)
            q[r]=dict(x_cm=start['x_cm']+t*dx,y_cm=start['y_cm']+t*dy,robot_heading_deg=(start['robot_heading_deg']+t*da)%360)
            vals.extend(static(q,n,assumed) for n in scenes)
        return min(vals)-(math.hypot(dx,dy)+bodies[r].bounding_radius*abs(math.radians(da)))/20
    def decide(r, poses):
        if reached(r, poses[r]):
            return None
        old = poses[r]
        e = error(r, old)
        candidates = [Action.FORWARD]
        if abs(e) > (9 if r == '0' else 5):
            candidates = [Action.TURN_LEFT if e > 0 else Action.TURN_RIGHT, Action.FORWARD]
        for action in candidates:
            ends = [predict(r, old, action, scale) for scale in (1, SCALES[r])]
            if action == Action.FORWARD and any(distance(r, old)-distance(r,z)<.2 for z in ends): continue
            if action != Action.FORWARD and any(abs(error(r,z))>=abs(e) for z in ends): continue
            if r == '0' and any(clearance(z)<8 for z in ends): continue
            if r == '1' and any(estimate(z)>12 for z in ends): continue
            margins = [swept(r, poses, z, 1.) for z in ends]
            if not all(math.isfinite(m) and m>=.5 for m in margins): continue
            return dict(action=action.value, predicted_pose=ends[0], amplified_pose=ends[1], margin_cm=min(margins), physical_motion_authorized=False, navigation_authorized=False)
        raise RuntimeError('BLOCKED_NO_ADMISSIBLE_CANDIDATE:'+r)
    return decide, reached, clearance, distance, estimate

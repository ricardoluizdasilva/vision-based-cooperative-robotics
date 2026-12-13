"""EXP65B: offline sensitivity only. No camera, network or motor access."""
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

def main():
    p = argparse.ArgumentParser()
    p.add_argument('--root', type=Path, default=Path.cwd())
    p.add_argument('--baseline', required=True, type=Path)
    p.add_argument('--integrated', required=True, type=Path)
    p.add_argument('--output', type=Path, required=True)
    args = p.parse_args()
    baseline = verified(args.baseline, BASE_SHA)
    integrated = verified(args.integrated, R2_SHA)
    root = args.root / 'config/robots'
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
    def run(assumed, mode):
        poses=copy.deepcopy(baseline['initial_poses']); counts=dict.fromkeys(RIDS,0); states=dict.fromkeys(RIDS,'NAVIGATING'); actions=[]
        for cycle in range(1,41):
            for r in RIDS:
                if states[r]!='NAVIGATING': continue
                if reached(r,poses[r]): states[r]='ESTIMATED_GOAL_REGION'; continue
                if counts[r]>=40: states[r]='BUDGET_EXHAUSTED'; continue
                old=poses[r]; e=error(r,old)
                candidates=[Action.FORWARD]
                if abs(e)> (9 if r=='0' else 5):
                    candidates=[Action.TURN_LEFT if e>0 else Action.TURN_RIGHT,Action.FORWARD]
                accepted=False
                for action in candidates:
                    ends=[predict(r,old,action,scale) for scale in (1,SCALES[r])]
                    if action==Action.FORWARD and any(distance(r,old)-distance(r,z)<.2 for z in ends): continue
                    if action!=Action.FORWARD and any(abs(error(r,z))>=abs(e) for z in ends): continue
                    if r=='0' and any(clearance(z)<8 for z in ends): continue
                    if r=='1' and any(estimate(z)>12 for z in ends): continue
                    margins=[swept(r,poses,z,assumed) for z in ends]
                    if min(margins)<.5: continue
                    poses[r]=ends[mode]; counts[r]+=1; accepted=True
                    other='1' if r=='0' else '0'
                    actions.append(dict(cycle=cycle,robot=r,action=action.value,margin_cm=min(margins),poses=copy.deepcopy(poses),other_state=states[other]))
                    if reached(r,poses[r]): states[r]='ESTIMATED_GOAL_REGION'
                    break
                if not accepted: states[r]='BLOCKED_NO_ADMISSIBLE_CANDIDATE'
            if all(v!='NAVIGATING' for v in states.values()): break
        for r in RIDS:
            if states[r]=='NAVIGATING': states[r]='BUDGET_EXHAUSTED'
        return dict(counts=counts,states=states,final_poses=poses,thymio_clearance_cm=clearance(poses['0']),keyestudio_distance_cm=distance('1',poses['1']),keyestudio_dimensional_estimate_percent=estimate(poses['1']),turns=sum(a['action']!='FORWARD' for a in actions),minimum_margin_cm=min((a['margin_cm'] for a in actions),default=None),actions=actions)
    cases={}
    for assumed in (None,5.,3.,1.,.5):
        for mode in (0,1):
            name=f'{"S0" if assumed is None else "HYPOTHETICAL_U"+str(assumed)}_{"nominal" if mode==0 else "amplified"}'
            case=run(assumed,mode); cases[name]=case
            print(name,json.dumps({k:v for k,v in case.items() if k!='actions'}))
    report=dict(experiment='EXP65B_OFFLINE_SENSITIVITY',cases=cases,assumed_target_error_cm=.5,physical_commands_sent=0,navigation_authorized=False,positional_accuracy_certified=False,rotation_sweep_certified=False,dimensional_prediction_certified=False,mission_goal_verified=False)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    with args.output.open('x') as f: json.dump(report,f,indent=2,allow_nan=False)
    print('REPORT:',args.output)
    print('SHA256:',hashlib.sha256(args.output.read_bytes()).hexdigest())
    print('PHYSICAL COMMANDS SENT: 0; NAVIGATION AUTHORIZED: FALSE')
if __name__=='__main__': main()

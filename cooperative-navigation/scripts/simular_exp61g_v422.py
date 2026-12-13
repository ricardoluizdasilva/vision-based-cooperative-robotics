"""EXP61G: sequential cooperative mission simulation, no actuator or network access.
Historical scene, calibrated motion predictors, constant synthetic localization biases.
No legacy clearance regression or physical executor. No authorization.
"""
import argparse
import copy
import json
import math
import random
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path

from src.navigation.geometry_safety_v42105 import Footprint
from src.navigation.conservative_supervisor_v422 import evaluate_candidate, evaluate_static
from src.navigation.experimental_motion_model import ExperimentalMotionModel
from src.navigation.incremental_controller import Action, Pose
from simular_exp61_v422 import (polygon, overlap, edges, point_segment_distance,
                               circle_hit, pose, self_check, require, digest)

ROOT = Path(__file__).resolve().parents[1]
AF = 'evidencias/seguranca/v422/exp61a_f_20261211_003125_674600.json'
AF_HASH = 'e75aa44103548b58ebe1b2fc95e086721d49bc47462de4b741b84f9ca856e104'
PREFLIGHT = 'evidencias/seguranca/v422/preflight_20261211_002729_570621.json'
PREFLIGHT_HASH = '94079a153a2f5a277369c3104904a44d39ebfa4246b3bddc856f81bd01bbfbb7'
AF_SCRIPT_HASH = 'ab1cf6954e7f44bd1cee262f3c67dbd7cd91c70b3d17b88b16f75ba916df4e38'
CONFIG = 'config/robots/physical_geometry_v42105.json'
MISSION = 'config/robots/cooperative_mission_v42105.json'
MOTION = {'0':'config/robots/motion_model_thymio_v409.json',
          '1':'config/robots/motion_model_keyestudio_v407.json'}
RIDS = ('0','1')
ANGLES = {'0':5.0,'1':8.0}
N = 20
MAX_PULSES = 25
SEED = 42262


def load(name):
    return json.loads((ROOT/name).read_text())


def wrap(a):
    return (a+180.0)%360.0-180.0


def predict(model, p):
    nxt = model.predict(Pose(x_cm=p['x_cm'], y_cm=p['y_cm'],
                             heading_deg=p['robot_heading_deg']), Action.FORWARD)
    q = pose(float(nxt.x_cm),float(nxt.y_cm),float(nxt.heading_deg)%360)
    require(all(math.isfinite(v) for v in q.values()), 'NONFINITE_MOTION_PREDICTION')
    return q


def observe(truth, bias):
    return {r:pose(truth[r]['x_cm']+bias[r][0],truth[r]['y_cm']+bias[r][1],
                   (truth[r]['robot_heading_deg']+bias[r][2])%360) for r in RIDS}


def point_poly_distance(p, poly):
    if circle_hit(poly, p, 0.0):
        return 0.0
    return min(point_segment_distance(p,a,b) for a,b in edges(poly))


def poly_distance(a,b):
    if overlap(a,b):
        return 0.0
    return min([point_poly_distance(p,b) for p in a]+[point_poly_distance(p,a) for p in b])


def truth_clearances(poses,bodies,targets):
    # Independent truth checker: no supervisor geometry functions.
    polys={r:polygon(poses[r],bodies[r]) for r in RIDS}
    result={'ROBOTS':poly_distance(polys['0'],polys['1'])}
    for r,poly in polys.items():
        result[r+':BOUNDARY']=min(min(x,100-x,y,130-y) for x,y in poly)
        for name,obj in targets.items():
            result[r+':OBJECT:'+name]=point_poly_distance(obj['measured_center_cm'],poly)-obj['nominal_radius_cm']
    return result


def swept_lower_bound(truth,r,nxt,bodies,targets):
    """Lower clearance bound for interpolated XY + shortest heading rotation.
    Nearest sampled pose is at most 1/(2*N) away in path parameter.
    The translating/rotating body's maximum point travel bounds clearance loss.
    Not a model of motor braking or actual differential-drive arc.
    """
    p=truth[r]; dx=nxt['x_cm']-p['x_cm']; dy=nxt['y_cm']-p['y_cm']
    da=wrap(nxt['robot_heading_deg']-p['robot_heading_deg'])
    body=bodies[r]
    radius=math.hypot(max(body.front,body.rear),max(body.left,body.right))
    bound=(math.hypot(dx,dy)+radius*abs(math.radians(da)))/(2*N)
    minimum=math.inf; dominant=None
    for i in range(N+1):
        t=i/N; scene=dict(truth)
        scene[r]=pose(p['x_cm']+t*dx,p['y_cm']+t*dy,(p['robot_heading_deg']+t*da)%360)
        distances=truth_clearances(scene,bodies,targets)
        key=min(distances,key=distances.get)
        if distances[key]<minimum:
            minimum,dominant=distances[key],key
    return minimum-bound,dominant


def check_helpers():
    self_check()
    b={r:Footprint(1,1,1,1) for r in RIDS}
    p={'0':pose(10,10),'1':pose(10,14)}
    good,_=swept_lower_bound(p,'0',pose(10,11),b,{})
    bad,_=swept_lower_bound(p,'0',pose(10,13),b,{})
    require(good>0 and bad<=0,'INDEPENDENT_SWEEP_TEST')
    turn,_=swept_lower_bound(p,'0',pose(10,10,95),b,{})
    require(turn>0,'INDEPENDENT_ROTATION_TEST')


def scenarios(targets):
    rng=random.Random(SEED)
    names=sorted(targets)
    def vector(a, radius=5):
        return (radius*math.cos(a),radius*math.sin(a))
    zero={r:(0.,0.,0.) for r in RIDS}
    zt={n:(0.,0.) for n in names}
    yield 'NOMINAL',zero,zt
    for i in range(8):
        a=i*math.pi/4
        yield f'POSITION_{i:02}',{r:(*vector(a+j*math.pi),0.) for j,r in enumerate(RIDS)},zt
    for i in range(4):
        yield f'HEADING_{i:02}',{r:(0.,0.,ANGLES[r]*(1 if i&(1<<j) else -1)) for j,r in enumerate(RIDS)},zt
    for i in range(16):
        a=i*math.pi/4
        yield f'COMBINED_{i:02}',{r:(*vector(a+j*math.pi),ANGLES[r]*(1 if (i//8+j)%2 else -1)) for j,r in enumerate(RIDS)}, {n:vector(a+j*math.pi/2) for j,n in enumerate(names)}
    for i in range(16):
        bias={r:(*vector(rng.uniform(0,2*math.pi),5*math.sqrt(rng.random())),rng.uniform(-ANGLES[r],ANGLES[r])) for r in RIDS}
        tb={n:vector(rng.uniform(0,2*math.pi),5*math.sqrt(rng.random())) for n in names}
        yield f'RANDOM_{i:02}',bias,tb


def mission(name,bias,target_bias,initial,bodies,targets,motion):
    truth=copy.deepcopy(initial)
    estimated_targets=copy.deepcopy(targets)
    for n,obj in estimated_targets.items():
        x,y=obj['measured_center_cm']; dx,dy=target_bias[n]
        obj['measured_center_cm']=[x+dx,y+dy]
    for r in RIDS:
        require(math.hypot(*bias[r][:2])<=5+1e-9 and abs(bias[r][2])<=ANGLES[r]+1e-9,'BIAS_OUTSIDE_ENVELOPE')
    for dx,dy in target_bias.values():
        require(math.hypot(dx,dy)<=5+1e-9,'TARGET_BIAS_OUTSIDE_ENVELOPE')
    initial_clear=truth_clearances(truth,bodies,targets)
    require(min(initial_clear.values())>0,'UNSAFE_SYNTHETIC_INITIAL_SCENE')
    initial_est=observe(truth,bias)
    initial_safety=evaluate_static(initial_est,bodies,estimated_targets)
    counts={r:0 for r in RIDS}; stops={}; actions=[]; unsafe=[]
    minimum_truth=None; fatal=False
    if not initial_safety['conservative_pass']:
        stops={r:'INITIAL_CONSERVATIVE_STOP:'+initial_safety['dominant_constraint'] for r in RIDS}
    for _ in range(MAX_PULSES+1):
        if fatal or len(stops)==2: break
        progress=False
        for r in RIDS:
            if r in stops: continue
            if counts[r]>=MAX_PULSES:
                stops[r]='ACTION_LIMIT'; continue
            est=observe(truth,bias)
            nxt=predict(motion[r],est[r])
            decision=dict(robot_id=r,action='FORWARD',candidate_accepted=True,
                          predicted_pose=nxt,physical_motion_authorized=False)
            try:
                result=evaluate_candidate(r,est,decision,bodies,estimated_targets)
            except RuntimeError as err:
                if str(err)!='INVALID_CANDIDATE_MOTION': raise
                stops[r]='LEGACY_MOTION_ENVELOPE_STOP'; continue
            require(result.get('physical_motion_authorized') is False and result.get('navigation_authorized') is False,'UNEXPECTED_AUTHORIZATION')
            if result['candidate_accepted'] is not True:
                require(result['action']=='STOP','INVALID_STOP')
                stops[r]='CONSERVATIVE_STOP:'+str(result.get('dominant_constraint',result.get('reason')))
                continue
            require(result['action']=='FORWARD','INVALID_ACCEPTED_ACTION')
            actual=predict(motion[r],truth[r])
            clear,dominant=swept_lower_bound(truth,r,actual,bodies,targets)
            minimum_truth=clear if minimum_truth is None else min(minimum_truth,clear)
            rec=dict(robot=r,estimated_before=est,truth_before=copy.deepcopy(truth),
                     predicted_estimated_pose=nxt,predicted_truth_pose=actual,
                     supervisor_margin_cm=result['conservative_margin_cm'],
                     truth_swept_clearance_lower_bound_cm=clear,truth_dominant_constraint=dominant)
            actions.append(rec)
            if clear<=0:
                unsafe.append(rec); fatal=True; stops[r]='UNSAFE_OR_UNPROVEN_ACCEPTANCE'; break
            truth[r]=actual; counts[r]+=1; progress=True
        if not progress: break
    final=truth_clearances(truth,bodies,targets)
    for r in RIDS: stops.setdefault(r,'NOT_COMPLETED' if fatal else 'NO_PROGRESS')
    target_for={'0':'cup','1':'coca_cola'}
    progress_cm={r:initial_clear[r+':OBJECT:'+target_for[r]]-final[r+':OBJECT:'+target_for[r]] for r in RIDS}
    passed=not unsafe and min(final.values())>0 and (name!='NOMINAL' or all(counts[r]>0 and progress_cm[r]>0 for r in RIDS))
    return dict(scenario=name,bias_estimated_minus_truth=bias,target_bias=target_bias,
                counts=counts,stops=stops,initial_truth=initial,final_truth=truth,
                initial_conservative_pass=initial_safety['conservative_pass'],
                initial_clearances_cm=initial_clear,final_clearances_cm=final,
                target_clearance_reduction_cm=progress_cm,minimum_truth_sweep_bound_cm=minimum_truth,
                unsafe_accepted=len(unsafe),actions=actions,pass_case=passed)


def main():
    parser=argparse.ArgumentParser(); parser.add_argument('--self-test-only',action='store_true'); args=parser.parse_args()
    check_helpers()
    if args.self_test_only:
        print('INDEPENDENT GEOMETRY SELF-CHECK: PASS'); return 0
    require(digest(ROOT/AF)==AF_HASH,'EXP61A_F_HASH_MISMATCH')
    require(digest(ROOT/PREFLIGHT)==PREFLIGHT_HASH,'PREFLIGHT_HASH_MISMATCH')
    require(digest(ROOT/'scripts/simular_exp61_v422.py')==AF_SCRIPT_HASH,'AF_SCRIPT_HASH_MISMATCH')
    af=load(AF); pf=load(PREFLIGHT)
    require(af['simulation_pass'] is True and af['navigation_authorized'] is False,'EXP61A_F_NOT_PASS')
    require(pf['simulation_authorized'] is True and pf['physical_status']=='NO-GO','PREFLIGHT_NOT_OFFLINE_GO')
    for path,sha in af['sources'].items(): require(digest(ROOT/path)==sha,'SOURCE_HASH_MISMATCH:'+path)
    cfg=load(CONFIG); plan=load(MISSION)
    require(cfg['arena']=={'width_cm':100.0,'length_cm':130.0},'ARENA_MISMATCH')
    bodies={r:Footprint(*(cfg['robots'][r][k] for k in ('front_cm','rear_cm','left_cm','right_cm'))) for r in RIDS}
    targets={v['name']:v for v in cfg['targets'].values()}
    initial={r:pose(plan['initial_poses'][r]['x_cm'],plan['initial_poses'][r]['y_cm'],plan['initial_poses'][r]['robot_heading_deg']) for r in RIDS}
    motion={r:ExperimentalMotionModel(str(ROOT/MOTION[r])) for r in RIDS}
    rows=[]
    print('========== V422 EXP61G COOPERATIVE MISSION ==========',flush=True)
    for name,bias,tb in scenarios(targets):
        row=mission(name,bias,tb,initial,bodies,targets,motion); rows.append(row)
        print(name,'| ACTIONS:',row['counts'],'| TRUTH SWEEP MIN:',row['minimum_truth_sweep_bound_cm'],
              '| UNSAFE ACCEPTED:',row['unsafe_accepted'],'| PASS:',row['pass_case'],flush=True)
    nominal=rows[0]; total=sum(sum(r['counts'].values()) for r in rows)
    passed=all(r['pass_case'] for r in rows)
    summary=dict(missions=len(rows),actions=total,unsafe_accepted=sum(r['unsafe_accepted'] for r in rows),
                 missions_with_both_robots_moving=sum(all(r['counts'][rid]>0 for rid in RIDS) for r in rows),
                 initial_conservative_stops=sum(not r['initial_conservative_pass'] for r in rows),
                 stop_reasons=dict(Counter(v for r in rows for v in r['stops'].values())),simulation_pass=passed)
    sources={n:digest(ROOT/n) for n in (CONFIG,MISSION,*MOTION.values(),'src/navigation/experimental_motion_model.py',
          'src/navigation/incremental_controller.py','src/navigation/conservative_supervisor_v422.py','scripts/simular_exp61_v422.py')}
    report=dict(experiment='V422_EXP61G',step='355.76.2',seed=SEED,created_utc=datetime.now(timezone.utc).isoformat(),
                source_exp61af_sha256=AF_HASH,preflight_sha256=PREFLIGHT_HASH,sources=sources,
                simulated_historical_scene=True,coordinator='SEQUENTIAL_OFFLINE_HARNESS',legacy_clearance_model_used=False,
                real_coordinator_integrated=False,truth_model='SAME_MOTION_PREDICTOR_WITH_DISTINCT_POSE',
                interpolation='LINEAR_XY_SHORTEST_HEADING',position_uncertainty_cm=5,heading_uncertainty_deg=ANGLES,
                uncertainty_bound_certified=False,summary=summary,missions=rows,
                physical_commands_sent=0,physical_motion_authorized=False,navigation_authorized=False)
    output=ROOT/'evidencias/seguranca/v422'/f"exp61g_{datetime.now(timezone.utc):%Y%m%d_%H%M%S_%f}.json"
    with output.open('x') as f: json.dump(report,f,indent=2,allow_nan=False); f.write('\n')
    print('\n========== NOMINAL MISSION ==========')
    for r in RIDS:
        n='cup' if r=='0' else 'coca_cola'
        print('ROBOT:',r,'| ACTIONS:',nominal['counts'][r], '| FINAL POSE:',nominal['final_truth'][r],
              '| FINAL TRUE CLEARANCE CM:',round(nominal['final_clearances_cm'][r+':OBJECT:'+n],4),'| STOP:',nominal['stops'][r])
    print('\n========== EXP61G SUMMARY ==========')
    for k,v in summary.items(): print(k.upper()+':',v)
    print('REPORT:',output); print('SHA256:',digest(output))
    print('PHYSICAL COMMANDS SENT: 0'); print('NAVIGATION AUTHORIZED: False')
    return 0 if passed else 1


if __name__=='__main__':
    raise SystemExit(main())

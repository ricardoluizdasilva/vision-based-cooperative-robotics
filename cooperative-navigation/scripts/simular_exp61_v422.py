"""EXP61A-F: offline synthetic one-step safety experiments. No actuator access."""
import argparse
import copy
import hashlib
import json
import math
import random
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path

from src.navigation.geometry_safety_v42105 import Footprint
from src.navigation.conservative_supervisor_v422 import evaluate_candidate

ROOT = Path(__file__).resolve().parents[1]
PREFLIGHT = 'evidencias/seguranca/v422/preflight_20261211_002729_570621.json'
PREFLIGHT_HASH = '94079a153a2f5a277369c3104904a44d39ebfa4246b3bddc856f81bd01bbfbb7'
SUPERVISOR_HASH = '91974e04ceefa58ea86c4c64d3b2786a2d4aadc3cc720904786830f489a0b7e6'
CONFIG = 'config/robots/physical_geometry_v42105.json'
SEED = 42261
STEP = 2.0
EPS = 1e-9
RIDS = ('0', '1')
ANGLES = {'0': 5.0, '1': 8.0}


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def pose(x, y, h=90.0):
    return dict(x_cm=x, y_cm=y, robot_heading_deg=h)


def advance(p):
    h = math.radians(p['robot_heading_deg'])
    return pose(p['x_cm'] + STEP * math.cos(h),
                p['y_cm'] + STEP * math.sin(h), p['robot_heading_deg'])


def cross(a, b, c):
    return (b[0]-a[0])*(c[1]-a[1]) - (b[1]-a[1])*(c[0]-a[0])


def hull(points):
    pts = sorted(set(points))
    lower, upper = [], []
    for seq, out in ((pts, lower), (reversed(pts), upper)):
        for p in seq:
            while len(out) >= 2 and cross(out[-2], out[-1], p) <= EPS:
                out.pop()
            out.append(p)
    return lower[:-1] + upper[:-1]


def polygon(p, body):
    # Independent truth checker: no supervisor geometry functions used.
    a = math.radians(p['robot_heading_deg'])
    c, s = math.cos(a), math.sin(a)
    return [(p['x_cm'] + f*c - l*s, p['y_cm'] + f*s + l*c)
            for f, l in ((body.front, body.left), (-body.rear, body.left),
                         (-body.rear, -body.right), (body.front, -body.right))]


def edges(poly):
    return zip(poly, poly[1:] + poly[:1])


def overlap(a, b):
    # Separating axis theorem. Touching is treated as collision.
    for poly in (a, b):
        for u, v in edges(poly):
            axis = (v[1]-u[1], u[0]-v[0])
            pa = [x*axis[0]+y*axis[1] for x, y in a]
            pb = [x*axis[0]+y*axis[1] for x, y in b]
            if max(pa) < min(pb)-EPS or max(pb) < min(pa)-EPS:
                return False
    return True


def point_segment_distance(p, a, b):
    dx, dy = b[0]-a[0], b[1]-a[1]
    t = ((p[0]-a[0])*dx+(p[1]-a[1])*dy)/(dx*dx+dy*dy)
    t = max(0., min(1., t))
    return math.hypot(p[0]-a[0]-t*dx, p[1]-a[1]-t*dy)


def circle_hit(poly, point, radius):
    signs = [cross(a, b, point) for a, b in edges(poly)]
    inside = all(x >= -EPS for x in signs) or all(x <= EPS for x in signs)
    return inside or min(point_segment_distance(point, a, b)
                         for a, b in edges(poly)) <= radius+EPS


def truth_violations(poses, bodies, targets, moving=None):
    # For pure translation with fixed orientation, the convex hull of start
    # and end rectangles is the exact swept footprint, not sampled endpoints.
    polys = {rid: hull(polygon(poses[rid], bodies[rid])) for rid in RIDS}
    if moving is not None:
        polys[moving] = hull(polys[moving] + polygon(advance(poses[moving]), bodies[moving]))
    failures = []
    for rid, poly in polys.items():
        if any(x <= EPS or x >= 100-EPS or y <= EPS or y >= 130-EPS for x, y in poly):
            failures.append(rid+':BOUNDARY')
        for name, target in targets.items():
            if circle_hit(poly, target['measured_center_cm'], target['nominal_radius_cm']):
                failures.append(rid+':OBJECT:'+name)
    if overlap(polys['0'], polys['1']):
        failures.append('ROBOT_COLLISION')
    return failures


def self_check():
    a = [(0,0),(2,0),(2,2),(0,2)]
    require(overlap(a, [(2,0),(4,0),(4,2),(2,2)]), 'SAT_TOUCH_TEST')
    require(not overlap(a, [(3,0),(5,0),(5,2),(3,2)]), 'SAT_SEPARATION_TEST')
    require(circle_hit(a, (1,1), .1), 'CIRCLE_INSIDE_TEST')
    require(circle_hit(a, (3,1), 1.), 'CIRCLE_TOUCH_TEST')
    require(not circle_hit(a, (4,1), 1.), 'CIRCLE_SEPARATION_TEST')
    require(len(hull(a + [(1,0),(3,0),(3,2),(1,2)])) == 4, 'HULL_TEST')
    b = {'0': Footprint(1,1,1,1), '1': Footprint(1,1,1,1)}
    p = {'0': pose(10,10), '1': pose(10,13)}
    require(not truth_violations(p,b,{}), 'STATIC_TRUTH_TEST')
    require('ROBOT_COLLISION' in truth_violations(p,b,{},'0'), 'SWEEP_TRUTH_TEST')


def vector(radius, angle):
    return radius*math.cos(angle), radius*math.sin(angle)


def perturb(estimated, targets, rng, pos, ang, index):
    truth, actual_targets = copy.deepcopy(estimated), copy.deepcopy(targets)
    for j, rid in enumerate(RIDS):
        # Half the cases lie on the disk boundary, half inside it.
        theta = (index*math.pi/4+j*math.pi) if index < 8 else rng.uniform(0,2*math.pi)
        radius = 5.0 if index % 2 == 0 else 5.0*math.sqrt(rng.random())
        dx, dy = vector(radius,theta) if pos else (0.,0.)
        error = (ANGLES[rid] * (-1 if (index+j)%2 else 1)
                 if index < 8 else rng.uniform(-ANGLES[rid],ANGLES[rid])) if ang else 0.
        truth[rid] = pose(estimated[rid]['x_cm']+dx, estimated[rid]['y_cm']+dy,
                          (estimated[rid]['robot_heading_deg']+error)%360)
    if pos:
        for name, target in actual_targets.items():
            dx, dy = vector(5.0 if index%2==0 else 5.0*math.sqrt(rng.random()),rng.uniform(0,2*math.pi))
            x,y = target['measured_center_cm']
            target['measured_center_cm'] = [x+dx,y+dy]
    return truth, actual_targets


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--self-test-only', action='store_true')
    args = parser.parse_args()
    self_check()
    if args.self_test_only:
        print('INDEPENDENT GEOMETRY SELF-CHECK: PASS')
        return 0
    require(digest(ROOT/PREFLIGHT)==PREFLIGHT_HASH,'PREFLIGHT_HASH_MISMATCH')
    preflight = json.loads((ROOT/PREFLIGHT).read_text())
    require(preflight['simulation_authorized'] is True and preflight['physical_status']=='NO-GO'
            and preflight['navigation_authorized'] is False,'PREFLIGHT_NOT_OFFLINE_GO')
    require(digest(ROOT/'src/navigation/conservative_supervisor_v422.py')==SUPERVISOR_HASH,'SUPERVISOR_HASH_MISMATCH')
    cfg = json.loads((ROOT/CONFIG).read_text())
    require(cfg['arena']['width_cm']==100 and cfg['arena']['length_cm']==130,'ARENA_MISMATCH')
    bodies = {rid: Footprint(*(cfg['robots'][rid][k] for k in ('front_cm','rear_cm','left_cm','right_cm'))) for rid in RIDS}
    targets = {v['name']:v for v in cfg['targets'].values()}
    rng = random.Random(SEED)
    results = []

    def run(group, scenario, estimated, rid, objects, truth, true_objects, expected=None):
        initial = truth_violations(truth,bodies,true_objects)
        violations = truth_violations(truth,bodies,true_objects,rid)
        decision = dict(robot_id=rid, action='FORWARD', candidate_accepted=True,
                        predicted_pose=advance(estimated[rid]), physical_motion_authorized=False)
        result = evaluate_candidate(rid,estimated,decision,bodies,objects)
        require(result.get('physical_motion_authorized') is False and result.get('navigation_authorized') is False,'UNEXPECTED_AUTHORIZATION')
        accepted = result['candidate_accepted'] is True
        require((accepted and result['action']=='FORWARD') or (not accepted and result['action']=='STOP'),'INVALID_DECISION')
        passed = not (accepted and (initial or violations)) and (expected is None or accepted==expected)
        results.append(dict(experiment=group,scenario=scenario,robot=rid,estimated_poses=estimated,truth_poses=truth,
                            estimated_targets=objects,true_targets=true_objects,accepted=accepted,
                            expected_acceptance=expected,initial_truth_violations=initial,
                            proposed_truth_sweep_violations=violations,reason=result.get('reason'),
                            margin_cm=result.get('conservative_margin_cm'),dominant_constraint=result.get('dominant_constraint'),pass_case=passed))

    scenes = {
        'nominal': {'0':pose(22,30),'1':pose(70,30)},
        'mid_corridor': {'0':pose(24,43),'1':pose(70,43)},
        'near_approach': {'0':pose(25,53),'1':pose(70,53)},
        'near_stop': {'0':pose(26,59),'1':pose(70,59)},
    }
    for rid in RIDS:
        p=scenes['nominal']
        run('EXP61A','nominal',p,rid,targets,p,targets,True)
    for group,pos,ang in (('EXP61B',True,False),('EXP61C',False,True),('EXP61D',True,True)):
        for label,p in scenes.items():
            for rid in RIDS:
                for i in range(32):
                    truth,objects=perturb(p,targets,rng,pos,ang,i)
                    run(group,label,p,rid,targets,truth,objects)
    # Targeted blocked cases: initially physically clear, but insufficient margin.
    for label,p,rid in (
        ('left_wall',{'0':pose(10,30),'1':pose(70,30)},'0'),
        ('right_wall',{'0':pose(25,30),'1':pose(90,30)},'1'),
        ('far_wall',{'0':pose(25,30),'1':pose(70,118)},'1'),
        ('front_wall',{'0':pose(25,10),'1':pose(70,30)},'0')):
        run('EXP61E',label,p,rid,{},p,{},False)
    for label,p,rid,objects in (
        ('robot_separation',{'0':pose(45,40),'1':pose(70,40)},'0',{}),
        ('robot_ahead',{'0':pose(50,40),'1':pose(50,59)},'0',{}),
        ('cup_approach',{'0':pose(29,71),'1':pose(70,30)},'0',targets),
        ('can_approach',{'0':pose(22,30),'1':pose(74,69)},'1',targets)):
        run('EXP61F',label,p,rid,objects,p,objects,False)
    summaries={}
    for group in ('EXP61A','EXP61B','EXP61C','EXP61D','EXP61E','EXP61F'):
        rows=[r for r in results if r['experiment']==group]
        summary=dict(cases=len(rows),accepted=sum(r['accepted'] for r in rows),
                     blocked=sum(not r['accepted'] for r in rows),
                     unsafe_initial=sum(bool(r['initial_truth_violations']) for r in rows),
                     unsafe_proposed=sum(bool(r['proposed_truth_sweep_violations']) for r in rows),
                     unsafe_accepted=sum(r['accepted'] and bool(r['initial_truth_violations'] or r['proposed_truth_sweep_violations']) for r in rows),
                     failed=sum(not r['pass_case'] for r in rows),
                     stop_constraints=dict(Counter(r['dominant_constraint'] for r in rows if not r['accepted'])))
        summary['pass']=summary['failed']==0 and (group not in ('EXP61B','EXP61C','EXP61D') or (summary['accepted']>0 and summary['blocked']>0))
        if group in ('EXP61E','EXP61F'):
            summary['pass'] = summary['pass'] and summary['unsafe_proposed'] > 0 and summary['unsafe_initial'] == 0
        summaries[group]=summary
        print(group, '| CASES:',summary['cases'],'| ACCEPTED:',summary['accepted'],'| STOP:',summary['blocked'],
              '| UNSAFE INITIAL:',summary['unsafe_initial'],'| UNSAFE PROPOSED:',summary['unsafe_proposed'],
              '| UNSAFE ACCEPTED:',summary['unsafe_accepted'],'| PASS:',summary['pass'])
    passed=all(s['pass'] for s in summaries.values())
    report=dict(experiment='V422_EXP61A_F',step='355.76.1',created_utc=datetime.now(timezone.utc).isoformat(),
                seed=SEED,step_cm=STEP,position_uncertainty_cm=5,heading_uncertainty_deg=ANGLES,
                synthetic_scene=True,target_position_perturbation_cm=5,model='FIXED_HEADING_TRANSLATION_ONLY',
                preflight_sha256=digest(ROOT/PREFLIGHT),sources={name:digest(ROOT/name) for name in (CONFIG,'src/navigation/conservative_supervisor_v422.py','src/navigation/conservative_supervisor_v42105.py','src/navigation/geometry_safety_v42105.py')},
                summaries=summaries,cases=results,simulation_pass=passed,uncertainty_bound_certified=False,
                physical_commands_sent=0,physical_motion_authorized=False,navigation_authorized=False)
    folder=ROOT/'evidencias/seguranca/v422'
    stamp=datetime.now(timezone.utc).strftime('%Y%m%d_%H%M%S_%f')
    output=folder/f'exp61a_f_{stamp}.json'
    with output.open('x') as f:
        json.dump(report,f,indent=2,allow_nan=False); f.write('\n')
    print('TOTAL CASES:',len(results))
    print('SIMULATION PASS:',passed)
    print('REPORT:',output)
    print('SHA256:',digest(output))
    print('PHYSICAL COMMANDS SENT: 0')
    print('NAVIGATION AUTHORIZED: False')
    return 0 if passed else 1


if __name__=='__main__':
    raise SystemExit(main())

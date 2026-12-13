"""EXP61G margin sensitivity; offline only, never authorizes navigation."""
import copy
import json
import math
import random
from contextlib import contextmanager
from datetime import datetime, timezone
from pathlib import Path
from statistics import mean

import simular_exp61g_v422 as g
import src.navigation.conservative_supervisor_v42105 as legacy
import src.navigation.conservative_supervisor_v422 as supervisor

ROOT = Path(__file__).resolve().parents[1]
EVIDENCE = ROOT / 'evidencias/seguranca/v422'
LAYOUT = EVIDENCE / 'exp61g_layout_20261211_003841_611441.json'
LAYOUT_HASH = '6e787222f290bed29a88aa9030703b41ee16c5bd80d226898a2131f79769fbe8'
SOURCE = EVIDENCE / 'exp61g_20261211_003555_902619.json'
SOURCE_HASH = '3d29860475ff09c6f7cea22fc372f8773cd3253f05de86eb8f81b0b97637afe0'
SCRIPT_HASH = 'bd52e952ff19990e11ef22dfba2c08e74862c99353b4df94ba7c2ccf80048be0'
MARGINS = (3.0, 2.0, 1.0, 0.0)
RIDS = g.RIDS
ANGLES = g.ANGLES
MAX_PULSES = g.MAX_PULSES
require = g.require
observe = g.observe
predict = g.predict
truth_clearances = g.truth_clearances
swept_lower_bound = g.swept_lower_bound
evaluate_static = supervisor.evaluate_static
evaluate_candidate = supervisor.evaluate_candidate


@contextmanager
def simulation_margin(margin):
    """Change both imported constants in this process only, always restore."""
    require(margin in MARGINS, 'INVALID_SIMULATION_MARGIN')
    old = (legacy.ADDITIONAL_MARGIN_CM, supervisor.ADDITIONAL_MARGIN_CM)
    require(old == (3.0, 3.0), 'UNEXPECTED_BASELINE_MARGIN')
    try:
        legacy.ADDITIONAL_MARGIN_CM = margin
        supervisor.ADDITIONAL_MARGIN_CM = margin
        yield
    finally:
        legacy.ADDITIONAL_MARGIN_CM, supervisor.ADDITIONAL_MARGIN_CM = old


def stress_mission(name,bias,target_bias,initial,bodies,targets,motion, declared_bound):
    """Same EXP61G loop; only synthetic bias input range is extended.
    Supervisor assumptions are unchanged. Unsafe proposals are recorded and not applied.
    """
    require(declared_bound in (7.5, 10.0), "INVALID_STRESS_BOUND")
    truth=copy.deepcopy(initial)
    estimated_targets=copy.deepcopy(targets)
    for n,obj in estimated_targets.items():
        x,y=obj['measured_center_cm']; dx,dy=target_bias[n]
        obj['measured_center_cm']=[x+dx,y+dy]
    for r in RIDS:
        require(math.hypot(*bias[r][:2])<=declared_bound+1e-9 and abs(bias[r][2])<=ANGLES[r]+1e-9,'BIAS_OUTSIDE_ENVELOPE')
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



def random_cases(targets, seed, count, bound, prefix, stress=False):
    rng = random.Random(seed)
    def vector(radius, edge=False):
        angle = rng.uniform(0, 2 * math.pi)
        r = radius if edge else radius * math.sqrt(rng.random())
        return (r * math.cos(angle), r * math.sin(angle))
    for i in range(count):
        bias = {r: (*vector(bound, stress), rng.uniform(-ANGLES[r], ANGLES[r])) for r in RIDS}
        tb = {name: vector(5.0) for name in sorted(targets)}
        yield f'{prefix}_{i:02}', bias, tb


def robot_separation_bound(row, bodies):
    # Conservative lower bound over continuous linear translation, using
    # enclosing discs (independent of heading). Not exact polygon distance.
    radii = sum(b.bounding_radius for b in bodies.values())
    def xy(p): return (p['x_cm'], p['y_cm'])
    initial = row['initial_truth']
    bound = math.dist(xy(initial['0']), xy(initial['1'])) - radii
    for a in row['actions']:
        r = a['robot']; other = '1' if r == '0' else '0'
        before = a['truth_before']
        p = xy(before[other]); x = xy(before[r]); y = xy(a['predicted_truth_pose'])
        if math.dist(x, y) < 1e-12:
            distance = math.dist(p, x)
        else:
            distance = g.point_segment_distance(p, x, y)
        bound = min(bound, distance-radii)
    return bound


def summarize(rows, bodies):
    moving = [r for r in rows if any(r['counts'].values())]
    both = [r for r in rows if all(r['counts'][rid] > 0 for rid in RIDS)]
    # An unsafe acceptance aborts before execution; it still fails the trial.
    sweeps = [r['minimum_truth_sweep_bound_cm'] for r in rows if r['minimum_truth_sweep_bound_cm'] is not None]
    actions = [a for r in rows for a in r['actions']]
    target_for = {'0':'cup','1':'coca_cola'}
    final = {}
    for rid in RIDS:
        vals = [r['final_clearances_cm'][rid+':OBJECT:'+target_for[rid]] for r in both]
        final[rid] = dict(mean=mean(vals), minimum=min(vals), maximum=max(vals)) if vals else None
    nominal = next((r for r in rows if r['scenario']=='NOMINAL'), None)
    return dict(missions=len(rows), both_moving=len(both), any_moving=len(moving),
                initial_stops=sum(not r['initial_conservative_pass'] for r in rows),
                completed_actions=sum(sum(r['counts'].values()) for r in rows),
                unsafe_accepted=sum(r['unsafe_accepted'] for r in rows),
                minimum_truth_sweep_cm=min(sweeps, default=None),
                minimum_robot_disc_separation_bound_cm=min(robot_separation_bound(r,bodies) for r in rows),
                minimum_supervisor_residual_cm=min((a['supervisor_margin_cm'] for a in actions), default=None),
                final_target_clearance_both_moving_cm=final,
                both_targets_in_8_to_11_cm=sum(all(8 <= r['final_clearances_cm'][rid+':OBJECT:'+target_for[rid]] <= 11 for rid in RIDS) for r in both),
                nominal_clearance_cm={rid:nominal['final_clearances_cm'][rid+':OBJECT:'+target_for[rid]] for rid in RIDS} if nominal else None,
                pass_cases=all(r['pass_case'] for r in rows))


def evaluate(initial, bodies, targets, motion, cases, margin, stress_bound=None):
    with simulation_margin(margin):
        if stress_bound is None:
            rows = [g.mission(name,bias,tb,initial,bodies,targets,motion) for name,bias,tb in cases]
        else:
            rows = [stress_mission(name,bias,tb,initial,bodies,targets,motion,stress_bound) for name,bias,tb in cases]
    return {'summary':summarize(rows,bodies), 'details':rows}


def main():
    require(g.digest(LAYOUT)==LAYOUT_HASH, 'LAYOUT_HASH_MISMATCH')
    require(g.digest(SOURCE)==SOURCE_HASH, 'SOURCE_HASH_MISMATCH')
    require(g.digest(Path(g.__file__))==SCRIPT_HASH, 'EXP61G_SCRIPT_HASH_MISMATCH')
    require(g.digest(ROOT/g.AF)==g.AF_HASH, 'EXP61AF_HASH_MISMATCH')
    require(g.digest(ROOT/g.PREFLIGHT)==g.PREFLIGHT_HASH, 'PREFLIGHT_HASH_MISMATCH')
    pf = g.load(g.PREFLIGHT)
    require(pf['simulation_authorized'] is True and pf['physical_status']=='NO-GO','PREFLIGHT_NOT_OFFLINE_GO')
    previous=json.loads(SOURCE.read_text()); layout=json.loads(LAYOUT.read_text())
    require(previous['summary']['simulation_pass'] is True and previous['navigation_authorized'] is False,'SOURCE_NOT_OFFLINE_PASS')
    require(layout['source_sha256']==SOURCE_HASH and layout['navigation_authorized'] is False,'LAYOUT_PROVENANCE')
    for path, digest in previous['sources'].items():
        require(g.digest(ROOT/path)==digest, 'SOURCE_CHANGED:'+path)
    # Record the installed legacy modules and verify they remain unchanged.
    legacy_paths = ('src/navigation/conservative_supervisor_v42105.py',
                    'src/navigation/geometry_safety_v42105.py')
    watched = {**{p:g.digest(ROOT/p) for p in legacy_paths},
               **{str(p):g.digest(ROOT/p) for p in previous['sources']}}
    require(supervisor.POSITION_UNCERTAINTY_CM==5.0 and supervisor.HEADING_UNCERTAINTY_DEG=={'0':5.0,'1':8.0}, 'UNCERTAINTY_CHANGED')
    require(legacy.MINIMUM_RESIDUAL_CM==0.5 and supervisor.MINIMUM_RESIDUAL_CM==0.5,'RESIDUAL_CHANGED')
    g.check_helpers()
    initial=layout['selected_candidate']['initial']
    require(initial=={'0':g.pose(24,26,90),'1':g.pose(72,38,90)},'LAYOUT_MISMATCH')
    config=g.load(g.CONFIG)
    require(config['arena']=={'width_cm':100.0,'length_cm':130.0},'ARENA_MISMATCH')
    bodies={r:g.Footprint(*(config['robots'][r][k] for k in ('front_cm','rear_cm','left_cm','right_cm'))) for r in RIDS}
    targets={v['name']:v for v in config['targets'].values()}
    motion={r:g.ExperimentalMotionModel(str(ROOT/g.MOTION[r])) for r in RIDS}
    groups={'development':list(g.scenarios(targets)),
            'fresh_holdout':list(random_cases(targets,42264,32,5.0,'FRESH')),
            'stress_7_5':list(random_cases(targets,42265,16,7.5,'STRESS75',True)),
            'stress_10':list(random_cases(targets,42266,16,10.0,'STRESS100',True))}
    result={}
    print('========== V422 EXP61G MARGIN SENSITIVITY ==========',flush=True)
    # Select a candidate from development alone; holdout and stress are diagnostic.
    for i,margin in enumerate(MARGINS):
        key=f'S{i}'
        result[key]={'additional_margin_cm':margin, 'development':evaluate(initial,bodies,targets,motion,groups['development'],margin)}
        s=result[key]['development']['summary']
        print(key,'MARGIN:',margin,'DEVELOPMENT:',json.dumps(s),flush=True)
        if i==0:
            original=layout['selected_candidate']['result']
            for k,oldkey in [('both_moving','both_moving'),('initial_stops','initial_stops'),('completed_actions','actions'),('unsafe_accepted','unsafe_accepted')]:
                require(s[k]==original[oldkey], 'S0_REPRODUCTION_MISMATCH:'+k)
            print('S0 DEVELOPMENT REPRODUCTION: PASS',flush=True)
    base=result['S0']['development']['summary']
    eligible=[k for k,v in result.items() if v['development']['summary']['pass_cases'] and v['development']['summary']['unsafe_accepted']==0 and v['development']['summary']['both_moving']>=base['both_moving']]
    selected=max(eligible,key=lambda k:(result[k]['development']['summary']['both_moving'],result[k]['additional_margin_cm']),default=None)
    print('DEVELOPMENT CANDIDATE (OFFLINE ONLY):',selected,flush=True)
    for key,v in result.items():
        margin=v['additional_margin_cm']
        for group,bound in [('fresh_holdout',None),('stress_7_5',7.5),('stress_10',10.0)]:
            v[group]=evaluate(initial,bodies,targets,motion,groups[group],margin,bound)
            print(key,group.upper(),json.dumps(v[group]['summary']),flush=True)
    require((legacy.ADDITIONAL_MARGIN_CM,supervisor.ADDITIONAL_MARGIN_CM)==(3.0,3.0),'MARGINS_NOT_RESTORED')
    require(all(g.digest(ROOT/p)==d for p,d in watched.items()),'MODULE_OR_CONFIG_CHANGED')
    report=dict(experiment='V422_EXP61G_MARGIN_SENSITIVITY',step='355.76.2.7',layout_sha256=LAYOUT_HASH,source_sha256=SOURCE_HASH,
                script_sha256=g.digest(Path(__file__)),sources=watched,initial=initial,simulation_cases=sum(len(v) for v in groups.values())*len(MARGINS),
                results=result,development_candidate=selected,holdout_seed=42264,stress_seeds=[42265,42266],
                stress_position_bias_cm=[7.5,10.0],target_bias_limit_cm=5.0,supervisor_position_assumption_cm=5.0,
                heading_assumptions_deg=ANGLES,all_operational_margins_preserved_on_disk=True,
                stress_results_not_safety_certification=True,physical_commands_sent=0,physical_motion_authorized=False,navigation_authorized=False)
    output=EVIDENCE/f'exp61g_margins_{datetime.now(timezone.utc):%Y%m%d_%H%M%S_%f}.json'
    with output.open('x') as f: json.dump(report,f,indent=2,allow_nan=False); f.write('\n')
    print('TOTAL MISSIONS:',report['simulation_cases'])
    print('REPORT:',output); print('SHA256:',g.digest(output))
    print('ORIGINAL MARGINS RESTORED: True')
    print('PHYSICAL COMMANDS SENT: 0'); print('NAVIGATION AUTHORIZED: False')
    # S0 and all within-envelope trials are judged by the simulated oracle;
    # any unsafe acceptance is evidence, not silently counted as success.
    return int(any(not v[group]['summary']['pass_cases'] for v in result.values() for group in ('development','fresh_holdout')))


if __name__=='__main__':
    raise SystemExit(main())

#!/usr/bin/env python3
"""EXP66V-R3: dual-gate multi-action planning preview ONLY.
No camera, socket, motors or physical dispatch. Retains R2 forward restriction
and R2 rotation envelope. Uses captured scene, never physical authorization.
"""
import argparse
import copy
import hashlib
import json
import math
from collections import Counter
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RIDS = ('0', '1')
ACTIONS = ('FORWARD', 'TURN_LEFT', 'TURN_RIGHT')
HYP = ('RAW_CONTACT_HYPOTHESIS', 'CORRECTED_CENTER_HYPOTHESIS')
ASSIGN = {'0': 'coca_cola', '1': 'cup'}
BASELINES = {
    'run_exp66v_r1_coordinator_v422.py': '7d4b4c2c4988e0ca0dcafac3c2714bc34461b1f30b67abb36926ec4b70d96989',
    'run_exp66v_r2_coordinator_v422.py': 'aeff3cbd2f79634ad66740867715246573d1bae9c87c12c4c2b4fe61bf5a8fbc',
}


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def heading_error(pose, center):
    target = math.degrees(math.atan2(center[1]-pose['y_cm'], center[0]-pose['x_cm']))
    return (target-pose['robot_heading_deg']+180) % 360-180


def goals(sup, poses):
    out = {}
    for r in RIDS:
        g = sup.gaps(r, poses[r])
        require(set(g)==set(HYP) and all(math.isfinite(v) for v in g.values()), 'INVALID_GAPS')
        out[r] = all(15 <= v <= 20 for v in g.values())
    return out


def candidate(r2, model, sup, s0, scales, enum, limits, poses, rid, label, audits=None):
    if goals(sup, poses)[rid]:
        return None, 'STAGING_GOAL'
    if label == 'FORWARD':
        return r2.candidate(model, sup, s0, scales, enum[label], poses, rid)
    require(label in ACTIONS, 'UNKNOWN_ACTION')
    if audits is None:
        audits = r2.rotation_audit(model, sup, s0, scales, poses, enum, limits)
    audit = next(x for x in audits if x['robot_id'] == rid and x['action'] == label)
    if not audit['model_accepted']:
        return None, 'ROTATION_DUAL_GATE_REJECTED'
    ends = [model.endpoint(rid, poses[rid], enum[label], k) for k in (1., scales[rid])]
    # Extra conservative staging guard; a turn may temporarily move away.
    start_gaps = sup.gaps(rid, poses[rid])
    if set(start_gaps) != set(HYP) or min(start_gaps.values()) - audit['assumed_sweep_allowance_cm'] < 15:
        return None, 'ROTATION_STAGE_SWEEP_FLOOR'
    if any(set(sup.gaps(rid,p)) != set(HYP) or min(sup.gaps(rid,p).values()) < 15 for p in ends):
        return None, 'ROTATION_STAGE_ENDPOINT_FLOOR'
    margin = min(audit['original_s0_margin_cm'], audit['staging_margin_cm'])
    return dict(robot_id=rid, action=label, endpoint=ends[0], amplified_endpoint=ends[1],
                margin_cm=margin, rotation_audit=audit), 'ROTATION_ACCEPTED_MODEL_ONLY'


@dataclass
class State:
    poses: dict
    counts: dict
    steps: list
    margin: float = math.inf


def score(sup, node):
    excess = [max(0., max(sup.gaps(r, node.poses[r]).values())-20) for r in RIDS]
    done = goals(sup, node.poses)
    angle = sum(max(abs(heading_error(node.poses[r], scene[ASSIGN[r]]['measured_center_cm']))
                    for scene in sup.scenes.values()) for r in RIDS if not done[r])
    return (sum(excess) + .25*max(excess) + .04*angle, -sum(done.values()),
            -sum(node.counts.values()), -node.margin)


def plan(r2, model, sup, s0, scales, enum, limits, poses, maximum=5, width=8):
    require(1 <= maximum <= 5 and 1 <= width <= 32, 'INVALID_BUDGET')
    start = State(copy.deepcopy(poses), dict.fromkeys(RIDS,0), [])
    frontier = [start]
    best = start
    rejects = Counter()
    examined = 0
    for _ in range(2*maximum):
        children = []
        for n in frontier:
            if all(goals(sup,n.poses).values()):
                best = n; frontier = []; break
            audits = r2.rotation_audit(model, sup, s0, scales, n.poses, enum, limits)
            for r in RIDS:
                if n.counts[r] >= maximum or goals(sup,n.poses)[r]: continue
                for label in ACTIONS:
                    d, reason = candidate(r2,model,sup,s0,scales,enum,limits,n.poses,r,label,audits)
                    examined += 1
                    if d is None:
                        rejects[f'{r}:{label}:{reason}'] += 1
                        continue
                    p = copy.deepcopy(n.poses); p[r].update(d['endpoint'])
                    count = dict(n.counts); count[r] += 1
                    child = State(p,count,n.steps+[d],min(n.margin,d['margin_cm']))
                    children.append(child)
                    if score(sup,child)<score(sup,best): best=child
        if not frontier or not children: break
        children.sort(key=lambda n:score(sup,n))
        # Exact deduplication, including budget. Never quantize safety poses.
        unique = {}
        for n in children:
            key=tuple(n.poses[r][k] for r in RIDS for k in ('x_cm','y_cm','robot_heading_deg'))+tuple(n.counts[r] for r in RIDS)
            if key not in unique: unique[key]=n
        frontier=list(unique.values())[:width]
    return dict(counts=best.counts, steps=best.steps, final_poses=best.poses,
                final_gaps_cm={r:sup.gaps(r,best.poses[r]) for r in RIDS},
                goals_estimated=goals(sup,best.poses), minimum_margin_cm=best.margin if best.steps else None,
                examined=examined, rejections=dict(rejects), physical_commands_sent=0,
                navigation_authorized=False, simulation_only=True)


def self_test():
    from types import SimpleNamespace
    class Sup:
        scenes={h:{'coca_cola':{'measured_center_cm':[0,40]},'cup':{'measured_center_cm':[50,40]}} for h in HYP}
        def gaps(self,r,p): return {h:40-p['y_cm'] for h in HYP}
    class Model:
        def endpoint(self,r,p,a,k):
            return dict(p,y_cm=p['y_cm']+(k if a=='FORWARD' else 0),robot_heading_deg=(p['robot_heading_deg']+({'TURN_LEFT':10,'TURN_RIGHT':-10}.get(a,0)))%360)
    def forward(model,sup,s0,scales,a,poses,r):
        if abs(poses[r]['robot_heading_deg']-90)>2:return None,'HEADING'
        e=model.endpoint(r,poses[r],a,1.)
        return dict(robot_id=r,action=a,endpoint=e,amplified_endpoint=e,margin_cm=3.),'OK'
    def audit(model,sup,s0,scales,poses,enum,limits):
        return [dict(robot_id=r,action=a,model_accepted=(r!='0' or a!='TURN_LEFT'),assumed_sweep_allowance_cm=1.,original_s0_margin_cm=2.,staging_margin_cm=2.) for r in RIDS for a in ACTIONS[1:]]
    fake=SimpleNamespace(candidate=forward,rotation_audit=audit)
    model=Model();sup=Sup();scales=dict.fromkeys(RIDS,1.);enum={a:a for a in ACTIONS};lim={}
    p={'0':dict(x_cm=0.,y_cm=0.,robot_heading_deg=100.),'1':dict(x_cm=50.,y_cm=0.,robot_heading_deg=80.)}
    def c(r,a,pp=p):return candidate(fake,model,sup,None,scales,enum,lim,pp,r,a)
    assert heading_error(p['0'],[0,40])==-10
    assert c('0','TURN_LEFT')[0] is None
    assert c('0','TURN_RIGHT')[0]['action']=='TURN_RIGHT'
    assert c('1','TURN_LEFT')[0]['action']=='TURN_LEFT'
    assert c('0','FORWARD')[0] is None
    q=plan(fake,model,sup,None,scales,enum,lim,p,maximum=3,width=8)
    assert q['counts']=={'0':3,'1':3},q
    assert {s['action'] for s in q['steps']}==set(ACTIONS)
    assert q['physical_commands_sent']==0 and q['navigation_authorized'] is False
    assert p['0']['robot_heading_deg']==100
    z=copy.deepcopy(p);z['0']['y_cm']=24.5
    assert c('0','TURN_RIGHT',z)[0] is None
    z['0']['y_cm']=22
    assert c('0','TURN_RIGHT',z)[1]=='STAGING_GOAL'
    print('EXP66V-R3 PLANNING CONTRACTS: 11/11 PASS (synthetic only)',flush=True)


def main():
    p=argparse.ArgumentParser(description=__doc__);mode=p.add_mutually_exclusive_group(required=True)
    mode.add_argument('--check',action='store_true');mode.add_argument('--preview',action='store_true')
    p.add_argument('--session',type=Path);p.add_argument('--sha256');p.add_argument('--max-pulses',type=int,choices=range(1,6),default=5);p.add_argument('--width',type=int,default=8)
    a=p.parse_args();self_test()
    if a.check:return 0
    require(a.session and a.sha256,'SOURCE_REQUIRED')
    for name,sha in BASELINES.items():require(digest(ROOT/'scripts'/name)==sha,'BASELINE_CHANGED:'+name)
    import run_exp66v_r2_coordinator_v422 as r2
    from src.navigation.incremental_controller import Action
    from rotation_envelope_exp66_r3_v422 import LIMITS
    _,_,scene,_,_,model,sup,s0,scales,_=r2.load_context(a)
    results={}
    for name,offset in [('nominal',0),('heading_plus_6',6),('heading_minus_6',-6)]:
        poses=copy.deepcopy(scene['poses'])
        for r in RIDS:poses[r]['robot_heading_deg']=(poses[r]['robot_heading_deg']+offset)%360
        q=plan(r2,model,sup,s0,scales,Action,LIMITS,poses,a.max_pulses,a.width)
        q['synthetic_heading_offset_deg']=offset
        results[name]=q
        print('SCENARIO:',name,'COUNTS:',q['counts'],'ACTIONS:',[s['robot_id']+':'+s['action'] for s in q['steps']],'MIN_MARGIN:',q['minimum_margin_cm'],'REJECTIONS:',q['rejections'],flush=True)
    f=ROOT/'evidencias/seguranca/v422'/('exp64_exp66v_r3_rotation_plan_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'));f.mkdir(parents=True,exist_ok=False)
    report=dict(experiment='EXP66V_R3_MULTI_ACTION_PREVIEW',result='OFFLINE_PREVIEW_ONLY',source_sha256=a.sha256,script_sha256=digest(__file__),baselines=BASELINES,scenarios=results,unresolved_counts=scene['unresolved_counts'],physical_commands_sent=0,navigation_authorized=False,continuous_bounds_certified=False,simulation_only=True)
    path=f/'summary.json';path.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n');print('RESULT:',report['result'],'REPORT:',path,'SHA256:',digest(path))
    return 0

if __name__=='__main__':raise SystemExit(main())

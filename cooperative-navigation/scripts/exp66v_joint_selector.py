#!/usr/bin/env python3
"""R4.1 offline receding-horizon selector. No dispatch, hardware or release flag.
Use R3 dual-gate candidates; recompute before requesting physical authorization.
The selected action must be rechecked against a fresh frame, never replayed.
"""
import argparse
import copy
import hashlib
import json
import math
from collections import Counter
from datetime import datetime
from pathlib import Path

import run_exp66v_r3_rotation_plan_v422 as r3
import run_exp66v_r2_coordinator_v422 as r2

ROOT = Path(__file__).resolve().parents[1]
RIDS = r3.RIDS
BASELINES = {**r3.BASELINES, 'run_exp66v_r3_rotation_plan_v422.py': 'b929fc56aa7c18d58fbbce815d87136f79010c4371e2ca168e999343a53a8287'}


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def select(model, sup, s0, scales, enum, limits, poses, remaining, width=8, horizon=6, gates=r2):
    require(set(remaining)==set(RIDS) and all(type(v) is int and 0<=v<=5 for v in remaining.values()), 'INVALID_REMAINING_BUDGET')
    require(type(width) is int and 1<=width<=32 and type(horizon) is int and 1<=horizon<=10, 'INVALID_SEARCH_LIMIT')
    root = r3.State(copy.deepcopy(poses), dict.fromkeys(RIDS,0), [])
    frontier = [root]; best = root; rejects = Counter(); examined = 0
    for _ in range(min(horizon, sum(remaining.values()))):
        children = []
        for n in frontier:
            done = r3.goals(sup,n.poses)
            if all(done.values()):
                continue
            audits = gates.rotation_audit(model,sup,s0,scales,n.poses,enum,limits)
            for rid in RIDS:
                if done[rid] or n.counts[rid]>=remaining[rid]:
                    continue
                for label in r3.ACTIONS:
                    d,reason = r3.candidate(gates,model,sup,s0,scales,enum,limits,n.poses,rid,label,audits)
                    examined += 1
                    if d is None:
                        rejects[f'{rid}:{label}:{reason}'] += 1; continue
                    p=copy.deepcopy(n.poses); p[rid].update(d['endpoint'])
                    counts=dict(n.counts); counts[rid]+=1
                    child=r3.State(p,counts,n.steps+[d],min(n.margin,d['margin_cm']))
                    children.append(child)
                    if r3.score(sup,child)<r3.score(sup,best): best=child
        if not children: break
        children.sort(key=lambda n:r3.score(sup,n))
        unique={}
        for n in children:
            key=tuple(n.poses[r][k] for r in RIDS for k in ('x_cm','y_cm','robot_heading_deg'))+tuple(n.counts[r] for r in RIDS)
            if key not in unique: unique[key]=n
        frontier=list(unique.values())[:width]
    return dict(first=best.steps[0] if best.steps else None, steps=best.steps, counts=best.counts, examined=examined, rejections=dict(rejects), goals_estimated=r3.goals(sup,best.poses), minimum_margin_cm=best.margin if best.steps else None, physical_commands_sent=0, navigation_authorized=False)


def recheck(decision, model, sup, s0, scales, enum, limits, fresh_poses, remaining, gates=r2):
    """Re-evaluate same action on latest poses. No substitute action on rejection."""
    require(decision is not None, 'NO_SELECTION')
    rid,label=decision['robot_id'],decision['action']
    require(rid in RIDS and label in r3.ACTIONS and remaining[rid]>0, 'SELECTION_BUDGET_OR_ACTION_INVALID')
    return r3.candidate(gates,model,sup,s0,scales,enum,limits,fresh_poses,rid,label)


def self_test():
    from types import SimpleNamespace
    class Sup:
        scenes={h:{'coca_cola':{'measured_center_cm':[20,70]},'cup':{'measured_center_cm':[70,70]}} for h in r3.HYP}
        def gaps(self,r,p): return {h:70-p['y_cm'] for h in r3.HYP}
    class Model:
        def endpoint(self,r,p,a,k):
            q=dict(p)
            if a=='FORWARD': q['y_cm']+=k
            else: q['robot_heading_deg']+=10 if a=='TURN_LEFT' else -10
            return q
    def forward(model,sup,s0,scales,a,poses,r):
        if abs(poses[r]['robot_heading_deg']-90)>2:return None,'HEADING'
        e=model.endpoint(r,poses[r],a,1.)
        return dict(robot_id=r,action=a,endpoint=e,amplified_endpoint=e,margin_cm=3.),'OK'
    def audit(model,sup,s0,scales,poses,enum,limits):
        return [dict(robot_id=r,action=a,model_accepted=True,assumed_sweep_allowance_cm=1.,original_s0_margin_cm=2.,staging_margin_cm=2.) for r in RIDS for a in r3.ACTIONS[1:]]
    model=Model();sup=Sup();gates=SimpleNamespace(candidate=forward,rotation_audit=audit)
    scales=dict.fromkeys(RIDS,1.);enum={a:a for a in r3.ACTIONS}; lim={}
    p={'0':dict(x_cm=20.,y_cm=30.,robot_heading_deg=100.),'1':dict(x_cm=70.,y_cm=30.,robot_heading_deg=80.)}
    def run(rem,pp=p):return select(model,sup,None,scales,enum,lim,pp,rem,8,6,gates)
    q=run({'0':2,'1':3});assert q['counts']=={'0':2,'1':3},q
    assert {s['action'] for s in q['steps']}==set(r3.ACTIONS)
    assert p['0']['robot_heading_deg']==100
    assert q['physical_commands_sent']==0 and q['navigation_authorized'] is False
    assert run({'0':0,'1':2})['counts']=={'0':0,'1':2}
    assert run({'0':0,'1':0})['first'] is None
    z=copy.deepcopy(p);z['0']['y_cm']=52
    assert run({'0':3,'1':3},z)['counts']['0']==0
    d=next(x for x in q['steps'] if x['robot_id']=='0' and x['action']=='TURN_RIGHT')
    assert recheck(d,model,sup,None,scales,enum,lim,p,{'0':1,'1':1},gates)[0]['action']=='TURN_RIGHT'
    assert recheck(d,model,sup,None,scales,enum,lim,z,{'0':1,'1':1},gates)[0] is None
    try: run({'0':6,'1':0})
    except RuntimeError: pass
    else: raise AssertionError('EXCESS_BUDGET_ACCEPTED')
    print('EXP66V-R4.1 JOINT SELECTOR: 10/10 PASS (synthetic; no hardware)',flush=True)


def main():
    p=argparse.ArgumentParser(description=__doc__);mode=p.add_mutually_exclusive_group(required=True)
    mode.add_argument('--check',action='store_true');mode.add_argument('--preview',action='store_true')
    p.add_argument('--session',type=Path);p.add_argument('--sha256');p.add_argument('--remaining-0',type=int,default=5);p.add_argument('--remaining-1',type=int,default=5);p.add_argument('--width',type=int,default=8);p.add_argument('--horizon',type=int,default=6)
    a=p.parse_args();self_test()
    if a.check:return 0
    require(a.session and a.sha256,'SOURCE_REQUIRED')
    for name,sha in BASELINES.items(): require(r3.digest(ROOT/'scripts'/name)==sha,'BASELINE_CHANGED:'+name)
    from src.navigation.incremental_controller import Action
    from rotation_envelope_exp66_r3_v422 import LIMITS
    _,_,scene,_,_,model,sup,s0,scales,_=r2.load_context(a)
    poses=copy.deepcopy(scene['poses']);rem={'0':a.remaining_0,'1':a.remaining_1};rows=[]
    while sum(rem.values()):
        q=select(model,sup,s0,scales,Action,LIMITS,poses,rem,a.width,a.horizon)
        if q['first'] is None:break
        # Only a synthetic nominal endpoint, not a real observation.
        d,reason=recheck(q['first'],model,sup,s0,scales,Action,LIMITS,poses,rem)
        require(d is not None,'RECHECK_REJECTED:'+reason)
        rid=d['robot_id'];poses[rid].update(d['endpoint']);rem[rid]-=1
        rows.append(dict(decision=d,remaining=dict(rem),search_examined=q['examined']))
        print('VIRTUAL DECISION:',rid,d['action'],'REMAINING:',rem,'MARGIN:',d['margin_cm'],flush=True)
    report=dict(experiment='EXP66V_R4_1_JOINT_SELECTOR_PREVIEW',result='OFFLINE_PREVIEW_ONLY',source_sha256=a.sha256,script_sha256=r3.digest(__file__),rows=rows,remaining=rem,final_poses=poses,goals_estimated=r3.goals(sup,poses),physical_commands_sent=0,navigation_authorized=False,simulation_only=True,continuous_bounds_certified=False)
    f=ROOT/'evidencias/seguranca/v422'/('exp64_exp66v_r4_1_selector_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'));f.mkdir(parents=True,exist_ok=False)
    out=f/'summary.json';out.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n');print('RESULT:',report['result'],'REPORT:',out,'SHA256:',r3.digest(out));return 0

if __name__=='__main__':raise SystemExit(main())

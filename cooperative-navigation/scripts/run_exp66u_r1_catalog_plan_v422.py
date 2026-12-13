#!/usr/bin/env python3
"""Read-only long route replay: compare cooperative scheduling with unchanged S0/R3.
All coordinates are from the verified EXP66T capture. No motor or network access.
"""
import argparse
import copy
import json
import math
from datetime import datetime
from pathlib import Path

import run_exp66u_catalog_plan_v422 as u

RIDS = u.RIDS
KEYS = u.KEYS
POLICIES = ('round_robin', 'keyestudio_first', 'thymio_first', 'separation_first')


def select_order(policy, eligible, preferred, poses, decisions):
    if policy == 'round_robin':
        return next(r for r in (RIDS[preferred], RIDS[1-preferred]) if r in eligible)
    if policy in ('keyestudio_first', 'thymio_first'):
        first = '1' if policy == 'keyestudio_first' else '0'
        return first if first in eligible else eligible[0]
    def separation(r):
        other = poses['1' if r == '0' else '0']
        end = decisions[r][1]['endpoint']
        return math.hypot(end['x_cm']-other['x_cm'], end['y_cm']-other['y_cm'])
    return max(eligible, key=lambda r: (separation(r), r == RIDS[preferred]))


def schedule(policy, budget, next_row, choose, execute, blocks, history):
    preferred=0
    previous=0
    session=None
    while True:
        u.require(not budget.fault and budget.pending is None and budget.attempts==budget.completed,'UNVERIFIED_ACTION')
        row=next_row()
        u.require(row['frame_id']>previous and (session is None or session==row['session']),'INVALID_FRAME')
        previous=row['frame_id'];session=row['session']
        decisions={r:choose(row,r,budget.attempts[r]) for r in RIDS}
        budget.goals.update({r:decisions[r][0]=='GOAL' for r in RIDS})
        snapshot={'frame_id':previous,'decisions':{r:decisions[r][1] for r in RIDS},'completed':dict(budget.completed)}
        history.append(snapshot)
        for r in RIDS:
            if decisions[r][0]=='BLOCKED':blocks.append({'robot_id':r,'frame_id':previous,'reason':decisions[r][1]['reason']})
        if all(budget.goals.values()):return 'BOTH_ESTIMATED_GOALS_REACHED'
        eligible=[r for r in RIDS if decisions[r][0]=='ACTION' and budget.completed[r]<budget.maximum]
        if not eligible:return 'SEGMENT_COMPLETED' if any(decisions[r][0]=='ACTION' for r in RIDS) else 'BLOCKED_SAFE_SEGMENT'
        r=select_order(policy,eligible,preferred,row['robots'],decisions)
        snapshot['selected_robot']=r;preferred=1-RIDS.index(r)
        expected=dict(budget.completed);expected[r]+=1
        execute(row,r,decisions[r][1],budget)
        u.require(budget.pending is None and budget.attempts==budget.completed==expected,'UNVERIFIED_ACTION')


def run_policy(scene, maximum, policy):
    # Reuse the complete, unchanged geometric selection in EXP66U, including
    # the nominal/amplified sweep, heading bounds and rotation envelope.
    # Override only its simulation scheduler, within this process. Restore it
    # even on failure. No physical coordinator is imported for dispatch.
    import mission_scheduler_exp66o_v422 as scheduler
    original=scheduler.schedule_mission
    try:
        scheduler.schedule_mission=lambda b,n,c,e,blocks,h: schedule(policy,b,n,c,e,blocks,h)
        result=u.simulate(copy.deepcopy(scene),maximum)
    finally:
        scheduler.schedule_mission=original
    return result


def score(result):
    # Prefer goals, then smallest worst remaining excess above 12 cm.
    excess=[max(0.,max(result['final_gaps_cm'][r].values())-12.) for r in RIDS]
    return (sum(result['goals_estimated'].values()),-max(excess),-sum(excess))


def self_test():
    p={'0':{'x_cm':0,'y_cm':0},'1':{'x_cm':10,'y_cm':0}}
    d={'0':('ACTION',{'endpoint':{'x_cm':1,'y_cm':0}}),'1':('ACTION',{'endpoint':{'x_cm':11,'y_cm':0}})}
    assert select_order('round_robin',list(RIDS),0,p,d)=='0'
    assert select_order('round_robin',list(RIDS),1,p,d)=='1'
    assert select_order('keyestudio_first',list(RIDS),0,p,d)=='1'
    assert select_order('thymio_first',list(RIDS),1,p,d)=='0'
    assert select_order('separation_first',list(RIDS),0,p,d)=='1'
    assert all(select_order(policy,['0'],1,p,d)=='0' for policy in POLICIES)
    class Budget:
        def __init__(self):
            self.maximum=2;self.completed=dict.fromkeys(RIDS,0);self.attempts=dict(self.completed);self.pending=None;self.fault=False;self.goals=dict.fromkeys(RIDS,False)
    for policy in POLICIES:
        b=Budget(); f=[0]; seen=[]
        def row():
            f[0]+=1;return {'frame_id':f[0],'session':'SYNTHETIC','robots':p}
        def choose(q,r,a):return ('GOAL',{'reason':'GOAL'}) if a==2 else d[r]
        def execute(q,r,decision,b):
            seen.append(r);b.attempts[r]+=1;b.completed[r]+=1
        assert schedule(policy,b,row,choose,execute,[],[])=='BOTH_ESTIMATED_GOALS_REACHED'
        assert len(seen)==4 and b.completed=={'0':2,'1':2}
    print('EXP66U-R1 SCHEDULER CONTRACTS: PASS (14 synthetic assertions; no hardware)',flush=True)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--check',action='store_true');ap.add_argument('--session',type=Path);ap.add_argument('--sha256');ap.add_argument('--max-per-robot',type=int,default=80)
    a=ap.parse_args();self_test()
    if a.check:return 0
    u.require(a.session is not None and a.sha256 is not None and 1<=a.max_per_robot<=100,'INVALID_ARGUMENTS')
    scene=u.read_scene(a.session.resolve(),a.sha256)
    out=u.EVIDENCE/('exp64_exp66u_r1_catalog_plan_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'));out.mkdir(mode=0o700)
    report={'experiment':'EXP66U_R1_SCHEDULING_COMPARISON','physical_commands_sent':0,'navigation_authorized':False,'mission_goal_verified':False,'original_S0_retained':True,'source_sha256':a.sha256,'unresolved_counts':scene['unresolved_counts'],'runs':{}}
    # Preserve all unresolved detections; neither assume they are obstacles nor
    # automatically dismiss them as robot false positives.
    report['unresolved_detections']=[{'frame_id':f['frame_id'],'objects':f['unresolved']} for f in scene['frame_audit']]
    for f in report['unresolved_detections']:
        print('UNRESOLVED FRAME',f['frame_id'],[(o['class_name'],round(o['confidence'],3),o.get('contact_cm')) for o in f['objects']],flush=True)
    for policy in POLICIES:
        r=run_policy(scene,a.max_per_robot,policy);report['runs'][policy]=r
        print('POLICY:',policy,'STATE:',r['state'],'COUNTS:',r['counts'],'GAPS:',json.dumps(r['final_gaps_cm']),flush=True)
        print('LIMITS:',json.dumps({rid:r['final_decisions'][rid] for rid in RIDS}),flush=True)
    best=max(POLICIES,key=lambda name:score(report['runs'][name]));report['best_policy']=best
    report['result']='SIMULATION_GOALS_ESTIMATED' if all(report['runs'][best]['goals_estimated'].values()) else 'SIMULATION_PARTIAL'
    path=out/'summary.json';path.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print('BEST POLICY:',best,'RESULT:',report['result'],'REPORT:',path,'SHA256:',u.digest(path),flush=True)
    return 0

if __name__=='__main__':raise SystemExit(main())

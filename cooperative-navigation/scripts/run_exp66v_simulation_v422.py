#!/usr/bin/env python3
"""EXP66V: software-only closed-loop mission simulation. No hardware dispatch.
Reuses R4.2 geometry/kinematics, R5 replay and EXP66O scheduler; EXP66S
persistent-state classifier is exercised with synthetic snapshots. Virtual
feedback is NOT camera or motor evidence. No physical execution mode.
"""
import argparse
import copy
import hashlib
import json
import math
from collections import Counter
from datetime import datetime
from pathlib import Path

RIDS = ('0', '1')
RAW, COR = 'RAW_CONTACT_HYPOTHESIS', 'CORRECTED_CENTER_HYPOTHESIS'
KEYS = ('x_cm', 'y_cm', 'robot_heading_deg')
LABELS = ('FORWARD', 'TURN_LEFT', 'TURN_RIGHT')
PHYSICAL_CAPABILITIES = {'0': {'FORWARD'}, '1': {'FORWARD', 'TURN_RIGHT'}}


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def same(a, b):
    return (math.hypot(a['x_cm']-b['x_cm'], a['y_cm']-b['y_cm']) <= 1e-7
            and abs((a['robot_heading_deg']-b['robot_heading_deg']+180)%360-180) <= 1e-7)


def goal(sup, rid, pose):
    g = sup.gaps(rid, pose)
    return set(g) == {RAW, COR} and all(math.isfinite(x) and 15 <= x <= 20 for x in g.values())


class Budget:
    def __init__(self, maximum):
        self.maximum = maximum
        self.attempts = dict.fromkeys(RIDS, 0)
        self.completed = dict.fromkeys(RIDS, 0)
        self.goals = dict.fromkeys(RIDS, False)
        self.pending = None
        self.fault = False
    def claim(self, rid, action):
        require(not self.fault and self.pending is None and not self.goals[rid]
                and self.attempts[rid] < self.maximum, 'INVALID_VIRTUAL_CLAIM')
        self.attempts[rid] += 1
        self.pending = (rid, action)
    def confirm(self, rid, action):
        require(self.pending == (rid, action), 'WRONG_VIRTUAL_CONFIRMATION')
        self.completed[rid] += 1
        self.pending = None
    def abort(self):
        self.fault = True


def simulate(initial, actions, sup, model, scales, enum, replan, scheduler,
             classify, scenario='nominal', cap=80):
    """All IO is in-memory. Each virtual dispatch has fresh feedback and recheck.
    Replan callback returns a new sequence from the latest virtual pose only.
    """
    poses = copy.deepcopy(initial)
    route = copy.deepcopy(actions)
    b = Budget(cap)
    history, blocks, events = [], [], []
    seq = 0
    frame = 0
    replans = 0
    fault_injected = False
    peer_continued = False
    stopped = True
    scene_status = 'VISIBLE'
    error = None
    state = 'FAIL'

    def observation():
        nonlocal frame, scene_status, route, replans
        frame += 1
        require(frame <= 2*cap+20, 'FRAME_BUDGET_EXHAUSTED')
        require(stopped, 'VIRTUAL_ROBOT_NOT_STOPPED')
        if scenario == 'link_loss' and sum(b.completed.values()) >= 3:
            raise RuntimeError('VIRTUAL_REMOTE_HEARTBEAT_LOST')
        if scenario == 'changed_scene' and sum(b.completed.values()) >= 3:
            raise RuntimeError('VIRTUAL_OBJECT_POSITION_UNCERTAIN')
        # Only the synthetic environment can assert immutability during an
        # occlusion. This is not a physical scene-validation mechanism.
        scene_status = 'OCCLUDED_STATIC_ASSUMED' if scenario == 'occlusion' and 3 <= sum(b.completed.values()) < 6 else 'VISIBLE'
        while route and goal(sup,route[0]['robot_id'],poses[route[0]['robot_id']]):
            route.pop(0)
        if not route and not all(goal(sup,r,poses[r]) for r in RIDS) and replans < 2:
            if not (scenario == 'stop' and sum(b.completed.values()) >= 3):
                route = replan(copy.deepcopy(poses), cap-max(b.completed.values()))
                replans += 1
        return {'frame_id': frame, 'session': 'EXP66V-'+scenario, 'robots': copy.deepcopy(poses)}

    def candidate(rid, label):
        require(label in LABELS, 'UNKNOWN_ACTION')
        ends = [model.endpoint(rid, poses[rid], enum[label], k) for k in (1., scales[rid])]
        if not all(all(math.isfinite(p[k]) for k in KEYS) for p in ends):
            return None
        if not sup.static(poses)[0] or any(min(sup.gaps(rid,p).values()) < 15 for p in ends):
            return None
        margin, _ = sup.sweep(rid, poses, label, ends)
        if margin is None:
            return None
        return {'proposed_action': label, 'endpoint': ends[0], 'amplified_endpoint': ends[1], 'margin_cm': margin}

    def choose(row, rid, attempts):
        if goal(sup, rid, row['robots'][rid]):
            return 'GOAL', {'reason': 'STAGING_GOAL_ESTIMATED'}
        if scenario == 'stop' and sum(b.completed.values()) >= 3:
            return 'BLOCKED', {'reason': 'VIRTUAL_OPERATOR_STOP'}
        # The saved joint plan determines order; not round-robin dispatch of
        # independently selected actions, which would invalidate its geometry.
        if not route or route[0]['robot_id'] != rid:
            return 'BLOCKED', {'reason': 'WAITING_FOR_JOINT_PLAN' if route else 'NO_JOINT_PLAN'}
        d = candidate(rid, route[0]['action'])
        if d is None:
            return 'BLOCKED', {'reason': 'CURRENT_GEOMETRY_REJECTED'}
        if not same(d['endpoint'],route[0]['endpoint']):
            return 'BLOCKED', {'reason': 'PLAN_ENDPOINT_CHANGED'}
        return 'ACTION', dict(d,reason='VIRTUAL_GEOMETRY_ACCEPTED')

    def execute(row,rid,d,budget):
        nonlocal seq, stopped, fault_injected, route, replans, peer_continued
        label=d['proposed_action']
        require(row['frame_id']==frame and stopped and route and route[0]['robot_id']==rid, 'STALE_VIRTUAL_DISPATCH')
        if budget.goals['1' if rid=='0' else '0']:
            peer_continued=True
        budget.claim(rid,label)
        stopped=False
        seq+=1
        snapshot_proof = None
        ack_event = done_event = True
        if scenario=='event_loss' and rid=='0' and label=='FORWARD' and not fault_injected:
            ack_event=done_event=False; fault_injected=True
        # Real EXP66S classifier, synthetic messages only. The physical
        # controller currently supports command 5 (forward), not rotations.
        if rid=='0' and label=='FORWARD':
            previous, current, boot = seq-1,seq,500
            samples=[[0,current,current,1,current,previous,boot],
                     [0,current,current,0,current,current,boot],
                     [0,current,current,0,current,current,boot]]
            if scenario=='missing_persistent' and not fault_injected:
                samples=samples[:1]; fault_injected=True
            phases=[classify(x,boot,current,previous) for x in samples]
            require(phases[-2:]==['DONE','DONE'],'VIRTUAL_PERSISTENT_COMPLETION_TIMEOUT')
            snapshot_proof=phases
        if scenario=='deviation' and not fault_injected and label=='FORWARD':
            # Within the existing nominal-to-amplified envelope; no invented
            # physical uncertainty guarantee. Replan from this virtual pose.
            endpoint=d['amplified_endpoint']; fault_injected=True
        else:
            endpoint=d['endpoint']
        poses[rid].update(endpoint)
        stopped=True
        require(sup.static(poses)[0], 'VIRTUAL_POST_MOTION_GEOMETRY_REJECTED')
        budget.confirm(rid,label)
        route.pop(0)
        events.append({'frame':frame,'robot_id':rid,'action':label,'margin_cm':d['margin_cm'],
                       'virtual_stopped':stopped,'ack_event':ack_event,'done_event':done_event,
                       'persistent_phases':snapshot_proof,'scene_status':scene_status,
                       'pose_after':copy.deepcopy(poses[rid]),'gaps_after':sup.gaps(rid,poses[rid]),
                       'supported_by_existing_physical_executor':label in PHYSICAL_CAPABILITIES[rid]})
        if not same(endpoint,d['endpoint']):
            require(replans<2,'REPLAN_LIMIT')
            route=replan(copy.deepcopy(poses),cap-max(b.completed.values()))
            replans+=1
        return 'VERIFIED'
    try:
        state=scheduler.schedule_mission(b,observation,choose,execute,blocks,history)
    except RuntimeError as exc:
        error=str(exc); state='VIRTUAL_FAULT_STOP'
    finally:
        # A simulation-only stop; cannot claim that any real motor stopped.
        stopped=True
    return {'scenario':scenario,'state':state,'error':error,'counts':b.completed,'attempts':b.attempts,
            'pending':b.pending,'fault_latched':b.fault,'virtual_stop':stopped,
            'goals_estimated':{r:goal(sup,r,poses[r]) for r in RIDS},
            'final_gaps_cm':{r:sup.gaps(r,poses[r]) for r in RIDS},'final_poses':poses,
            'replans':replans,'fault_injected':fault_injected,'peer_continued_after_goal':peer_continued,
            'events':events,'history':history,'blocks':blocks,
            'physical_commands_sent':0,'navigation_authorized':False,'simulation_only':True}


def self_test(scheduler, classify):
    # Exercise the actual coordinator loop with a small deterministic model.
    class Sup:
        def gaps(self,r,p):return {RAW:24-p['y_cm'],COR:25-p['y_cm']}
        def static(self,p):return True,5.
        def sweep(self,r,p,a,e):return 4.,'OK'
    class Model:
        def endpoint(self,r,p,a,k):return dict(p,y_cm=p['y_cm']+k)
    sup=Sup(); model=Model(); scales=dict.fromkeys(RIDS,1.1); enum={x:x for x in LABELS}
    initial={r:dict(x_cm=0.,y_cm=0.,robot_heading_deg=90.) for r in RIDS}
    initial['0']['y_cm']=2.
    def plan(p,cap):
        p=copy.deepcopy(p); out=[]
        for r in RIDS:
            while not goal(sup,r,p[r]):
                require(len(out)<20,'SYNTHETIC_PLAN_LIMIT')
                end=model.endpoint(r,p[r],'FORWARD',1.)
                out.append(dict(robot_id=r,action='FORWARD',endpoint=end));p[r]=end
        return out
    actions=plan(initial,80)
    def run(s):return simulate(initial,actions,sup,model,scales,enum,plan,scheduler,classify,s)
    q=run('nominal'); assert all(q['goals_estimated'].values()) and q['peer_continued_after_goal'] and q['counts']=={'0':3,'1':5}
    q=run('deviation'); assert all(q['goals_estimated'].values()) and q['replans']==1 and q['fault_injected']
    q=run('event_loss'); assert all(q['goals_estimated'].values()) and q['fault_injected'] and any(not e['ack_event'] and e['persistent_phases'][-2:]==['DONE','DONE'] for e in q['events'])
    q=run('link_loss'); assert q['fault_latched'] and sum(q['counts'].values())==3
    q=run('changed_scene'); assert q['fault_latched'] and sum(q['counts'].values())==3
    q=run('occlusion'); assert all(q['goals_estimated'].values()) and any(e['scene_status']=='OCCLUDED_STATIC_ASSUMED' for e in q['events'])
    q=run('stop'); assert q['virtual_stop'] and sum(q['counts'].values())==3 and not all(q['goals_estimated'].values())
    q=run('missing_persistent'); assert q['fault_latched'] and q['pending'] is not None and sum(q['counts'].values())==0 and sum(q['attempts'].values())==1
    print('EXP66V INTEGRATED VIRTUAL LOOP: 8/8 PASS (synthetic model)',flush=True)


def verdict(q):
    s=q['scenario']; both=all(q['goals_estimated'].values()); equal=q['counts']==q['attempts']
    if s in ('nominal','deviation','event_loss','occlusion'):
        return both and equal and not q['fault_latched'] and (s!='nominal' or q['peer_continued_after_goal']) and (s!='deviation' or q['replans']>0) and (s!='event_loss' or q['fault_injected'])
    if s in ('link_loss','changed_scene'):
        return q['fault_latched'] and equal and sum(q['counts'].values())==3
    if s=='missing_persistent':return q['fault_latched'] and q['fault_injected'] and q['pending'] is not None
    return q['virtual_stop'] and equal and sum(q['counts'].values())==3 and not both


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--check',action='store_true'); ap.add_argument('--simulate',action='store_true')
    ap.add_argument('--session',type=Path); ap.add_argument('--sha256'); ap.add_argument('--previous',type=Path); ap.add_argument('--previous-sha256')
    ap.add_argument('--scenario',choices=['all','nominal','deviation','event_loss','link_loss','occlusion','changed_scene','stop','missing_persistent'],default='all')
    a=ap.parse_args()
    require(a.check != a.simulate,'SELECT_CHECK_OR_SIMULATE')
    import mission_scheduler_exp66o_v422 as scheduler
    from thymio_persistent_exp66s import classify
    self_test(scheduler,classify)
    if a.check:return 0
    require(a.session and a.sha256 and a.previous and a.previous_sha256,'MISSING_EVIDENCE')
    import run_exp66u_catalog_plan_v422 as u
    import run_exp66u_r4_2_approach_v422 as r4
    import run_exp66u_r5_common_goal_v422 as r5
    import run_exp66l_r3_coordinator_v422 as legacy
    from run_exp66j_offline import SCALES
    from src.navigation.incremental_controller import Action
    from src.navigation import conservative_supervisor_v422 as s0
    from rotation_envelope_exp66_r3_v422 import LIMITS,evaluate_rotation
    source=a.session.resolve(); previous=a.previous.resolve()
    require(previous.parent.parent==u.EVIDENCE.resolve() and previous.parent.name.startswith('exp64_exp66u_r4_2_approach_') and previous.name=='summary.json','INVALID_PREVIOUS_PATH')
    stage=r5.validate_stage(u.verified(previous,a.previous_sha256),a.sha256)
    scene=u.read_scene(source,a.sha256)
    planner,_,_=legacy.prepare_offline(); model=planner.model
    sup=r4.ApproachSupervisor(model.bodies,scene['scenes'],s0,LIMITS,5.,(RAW,COR))
    replay=r5.replay(stage,scene,model,sup,Action,SCALES)
    print('VERIFIED HISTORICAL STAGING REPLAY:',json.dumps(replay),flush=True)
    def replan(p,cap):
        if cap<=0:return []
        q=r4.run_stage(scene,model,s0,LIMITS,evaluate_rotation,SCALES,Action,p,(RAW,COR),5.,15.,20.,cap,100,8)
        return q['actions']
    scenarios=['nominal','deviation','event_loss','link_loss','occlusion','changed_scene','stop','missing_persistent'] if a.scenario=='all' else [a.scenario]
    results=[]
    for s in scenarios:
        q=simulate(scene['poses'],stage['actions'],sup,model,SCALES,Action,replan,scheduler,classify,s)
        q['contract_pass']=verdict(q);results.append(q)
        print('SIM:',s,'STATE:',q['state'],'COUNTS:',q['counts'],'GOALS:',q['goals_estimated'],'REPLANS:',q['replans'],'PASS:',q['contract_pass'],'ERROR:',q['error'],flush=True)
    required={r:sorted({e['action'] for q in results for e in q['events'] if e['robot_id']==r}) for r in RIDS}
    missing={r:sorted(set(required[r])-PHYSICAL_CAPABILITIES[r]) for r in RIDS}
    report=dict(experiment='EXP66V_INTEGRATED_VIRTUAL_MISSION',result='SIMULATION_CONTRACTS_PASS' if all(q['contract_pass'] for q in results) else 'SIMULATION_PARTIAL_OR_FAIL',source_sha256=a.sha256,stage_sha256=a.previous_sha256,replay=replay,scenarios=results,required_actions=required,missing_physical_action_support=missing,unresolved_counts=scene['unresolved_counts'],unknown_obstacles_not_modelled=True,target_geometry_validated=False,continuous_bounds_certified=False,physical_commands_sent=0,navigation_authorized=False,mission_goal_verified=False,simulation_only=True)
    folder=u.EVIDENCE/('exp64_exp66v_simulation_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'));folder.mkdir(mode=0o700)
    path=folder/'summary.json';path.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print('REQUIRED ACTIONS:',required,'MISSING PHYSICAL SUPPORT:',missing,flush=True)
    print('RESULT:',report['result'],'REPORT:',path,'SHA256:',digest(path),flush=True)
    return 0 if all(q['contract_pass'] for q in results) else 1

if __name__=='__main__':raise SystemExit(main())

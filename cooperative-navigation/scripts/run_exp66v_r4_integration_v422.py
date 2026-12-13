#!/usr/bin/env python3
"""R4 integration replay: real R2/R3 gates and R3 persistent classifier, virtual IO only.
No physical mode, camera, serial or socket. Captured evidence never grants movement.
"""
import argparse
import copy
import hashlib
import json
from datetime import datetime
from pathlib import Path
from collections import Counter
import exp66v_r4_actions as core
import run_exp66v_r3_rotation_plan_v422 as r3
import thymio_persistent_exp66v_r3_bench as persistent
import run_exp66v_r2_coordinator_v422 as r2

ROOT=Path(__file__).resolve().parents[1]
BASELINES={**r3.BASELINES,
 'run_exp66v_r3_rotation_plan_v422.py':'b929fc56aa7c18d58fbbce815d87136f79010c4371e2ca168e999343a53a8287',
 'thymio_persistent_exp66v_r3_bench.py':'a25544562b53c360ba70d7ed39a9e0de5c32afda843056b292e811a7ce49f916'}
LIMITS={('0','TURN_LEFT'):(12.,22.,1.),('0','TURN_RIGHT'):(-22.,-12.,1.),('1','TURN_LEFT'):(1.,5.,.5),('1','TURN_RIGHT'):(-3.,-.5,.5)}
require=core.require

def digest(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()

def local_completion(label,seq,previous,boot,missing=False,wrong=False):
    command=core.COMMANDS[label]
    actual=({2:3,3:5,5:2}[command] if wrong else command)
    states=[[actual,seq,previous,0,previous,previous,boot],[0,seq,seq,1,seq,previous,boot],[0,seq,seq,0,seq,seq,boot],[0,seq,seq,0,seq,seq,boot]]
    if missing:states=states[:2]
    phases=[persistent.classify(x,boot,seq,previous,command) for x in states]
    require(phases[-2:]==['DONE','DONE'],'PERSISTENT_COMPLETION_TIMEOUT')
    proof=dict(command=command,motor_profile=list(core.profile('0',label)),ack_persisted=True,done_persisted=True,confirmation_method='PERSISTENT_FIRMWARE_STATE',phases=phases,notification_received=False)
    core.persistent_proof(proof,label);return proof

class VirtualRemote:
    """In-memory protocol double, NOT a test of TCP or physical watchdog."""
    def __init__(self):self.pending=None;self.attempts=0;self.verified=0;self.seen=set();self.stopped=True
    def action(self,command_id,label,frame):
        require(self.pending is None and self.stopped and command_id not in self.seen and self.attempts<5,'REMOTE_DISPATCH_REJECTED')
        core.profile('1',label);self.seen.add(command_id);self.attempts+=1;self.pending=(command_id,frame);return dict(command_id=command_id,action=label,motor_profile=list(core.profile('1',label)),software_stopped=True,disarmed=True,simulated=True)
    def verify(self,command_id,frame):
        require(self.pending is not None and self.pending[0]==command_id and frame>self.pending[1],'REMOTE_VERIFY_REJECTED')
        self.pending=None;self.verified+=1;return self.verified

def replay(poses,steps,model,sup,s0,scales,enum,limits,inject=None):
    poses=copy.deepcopy(poses);budget=r2.Segment(5);remote=VirtualRemote();rows=[];local_seq=0;frame=0;error=None
    try:
        for step in steps:
            rid,label=step['robot_id'],step['action'];frame+=1
            require(not budget.fault and budget.pending is None,'PENDING_ACTION')
            decision,why=r3.candidate(r2,model,sup,s0,scales,enum,limits,poses,rid,label)
            require(decision is not None,'REPLAY_GATE:'+why)
            for k in ('endpoint','amplified_endpoint'):
                require(all(abs(decision[k][x]-step[k][x])<1e-7 for x in ('x_cm','y_cm','robot_heading_deg')),'REPLAY_ENDPOINT_MISMATCH')
            require(abs(decision['margin_cm']-step['margin_cm'])<1e-7,'REPLAY_MARGIN_MISMATCH')
            budget.claim(rid);rec=dict(robot_id=rid,action=label,profile=list(core.profile(rid,label)),frame=frame,margin_cm=decision['margin_cm'],result='PENDING');rows.append(rec)
            if rid=='0':
                seq=local_seq+1;rec['proof']=local_completion(label,seq,local_seq,777,missing=inject=='missing_persistent');local_seq=seq
            else:
                cid=f'virtual-{frame}';rec['proof']=remote.action(cid,label,frame)
            after=copy.deepcopy(poses);after[rid].update(decision['endpoint'])
            if inject=='wrong_turn' and label!='FORWARD':after[rid]['robot_heading_deg']=poses[rid]['robot_heading_deg']
            rec['metrics']=core.motion_metrics(poses,after,rid,label,limits)
            rec['gaps']=core.post_geometry(sup,s0,model,rid,label,poses,after)
            frame+=1
            if rid=='1':require(remote.verify(cid,frame)==budget.attempts['1'],'REMOTE_COUNTER_MISMATCH')
            budget.confirm(rid);rec['result']='VERIFIED_VIRTUAL';poses=after
    except RuntimeError as ex:
        budget.abort();error=str(ex)
    return dict(result='VIRTUAL_FAULT_STOP' if error else 'REPLAY_VERIFIED',error=error,counts=budget.verified,attempts=budget.attempts,actions=rows,action_counts=dict(Counter(x['robot_id']+':'+x['action'] for x in rows if x['result']=='VERIFIED_VIRTUAL')),final_poses=poses,remote_verified=remote.verified,pending=budget.pending,physical_commands_sent=0,navigation_authorized=False,simulation_only=True)

def checks():
    # Actual persistent state classifier and six endpoint/profile bindings.
    count=0
    def rejects(fn):
        nonlocal count
        try:fn()
        except RuntimeError:count+=1
        else:raise AssertionError('FAULT_ACCEPTED')
    for label in core.LABELS:
        core.persistent_proof(local_completion(label,2,1,777),label);count+=1
        rejects(lambda:local_completion(label,2,1,777,missing=True))
        rejects(lambda:local_completion(label,2,1,777,wrong=True))
    poses={r:dict(x_cm=20+40*int(r),y_cm=30.,robot_heading_deg=90.) for r in core.RIDS}
    for rid in core.RIDS:
        for label in core.LABELS:
            z=copy.deepcopy(poses)
            if label=='FORWARD':z[rid]['y_cm']+=1.
            else:z[rid]['robot_heading_deg']+=sum(LIMITS[rid,label][:2])/2
            core.motion_metrics(poses,z,rid,label,LIMITS);count+=1
            rejects(lambda:core.motion_metrics(poses,poses,rid,label,LIMITS))
            bad=copy.deepcopy(z);bad['1' if rid=='0' else '0']['x_cm']+=1
            rejects(lambda:core.motion_metrics(poses,bad,rid,label,LIMITS))
    for label in core.LABELS:
        remote=VirtualRemote();assert remote.action('x',label,2)['motor_profile']==list(core.profile('1',label));count+=1
        rejects(lambda:remote.verify('x',2));rejects(lambda:remote.action('y',label,3))
        assert remote.verify('x',3)==1;count+=1
        rejects(lambda:remote.action('x',label,4))
    rejects(lambda:core.profile('0','STOP'))
    assert count==43,count
    print(f'EXP66V-R4 ACTION INTEGRATION: {count}/{count} PASS (synthetic; no hardware)',flush=True)
    replay_regression()


def replay_regression():
    from types import SimpleNamespace
    class Model:
        bodies={r:SimpleNamespace(bounding_radius=8.) for r in core.RIDS}
        def endpoint(self,r,p,label,k):
            q=dict(p)
            if label=='FORWARD':
                import math
                h=math.radians(p['robot_heading_deg']);q['x_cm']+=k*math.cos(h);q['y_cm']+=k*math.sin(h)
            else:q['robot_heading_deg']+=sum(LIMITS[r,label][:2])/2
            return q
    class Sup:
        scenes={h:{'coca_cola':{'measured_center_cm':[20,70]},'cup':{'measured_center_cm':[60,70]}} for h in r3.HYP}
        def static(self,p):return True,20.
        def gaps(self,r,p):return {h:70-p['y_cm'] for h in r3.HYP}
        def sweep(self,*a):return 10.,'OK'
    class S0:
        def evaluate_static(self,*a):return dict(conservative_pass=True,physical_motion_authorized=False,constraints_cm={r+':BOUNDARY':25. for r in core.RIDS},minimum_margin_cm=25.)
        def evaluate_candidate(self,*a):return dict(conservative_pass=True,physical_motion_authorized=False,conservative_margin_cm=10.)
    model,sup,s0=Model(),Sup(),S0();scales=dict.fromkeys(core.RIDS,1.1);enum={a:a for a in core.LABELS}
    initial={r:dict(x_cm=20+40*int(r),y_cm=30.,robot_heading_deg=90.) for r in core.RIDS};poses=copy.deepcopy(initial);steps=[]
    for label in ('TURN_LEFT','TURN_RIGHT','FORWARD'):
        for rid in core.RIDS:
            d,why=r3.candidate(r2,model,sup,s0,scales,enum,LIMITS,poses,rid,label);require(d is not None,why)
            steps.append(d);poses[rid].update(d['endpoint'])
    result=replay(initial,steps,model,sup,s0,scales,enum,LIMITS)
    assert result['result']=='REPLAY_VERIFIED' and result['counts']=={'0':3,'1':3} and len(result['action_counts'])==6,result
    lost=replay(initial,steps,model,sup,s0,scales,enum,LIMITS,inject='missing_persistent')
    assert lost['result']=='VIRTUAL_FAULT_STOP' and lost['attempts']=={'0':1,'1':0} and lost['counts']=={'0':0,'1':0}
    wrong=replay(initial,steps,model,sup,s0,scales,enum,LIMITS,inject='wrong_turn')
    assert wrong['error']=='ROTATION_ENDPOINT_REJECTED' and wrong['attempts']=={'0':1,'1':0}
    tampered=copy.deepcopy(steps);tampered[0]['endpoint']['x_cm']+=1
    bad=replay(initial,tampered,model,sup,s0,scales,enum,LIMITS)
    assert bad['error']=='REPLAY_ENDPOINT_MISMATCH' and bad['attempts']=={'0':0,'1':0}
    print('EXP66V-R4 REPLAY REGRESSION: 4/4 PASS (all six action bindings; fault stop; no hardware)',flush=True)


def main():
    p=argparse.ArgumentParser(description=__doc__);mode=p.add_mutually_exclusive_group(required=True);mode.add_argument('--check',action='store_true');mode.add_argument('--replay',action='store_true')
    p.add_argument('--session',type=Path);p.add_argument('--sha256');p.add_argument('--rotation-report',type=Path);p.add_argument('--rotation-sha256');a=p.parse_args()
    checks()
    if a.check:return 0
    require(a.session and a.sha256 and a.rotation_report and a.rotation_sha256,'MISSING_REPLAY_EVIDENCE')
    for name,sha in BASELINES.items():require(digest(ROOT/'scripts'/name)==sha,'BASELINE_CHANGED:'+name)
    report=r2.verified(a.rotation_report,a.rotation_sha256)
    require(report['experiment']=='EXP66V_R3_MULTI_ACTION_PREVIEW' and report['result']=='OFFLINE_PREVIEW_ONLY' and report['source_sha256']==a.sha256 and report['script_sha256']==BASELINES['run_exp66v_r3_rotation_plan_v422.py'] and report['physical_commands_sent']==0 and report['simulation_only'] is True and report['navigation_authorized'] is False,'INVALID_R3_REPORT')
    from src.navigation.incremental_controller import Action
    from rotation_envelope_exp66_r3_v422 import LIMITS as actual_limits
    require(dict(actual_limits)==LIMITS,'ROTATION_LIMITS_CHANGED')
    _,_,scene,_,_,model,sup,s0,scales,_=r2.load_context(a)
    results={}
    for name,offset in [('nominal',0),('heading_plus_6',6),('heading_minus_6',-6)]:
        q=report['scenarios'][name];require(q['synthetic_heading_offset_deg']==offset,'OFFSET_MISMATCH')
        poses=copy.deepcopy(scene['poses'])
        for r in core.RIDS:poses[r]['robot_heading_deg']=(poses[r]['robot_heading_deg']+offset)%360
        result=replay(poses,q['steps'],model,sup,s0,scales,Action,actual_limits)
        result['expected_counts']=q['counts'];result['pass']=result['result']=='REPLAY_VERIFIED' and result['counts']==q['counts'];results[name]=result
        print('REPLAY:',name,'COUNTS:',result['counts'],'ACTIONS:',result['action_counts'],'PASS:',result['pass'],'ERROR:',result['error'],flush=True)
    # Inject loss of a persistent proof into the recorded nominal route; never repeat.
    q=report['scenarios']['nominal'];fault=replay(scene['poses'],q['steps'],model,sup,s0,scales,Action,actual_limits,inject='missing_persistent')
    fault['pass']=fault['result']=='VIRTUAL_FAULT_STOP' and fault['error']=='PERSISTENT_COMPLETION_TIMEOUT' and fault['attempts']['0']==fault['counts']['0']+1
    results['missing_persistent']=fault
    print('FAULT INJECTION:',fault['error'],'PASS:',fault['pass'])
    passed=all(v['pass'] for v in results.values());f=ROOT/'evidencias/seguranca/v422'/('exp64_exp66v_r4_integration_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'));f.mkdir(parents=True,exist_ok=False)
    out=dict(experiment='EXP66V_R4_ACTION_INTEGRATION_REPLAY',result='OFFLINE_INTEGRATION_PASS' if passed else 'OFFLINE_INTEGRATION_REVIEW',source_sha256=a.sha256,rotation_report_sha256=a.rotation_sha256,scenarios=results,physical_commands_sent=0,navigation_authorized=False,simulation_only=True,continuous_bounds_certified=False)
    path=f/'summary.json';path.write_text(json.dumps(out,indent=2,allow_nan=False)+'\n');print('RESULT:',out['result'],'REPORT:',path,'SHA256:',digest(path));return int(not passed)

if __name__=='__main__':raise SystemExit(main())

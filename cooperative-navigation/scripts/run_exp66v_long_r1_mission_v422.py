#!/usr/bin/env python3
"""Single operator entry point for the approved, segmented forward-only PoC.
Does not change S0, motor profiles, deadlines, server or camera frame caps.
No automatic retries, no FINAL release, no claim of target arrival. A new
reviewed preflight and supervised server session remain mandatory per segment.
"""
import argparse
import hashlib
import json
import os
import subprocess
import sys
from datetime import datetime
from pathlib import Path
from types import SimpleNamespace

ROOT=Path(__file__).resolve().parents[1]
E=ROOT/'evidencias/seguranca/v422'
S=ROOT/'scripts'
RIDS=('0','1')
NAMES={'pre':'run_exp66t_r1_preflight_v422.py','r1':'run_exp66v_r1_coordinator_v422.py','r2':'run_exp66v_r2_coordinator_v422.py','r21':'run_exp66v_r2_1_coordinator_v422.py'}
HASHES={'pre':'8fa4447a318789387d59b61727c1b5ddb92e9c9a0aad9251b221534be3749901','r1':'7d4b4c2c4988e0ca0dcafac3c2714bc34461b1f30b67abb36926ec4b70d96989','r2':'aeff3cbd2f79634ad66740867715246573d1bae9c87c12c4c2b4fe61bf5a8fbc','r21':'a6a4c5b6007c0e4286e16f2ab6426403d967dfcc5ab0421f73e2ed446f2fd70b'}
PREFIX={'pre':'exp64_exp66t_preflight_','r1':'exp64_exp66v_r1_','r2':'exp64_exp66v_r2_','r21':'exp64_exp66v_r2_1_'}
PASS={'r1':'DUAL_SEGMENT_VERIFIED','r2':'MULTIPULSE_CAP_VERIFIED','r21':'INDEPENDENT_CAPS_VERIFIED'}
BENCH=E/'exp66s_bench_20261213_123149_009449/summary.json'
BSHA='257bc8692170dc2a57f928b7db9cfec1c7c3671f52e6ec71bd4e9a783569f7a4'


def require(ok,reason):
    if not ok: raise RuntimeError(reason)


def digest(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def load(p):return json.loads(Path(p).read_text())


def pair(name,path):return ['--'+name+'-report',str(path),'--'+name+'-sha256',digest(path)]


def select_caps(predict, symmetric=False):
    """Only use caps for which the unchanged preview predicts every action.
    Shrink monotonically, or stop. Never relax the candidate gate."""
    caps=dict.fromkeys(RIDS,5)
    for _ in range(11):
        q=predict(caps); counts=q['counts']
        require(set(counts)==set(RIDS) and all(type(counts[r]) is int and 0<=counts[r]<=caps[r] for r in RIDS),'INVALID_PREVIEW_COUNTS')
        if counts==caps:return caps,q
        caps=dict.fromkeys(RIDS,min(counts.values())) if symmetric else dict(counts)
        if sum(caps.values())==0:return None,q
    raise RuntimeError('CAP_SELECTION_LIMIT')


def run_report(stage,mode,args,expected,record):
    prefix=PREFIX[stage]+('' if stage=='pre' else mode+'_')
    # Enumerate before/after, never select an old or concurrent report by mtime.
    before=set(E.glob(prefix+'*/summary.json'))
    require(digest(S/NAMES[stage])==HASHES[stage],'SOURCE_CHANGED:'+stage)
    env=os.environ.copy();env['PYTHONPATH']=str(ROOT)+':'+str(S);env['PYTHONDONTWRITEBYTECODE']='1'
    command=[sys.executable,'-u',str(S/NAMES[stage]),'--'+mode,*args]
    print('\nRUN:',stage,mode,flush=True)
    rc=subprocess.run(command,cwd=ROOT,env=env,check=False).returncode
    new=set(E.glob(prefix+'*/summary.json'))-before
    require(len(new)==1,f'EXPECTED_ONE_NEW_REPORT:{stage}:{mode}:{len(new)}:RC={rc}')
    p=new.pop(); q=load(p)
    record.append(dict(stage=stage,mode=mode,path=str(p),sha256=digest(p),result=q.get('result'),returncode=rc))
    require(rc==0 and q.get('result')==expected,f'STOP:{stage}:{mode}:{q.get("result")}:{q.get("error")}')
    require(q.get('navigation_authorized') is False,'UNEXPECTED_AUTHORIZATION')
    if mode!='execute':require(q.get('physical_commands_sent')==0,'NONZERO_OFFLINE_COMMANDS')
    return p,q


def verify_execution(q,caps):
    require(q.get('cleanup_completed') is True and q.get('error') is None and q.get('attempts')==q.get('verified')==caps and q.get('physical_commands_sent')==sum(caps.values()),'UNVERIFIED_EXECUTION')
    actions=q.get('actions',[]);require(len(actions)==sum(caps.values()) and all(a.get('action')=='FORWARD' and a.get('result')=='PASS' for a in actions),'INVALID_ACTIONS')
    require(all(sum(a.get('robot_id')==r for a in actions)==caps[r] for r in RIDS),'INVALID_ACTION_COUNTS')
    remote=q.get('remote_final',{});require(remote.get('trial_completed') is True and remote.get('completed_pulses')==remote.get('physical_move_attempts')==caps['1'],'REMOTE_COMPLETION_INVALID')


def check():
    assert select_caps(lambda c:{'counts':c})[0]=={'0':5,'1':5}
    assert select_caps(lambda c:{'counts':{'0':min(3,c['0']),'1':0}})[0]=={'0':3,'1':0}
    assert select_caps(lambda c:{'counts':{'0':min(3,c['0']),'1':min(2,c['1'])}},True)[0]=={'0':2,'1':2}
    assert select_caps(lambda c:{'counts':{'0':0,'1':0}})[0] is None
    assert select_caps(lambda c:{'counts':{'0':min(2,c['0']),'1':0}},True)[0] is None
    for invalid in ({'0':6,'1':0},{'0':-1,'1':0},{'0':True,'1':0}):
        try:select_caps(lambda c:{'counts':invalid})
        except RuntimeError:pass
        else:raise AssertionError('INVALID_COUNTS_ACCEPTED')
    q=dict(cleanup_completed=True,error=None,attempts={'0':1,'1':0},verified={'0':1,'1':0},physical_commands_sent=1,actions=[dict(robot_id='0',action='FORWARD',result='PASS')],remote_final=dict(trial_completed=True,completed_pulses=0,physical_move_attempts=0))
    verify_execution(q,{'0':1,'1':0})
    for bad in ({**q,'cleanup_completed':False},{**q,'physical_commands_sent':2},{**q,'verified':{'0':0,'1':0}}):
        try:verify_execution(bad,{'0':1,'1':0})
        except RuntimeError:pass
        else:raise AssertionError('INVALID_EXECUTION_ACCEPTED')
    print('LONG MISSION CONTRACTS: 12/12 PASS (synthetic only)',flush=True)


ORIGINAL_LONG_SHA='c7c9577fc69026c13a9d32ee5f0c6922143922137f3fe1fa7a1567f48a1d2391'

def resume_state(q, read_record):
    require(q.get('experiment')=='EXP66V_LONG_SEGMENTED_DEMO' and q.get('script_sha256')==ORIGINAL_LONG_SHA,'WRONG_CHECKPOINT_SOURCE')
    require(q.get('result')=='STOPPED_NO_RETRY' and q.get('error')=="RuntimeError('EXPECTED_ONE_NEW_REPORT:r2:execute:0:RC=1')",'CHECKPOINT_NOT_ELIGIBLE')
    require(q.get('verified_totals')=={'0':1,'1':1} and q.get('navigation_authorized') is False and q.get('mission_goal_verified') is False,'CHECKPOINT_COUNTERS')
    records=q.get('segments',[])
    expected=[('pre','preflight','OBSERVED_DYNAMIC_SCENE'),('r1','preview','PREVIEW_BOTH_ADMISSIBLE'),('r1','execute','DUAL_SEGMENT_VERIFIED'),('pre','preflight','OBSERVED_DYNAMIC_SCENE'),('r2','preview','PREVIEW_CAP_ADMISSIBLE')]
    require([(x.get('stage'),x.get('mode'),x.get('result')) for x in records]==expected,'CHECKPOINT_SEQUENCE_INVALID')
    vals=[read_record(x) for x in records]
    for x,v in zip(records,vals):
        require(x.get('returncode')==0 and v.get('result')==x['result'] and v.get('navigation_authorized') is False,'CHECKPOINT_RECORD_INVALID')
        if x['mode']!='execute':require(v.get('physical_commands_sent')==0,'OFFLINE_RECORD_INVALID')
    ep=Path(records[2]['path']);r1=vals[2]
    require(str(ep)==q.get('last_verified_report') and records[2]['sha256']==q.get('last_verified_sha256'),'CHECKPOINT_R1_LINK_INVALID')
    require(r1.get('script_sha256')==HASHES['r1'] and r1.get('source_sha256')==records[0]['sha256'],'R1_SOURCE_INVALID')
    verify_execution(r1,{'0':1,'1':1})
    require(vals[4].get('source_sha256')==records[3]['sha256'] and vals[4].get('script_sha256')==HASHES['r2'],'R2_PREVIEW_SOURCE_INVALID')
    return ep,r1


def load_resume(path,sha):
    path=path.resolve();require(path.parent.parent==E.resolve() and path.name=='summary.json' and path.parent.name.startswith('exp64_exp66v_long_demo_'),'INVALID_CHECKPOINT_PATH')
    require(digest(path)==sha,'CHECKPOINT_HASH_MISMATCH')
    def read_record(x):
        p=Path(x['path']).resolve();require(p.parent.parent==E.resolve() and p.name=='summary.json','INVALID_RECORD_PATH')
        require(digest(p)==x['sha256'],'RECORD_HASH_MISMATCH');return load(p)
    q=load(path);ep,r1=resume_state(q,read_record)
    # Reject newer execution reports, even failed ones. The operator must also
    # confirm no undocumented motion since the cancelled pre-dispatch review.
    stamp=ep.parent.name.split('_execute_',1)[1]
    for stage in ('r1','r2','r21'):
        for p in E.glob(PREFIX[stage]+'execute_*/summary.json'):
            require(p.parent.name.split('_execute_',1)[1]<=stamp,'NEWER_EXECUTION_REPORT_EXISTS')
    require(input('Only resume the reviewed R2 cancellation BEFORE motion. Both robots stationary, motor supplies OFF, server stopped, no motion since R1, objects/camera unchanged. Type RESUME STOPPED DEMO: ')=='RESUME STOPPED DEMO','RESUME_CANCELLED')
    return q,ep


def mission(resume=None, resume_sha=None):
    for k in NAMES:require(digest(S/NAMES[k])==HASHES[k],'SOURCE_CHANGED:'+k)
    require(digest(BENCH)==BSHA,'BENCH_CHANGED')
    import run_exp66v_r2_1_coordinator_v422 as r
    require(Path(r.__file__).resolve()==(S/NAMES['r21']).resolve(),'WRONG_MODULE')
    if resume:
        prior,checkpoint_r1=load_resume(resume,resume_sha)
    else:
        require(input('NEW recording only. Initial positions restored; motors OFF; prior evidence preserved. Type NEW LONG DEMO: ')=='NEW LONG DEMO','CANCELLED')
    out=E/('exp64_exp66v_long_demo_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'));out.mkdir(mode=0o700)
    report=dict(experiment='EXP66V_LONG_SEGMENTED_DEMO',result='FAIL',error=None,segments=[],verified_totals=dict.fromkeys(RIDS,0),last_verified_report=None,navigation_authorized=False,mission_goal_verified=False,continuous_single_session=False,script_sha256=digest(__file__))
    r1path=previous=None
    start=0
    if resume:
        r1path=previous=checkpoint_r1
        start=1
        report.update(segments=list(prior['segments']),verified_totals=dict(prior['verified_totals']),last_verified_report=str(previous),last_verified_sha256=digest(previous),resumed_from=str(resume.resolve()),resumed_from_sha256=resume_sha)
    def save():
        p=out/'summary.json';tmp=out/'summary.tmp';tmp.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n');tmp.replace(p)
        return p
    save()
    try:
        for i in range(start,8):
            stage='r1' if i==0 else 'r2' if i==1 else 'r21'
            print('\nSEGMENT',i+1,'TOTALS:',report['verified_totals'],flush=True)
            print('Keep positions since last segment. Both robots stationary, motor supplies OFF, physical server stopped; keep camera and objects fixed.',flush=True)
            p,pre=run_report('pre','preflight',[],'OBSERVED_DYNAMIC_SCENE',report['segments'])
            args=['--session',str(p.parent),'--sha256',digest(p)]
            ctx=r.load_context(SimpleNamespace(session=p.parent,sha256=digest(p)))
            _,_,scene,_,_,model,sup,s0,scales,action=ctx
            if previous:
                require(r.pose_close(load(previous)['final_observation']['robots'],scene['poses']),'PREVIOUS_POSE_MISMATCH')
            if stage=='r1':caps={'0':1,'1':1};extra=[];maximum=1;expected='PREVIEW_BOTH_ADMISSIBLE'
            else:
                caps,q=select_caps(lambda c:r.preview(model,sup,s0,scales,action,scene['poses'],c),stage=='r2')
                if caps is None:
                    report['result']='CONSERVATIVE_STOP_NO_ADMISSIBLE_SEGMENT';report['last_preview']=q;report['last_preflight']=str(p);break
                maximum=max(caps.values()) if stage=='r2' else max(1,caps['1'])
                extra=['--max-pulses',str(maximum)]
                if stage=='r21':extra+=pair('r1',r1path)+pair('previous',previous)+['--cap-0',str(caps['0']),'--cap-1',str(caps['1'])]
                expected='PREVIEW_CAP_ADMISSIBLE'
            review,q=run_report(stage,'preview',args+extra,expected,report['segments'])
            require(q.get('source_sha256')==digest(p) and q.get('script_sha256')==HASHES[stage],'PREVIEW_SOURCE_MISMATCH')
            print('REVIEW:',q['review']['path'],'CAPS:',caps,flush=True)
            print('Review ALL five original images in',p.parent,'and unresolved detections. Check actual >=10 cm corridor throughout including stop, no people/animals, independent motor cutoffs, battery protection, USB-C disconnected, no other controllers. Abort if unsafe or any change.',flush=True)
            require(input('Type REVIEW COMPLETE only if all conditions are met: ')=='REVIEW COMPLETE','CANCELLED')
            print('PI4: start original server in its own terminal: python3 scripts/run_exp66l_server_v422.py --execute --max-pulses',maximum,flush=True)
            print('PI4 confirmation: SUPERVISED EXP66L',maximum,flush=True)
            require(input('After server READY and tunnel verified, type SERVER READY: ')=='SERVER READY','CANCELLED')
            execargs=args+extra+pair('review',review)+['--bench-report',str(BENCH),'--bench-sha256',BSHA]
            if stage=='r2':execargs+=pair('r1',r1path)
            ep,q=run_report(stage,'execute',execargs,PASS[stage],report['segments'])
            require(q.get('source_sha256')==digest(p) and q.get('script_sha256')==HASHES[stage],'EXECUTION_SOURCE_MISMATCH')
            verify_execution(q,caps)
            if i==0:r1path=ep
            previous=ep;report['last_verified_report']=str(ep);report['last_verified_sha256']=digest(ep)
            for rid in RIDS:report['verified_totals'][rid]+=caps[rid]
            save();print('VERIFIED TOTALS:',report['verified_totals'],flush=True)
            print('Confirm both robots stationary, cut motor power, ensure server exited.',flush=True)
            require(input('Type BOTH STOPPED to proceed, or any other text to end: ')=='BOTH STOPPED','OPERATOR_ENDED')
        else:report['result']='SEGMENT_LIMIT_REACHED'
    except BaseException as e:
        report['result']='STOPPED_NO_RETRY';report['error']=repr(e)
    finally:
        p=save();print('RESULT:',report['result'],'TOTALS:',report['verified_totals'],'ERROR:',report['error'],'REPORT:',p,'SHA256:',digest(p),flush=True)
        print('CUT BOTH MOTOR POWERS; VERIFY STOP. No automatic retry. Goal not certified.',flush=True)
    return int(report['result']=='STOPPED_NO_RETRY')


def resume_check():
    from copy import deepcopy
    seq=[('pre','preflight','OBSERVED_DYNAMIC_SCENE'),('r1','preview','PREVIEW_BOTH_ADMISSIBLE'),('r1','execute','DUAL_SEGMENT_VERIFIED'),('pre','preflight','OBSERVED_DYNAMIC_SCENE'),('r2','preview','PREVIEW_CAP_ADMISSIBLE')]
    records=[dict(stage=a,mode=b,result=c,path=f'/test/{i}/summary.json',sha256=f'h{i}',returncode=0) for i,(a,b,c) in enumerate(seq)]
    vals=[dict(result=x['result'],navigation_authorized=False,physical_commands_sent=0) for x in records]
    caps={'0':1,'1':1}
    vals[2].update(script_sha256=HASHES['r1'],source_sha256='h0',cleanup_completed=True,error=None,attempts=caps,verified=caps,physical_commands_sent=2,actions=[dict(robot_id=r,action='FORWARD',result='PASS') for r in RIDS],remote_final=dict(trial_completed=True,completed_pulses=1,physical_move_attempts=1))
    vals[4].update(source_sha256='h3',script_sha256=HASHES['r2'])
    q=dict(experiment='EXP66V_LONG_SEGMENTED_DEMO',script_sha256=ORIGINAL_LONG_SHA,result='STOPPED_NO_RETRY',error="RuntimeError('EXPECTED_ONE_NEW_REPORT:r2:execute:0:RC=1')",verified_totals=caps,navigation_authorized=False,mission_goal_verified=False,segments=records,last_verified_report=records[2]['path'],last_verified_sha256='h2')
    reader=lambda x:vals[int(x['sha256'][1:])]
    assert resume_state(q,reader)[0]==Path(records[2]['path'])
    for key,value in [('script_sha256','bad'),('error','timeout'),('verified_totals',{'0':2,'1':1}),('last_verified_sha256','wrong'),('segments',records[:-1])]:
        bad=deepcopy(q);bad[key]=value
        try:resume_state(bad,reader)
        except RuntimeError:pass
        else:raise AssertionError('INVALID_RESUME_ACCEPTED:'+key)
    print('LONG RESUME CONTRACTS: 6/6 PASS (synthetic only)',flush=True)


def main():
    p=argparse.ArgumentParser(description=__doc__);g=p.add_mutually_exclusive_group(required=True);g.add_argument('--check',action='store_true');g.add_argument('--new-demo',action='store_true');g.add_argument('--resume',type=Path);p.add_argument('--resume-sha256');a=p.parse_args();check();resume_check()
    if a.resume:
        require(a.resume_sha256,'RESUME_HASH_REQUIRED');return mission(a.resume,a.resume_sha256)
    return mission() if a.new_demo else 0

if __name__=='__main__':raise SystemExit(main())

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


def mission():
    for k in NAMES:require(digest(S/NAMES[k])==HASHES[k],'SOURCE_CHANGED:'+k)
    require(digest(BENCH)==BSHA,'BENCH_CHANGED')
    import run_exp66v_r2_1_coordinator_v422 as r
    require(Path(r.__file__).resolve()==(S/NAMES['r21']).resolve(),'WRONG_MODULE')
    require(input('NEW recording only. Initial positions restored; motors OFF; prior evidence preserved. Type NEW LONG DEMO: ')=='NEW LONG DEMO','CANCELLED')
    out=E/('exp64_exp66v_long_demo_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'));out.mkdir(mode=0o700)
    report=dict(experiment='EXP66V_LONG_SEGMENTED_DEMO',result='FAIL',error=None,segments=[],verified_totals=dict.fromkeys(RIDS,0),last_verified_report=None,navigation_authorized=False,mission_goal_verified=False,continuous_single_session=False,script_sha256=digest(__file__))
    r1path=previous=None
    def save():
        p=out/'summary.json';tmp=out/'summary.tmp';tmp.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n');tmp.replace(p)
        return p
    save()
    try:
        for i in range(8):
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


def main():
    p=argparse.ArgumentParser(description=__doc__);g=p.add_mutually_exclusive_group(required=True);g.add_argument('--check',action='store_true');g.add_argument('--new-demo',action='store_true');a=p.parse_args();check()
    return mission() if a.new_demo else 0

if __name__=='__main__':raise SystemExit(main())

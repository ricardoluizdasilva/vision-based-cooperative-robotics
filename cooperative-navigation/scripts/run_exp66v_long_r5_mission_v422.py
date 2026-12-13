#!/usr/bin/env python3
"""Recoverable operator entry point for the approved, segmented forward-only PoC.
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



# Anchor from the actual terminal log of the interrupted current demonstration.
ANCHOR='exp64_exp66v_long_demo_20261213_190305_628682/summary.json'
ANCHOR_SHA='d11d2bf888a24f6d48f3e7a6cc6bbeb67b60d943b19f7a8b330ab0fe455dbb93'
R3_SHA='ba505898ca8e854d1b0244612851b6f3ba1c464f9f87474d1c8cbc9b2492ea6b'
R4_SHA='f84375d1b45566c19446dea33cc4299c3116b605b2612d2b3bdcd56aa4f6d718'
R4_CHECKPOINT='exp64_exp66v_long_demo_20261213_191357_908064/summary.json'
R4_CHECKPOINT_SHA='1906967432989e7b85fae035f677f405e749f939bc4bcfb4ccdad3f67f83bc53'
R4_STARTUP_STOP='exp64_exp66v_r2_1_execute_20261213_191738_899095/summary.json'
R4_STARTUP_STOP_SHA='8413427238ade5449f4015cd432e4531c4b3834622faa70b02e74f381e09a79c'
STARTUP_REASONS=("RuntimeError('CONNECT_CANCELLED')","RuntimeError('REMOTE_NOT_STOPPED')")
FIRST='exp64_exp66v_r1_execute_20261213_184419_408430/summary.json'
FIRST_SHA='072e0db7709d6946b7ac2752cf15dd0bf4494c35060f5d38dc0586b83261adac'
SECOND='exp64_exp66v_r2_execute_20261213_190426_886836/summary.json'
SECOND_SHA='455e8d29289e8d755865f1535cf9c626c115eba3cc29d0ccc85aaa19e8310c0d'
OLD_CANCEL='exp64_exp66v_r2_execute_20261213_185224_286521/summary.json'
OLD_STOP='exp64_exp66v_r2_execute_20261213_185917_750524/summary.json'
OLD_STOP_SHA='a40aab858ac3c56a1d5bb59a31171aa34d624f8e264b69209d19ebfd9b3b2425'
THIRD_CANCEL='exp64_exp66v_r2_1_execute_20261213_190921_596322/summary.json'
THIRD_CANCEL_SHA='a693ebc099f2687e8bbf1a6343f3411aed008dd696cbd5726da060364909c9bb'
EXPERIMENTS={'r1':'EXP66V_R1_SUPERVISED_DUAL_SEGMENT','r2':'EXP66V_R2_SUPERVISED_DUAL_SEGMENT','r21':'EXP66V_R2_1_SUPERVISED_INDEPENDENT_SEGMENT'}


def zero_startup(q,stage,reason="RuntimeError('CONNECT_CANCELLED')"):
    require(q.get('experiment')==EXPERIMENTS[stage] and q.get('script_sha256')==HASHES[stage],'CANCEL_SOURCE_INVALID')
    require(q.get('result')=='FAIL' and q.get('error')==reason,'UNRECOGNIZED_STARTUP_FAILURE')
    require(q.get('cleanup_completed') is False and q.get('navigation_authorized') is False and q.get('mission_goal_verified') is False,'CANCEL_STATE_INVALID')
    for key in ('attempts','verified'):
        v=q.get(key);require(v==dict.fromkeys(RIDS,0) and all(type(x) is int for x in v.values()),'NONZERO_OR_INVALID_COUNTERS')
    require(type(q.get('physical_commands_sent')) is int and q['physical_commands_sent']==0,'NONZERO_COMMANDS')
    require(all(q.get(k)==[] for k in ('rows','actions','blocks')) and all(k not in q for k in ('initial_observation','final_observation','remote_final')),'EXECUTION_EVIDENCE_EXISTS')


def verify_zero_startup(q,stage):
    # Only failures before any recorded acquisition or dispatch are eligible.
    # REMOTE_NOT_STOPPED is NOT proof of safe hardware: independent stop,
    # a new preflight and all original executor gates remain mandatory.
    reason=q.get('error')
    require(reason in STARTUP_REASONS,'UNRECOGNIZED_STARTUP_FAILURE')
    zero_startup(q,stage,reason)

def caps_for(stage,q):
    if stage=='r1':return dict.fromkeys(RIDS,1)
    if stage=='r2':
        n=q.get('maximum');require(type(n) is int and 1<=n<=5,'BAD_CAP');return dict.fromkeys(RIDS,n)
    c=q.get('caps');require(isinstance(c,dict) and set(c)==set(RIDS) and all(type(x) is int and 0<=x<=5 for x in c.values()) and sum(c.values())>0,'BAD_CAPS');return c


def checked_record(rec,base):
    stage,mode=rec['stage'],rec['mode']
    require(stage in NAMES and mode in (('preflight',) if stage=='pre' else ('preview','execute')),'INVALID_STAGE_MODE')
    p=Path(rec['path']).resolve();prefix=PREFIX[stage]+('' if stage=='pre' else mode+'_')
    require(p.parent.parent==base.resolve() and p.name=='summary.json' and p.parent.name.startswith(prefix),'BAD_RECORD_PATH')
    require(digest(p)==rec['sha256'],'RECORD_HASH_MISMATCH:'+str(p));q=load(p)
    require(q.get('result')==rec['result'] and q.get('navigation_authorized') is False,'BAD_RECORD_STATE')
    if mode!='execute':require(rec['returncode']==0 and q.get('physical_commands_sent')==0,'BAD_OFFLINE_RECORD')
    if stage!='pre':require(q.get('script_sha256')==HASHES[stage],'RECORD_SOURCE_CHANGED')
    return p,q


def scan_chain(records,base,first_hash=FIRST_SHA,second_hash=SECOND_SHA):
    # Validate report hashes, stage sequence, preflight/preview bindings and
    # every successful movement count. Never replay a failed motion.
    seen=set();success=[];failed=[];totals=dict.fromkeys(RIDS,0);pre=review=None
    for rec in records:
        p,q=checked_record(rec,base);stage,mode=rec['stage'],rec['mode']
        require(p not in seen,'DUPLICATE_RECORD');seen.add(p)
        if stage=='pre':
            require(q.get('result')=='OBSERVED_DYNAMIC_SCENE','BAD_PREFLIGHT');pre=rec;review=None;continue
        require(pre and q.get('source_sha256')==pre['sha256'],'PREFLIGHT_BINDING_INVALID')
        if mode=='preview':
            require(q.get('result')==('PREVIEW_BOTH_ADMISSIBLE' if stage=='r1' else 'PREVIEW_CAP_ADMISSIBLE'),'BAD_PREVIEW');review=rec;continue
        require(review and review['stage']==stage and q.get('review_sha256')==review['sha256'] and q.get('bench_sha256')==BSHA,'EXECUTION_BINDING_INVALID')
        require(q.get('experiment')==EXPERIMENTS[stage],'EXPERIMENT_INVALID')
        expected='r1' if not success else 'r2' if len(success)==1 else 'r21'
        require(stage==expected,'EXECUTION_STAGE_INVALID')
        if success:require(q.get('r1_sha256')==success[0][1],'R1_BINDING_INVALID')
        if stage=='r21':require(q.get('previous_sha256')==success[-1][1],'PREVIOUS_BINDING_INVALID')
        if q.get('result')=='FAIL':
            require(rec['returncode']!=0,'FAILED_RETURN_CODE_INVALID');verify_zero_startup(q,stage);failed.append(p);pre=review=None;continue
        require(q.get('result')==PASS[stage] and rec['returncode']==0,'UNVERIFIED_EXECUTION')
        caps=caps_for(stage,q);verify_execution(q,caps)
        if not success:require(rec['sha256']==first_hash,'FIRST_HASH_MISMATCH')
        if len(success)==1:require(rec['sha256']==second_hash,'SECOND_HASH_MISMATCH')
        if success:
            import math
            a=success[-1][2]['final_observation']['robots'];b=q['initial_observation']['robots']
            require(all(math.hypot(a[r]['x_cm']-b[r]['x_cm'],a[r]['y_cm']-b[r]['y_cm'])<=.3 and abs((a[r]['robot_heading_deg']-b[r]['robot_heading_deg']+180)%360-180)<=2 for r in RIDS),'POSE_CHAIN_INVALID')
        require(isinstance(q.get('final_observation',{}).get('robots'),dict),'FINAL_POSE_MISSING')
        success.append((p,rec['sha256'],q));pre=review=None
        for rid in RIDS:totals[rid]+=caps[rid]
    return success,failed,totals


def load_resume(path,sha):
    base=E.resolve();path=path.resolve();anchor=(base/ANCHOR).resolve()
    require(digest(anchor)==ANCHOR_SHA,'ANCHOR_CHANGED');original=load(anchor)
    require(original.get('script_sha256')==R3_SHA and original.get('result')=='STOPPED_NO_RETRY' and original.get('verified_totals')=={'0':6,'1':6},'ANCHOR_INVALID')
    require(path.parent.parent==base and path.parent.name.startswith('exp64_exp66v_long_demo_') and path.name=='summary.json' and digest(path)==sha,'CHECKPOINT_INVALID')
    q=load(path)
    require(q.get('experiment')=='EXP66V_LONG_SEGMENTED_DEMO' and q.get('result')=='STOPPED_NO_RETRY' and q.get('navigation_authorized') is False and q.get('mission_goal_verified') is False,'CHECKPOINT_NOT_ELIGIBLE')
    if path!=anchor:
        require(q.get('script_sha256') in (R4_SHA,digest(__file__)) and q.get('recovery_anchor_sha256')==ANCHOR_SHA and q['segments'][:len(original['segments'])]==original['segments'],'CHECKPOINT_LINEAGE_INVALID')
        if q.get('script_sha256')==R4_SHA:
            require(path==base/R4_CHECKPOINT and sha==R4_CHECKPOINT_SHA,'R4_CHECKPOINT_NOT_PINNED')
            require(digest(base/R4_STARTUP_STOP)==R4_STARTUP_STOP_SHA,'R4_STARTUP_STOP_HASH_MISMATCH')
    success,failed,totals=scan_chain(q['segments'],base,FIRST_SHA,SECOND_SHA)
    require(len(success)>=2 and len(success)<8 and success[0][0]==base/FIRST and success[1][0]==base/SECOND,'CHECKPOINT_SUCCESS_INVALID')
    require(totals==q['verified_totals'] and str(success[-1][0])==q['last_verified_report'] and success[-1][1]==q['last_verified_sha256'],'CHECKPOINT_COUNTERS_INVALID')
    # A resumed checkpoint is eligible only after an explicitly recorded
    # pre-connect cancellation or an intentional stop after a successful segment.
    if q.get('error')=="RuntimeError('OPERATOR_ENDED')":require(q['segments'][-1]['path']==str(success[-1][0]),'OPERATOR_END_NOT_AT_VERIFIED_SEGMENT')
    else:
        require(failed and q['segments'][-1]['path']==str(failed[-1]),'UNRECOGNIZED_CHECKPOINT_STOP')
        last=load(failed[-1]);stage=q['segments'][-1]['stage']
        verify_zero_startup(last,stage)
        require(q.get('error')==repr(RuntimeError(f"STOP:{stage}:execute:FAIL:{last['error']}")),'CHECKPOINT_ERROR_MISMATCH')
    require(base/THIRD_CANCEL in failed and digest(base/THIRD_CANCEL)==THIRD_CANCEL_SHA,'THIRD_CANCELLATION_MISSING')
    ack=original['acknowledged_cancelled_execution'];old=base/OLD_CANCEL;stop=base/OLD_STOP
    require(ack['path']==str(old) and digest(old)==ack['sha256'] and ack['second_startup_stop']['path']==str(stop) and digest(stop)==OLD_STOP_SHA,'EARLIER_CANCELLATION_BINDING_INVALID')
    zero_startup(load(old),'r2');zero_startup(load(stop),'r2',"RuntimeError('REMOTE_NOT_STOPPED')")
    for p in (old,stop):require(load(p).get('r1_sha256')==FIRST_SHA,'EARLIER_R1_BINDING_INVALID')
    known={x[0] for x in success}|set(failed)|{old,stop}
    stamp=success[0][0].parent.name.split('_execute_',1)[1]
    actual=set()
    for stage in ('r1','r2','r21'):
        for folder in base.glob(PREFIX[stage]+'execute_*'):
            if folder.name.split('_execute_',1)[1]>=stamp:
                p=folder/'summary.json';require(p.is_file(),'INCOMPLETE_EXECUTION:'+str(folder));actual.add(p.resolve())
    require(actual==known,'UNACCOUNTED_EXECUTION_REPORTS')
    print('VERIFIED CHECKPOINT:',success[-1][0],'TOTALS:',totals,flush=True)
    return q,success[0][0],success[-1][0],[dict(path=str(p),sha256=digest(p),cleanup_confirmed_by_report=False) for p in sorted(set(failed)|{old,stop})],len(success)


def current_checkpoint():
    anchor=E/ANCHOR;require(digest(anchor)==ANCHOR_SHA,'ANCHOR_CHANGED')
    folders=sorted(p for p in E.glob('exp64_exp66v_long_demo_*') if p.name>anchor.parent.name)
    require(all(p.is_dir() and (p/'summary.json').is_file() for p in folders),'INCOMPLETE_NEWER_DEMO')
    newer=[p/'summary.json' for p in folders]
    # Do not silently fall back to an old checkpoint if there is a newer one.
    return (newer[-1],digest(newer[-1])) if newer else (anchor,ANCHOR_SHA)


def recovery_checks():
    q=dict(experiment=EXPERIMENTS['r21'],script_sha256=HASHES['r21'],result='FAIL',error="RuntimeError('CONNECT_CANCELLED')",cleanup_completed=False,navigation_authorized=False,mission_goal_verified=False,attempts={'0':0,'1':0},verified={'0':0,'1':0},physical_commands_sent=0,rows=[],actions=[],blocks=[])
    zero_startup(q,'r21')
    for change in ({'physical_commands_sent':1},{'attempts':{'0':1,'1':0}},{'rows':[{}]},{'remote_final':{}},{'error':'TimeoutError()'},{'script_sha256':'invalid'},{'cleanup_completed':True},{'verified':{'0':False,'1':0}}):
        try:zero_startup(dict(q,**change),'r21')
        except RuntimeError:pass
        else:raise AssertionError('UNSAFE_RECOVERY_ACCEPTED')
    assert caps_for('r1',{})=={'0':1,'1':1};assert caps_for('r2',{'maximum':5})=={'0':5,'1':5};assert caps_for('r21',{'caps':{'0':3,'1':0}})=={'0':3,'1':0}
    print('LONG R4 RECOVERY GUARDS: 12/12 PASS (synthetic only)',flush=True)

def r5_checks():
    q=dict(experiment=EXPERIMENTS['r21'],script_sha256=HASHES['r21'],result='FAIL',error=STARTUP_REASONS[1],cleanup_completed=False,navigation_authorized=False,mission_goal_verified=False,attempts={'0':0,'1':0},verified={'0':0,'1':0},physical_commands_sent=0,rows=[],actions=[],blocks=[])
    verify_zero_startup(q,'r21')
    verify_zero_startup(dict(q,error=STARTUP_REASONS[0]),'r21')
    for delta in ({'attempts':{'0':1,'1':0}},{'verified':{'0':1,'1':0}},{'physical_commands_sent':1},{'rows':[{}]},{'actions':[{}]},{'initial_observation':{}},{'remote_final':{}},{'error':'TimeoutError()'},{'script_sha256':'invalid'},{'cleanup_completed':True}):
        try:verify_zero_startup(dict(q,**delta),'r21')
        except RuntimeError:pass
        else:raise AssertionError('UNSAFE_RECOVERY_ACCEPTED:'+str(delta))
    print('LONG R5 STARTUP RECOVERY: 12/12 PASS (synthetic only)',flush=True)

def mission(resume=None, resume_sha=None):
    for k in NAMES:require(digest(S/NAMES[k])==HASHES[k],'SOURCE_CHANGED:'+k)
    require(digest(BENCH)==BSHA,'BENCH_CHANGED')
    import run_exp66v_r2_1_coordinator_v422 as r
    require(Path(r.__file__).resolve()==(S/NAMES['r21']).resolve(),'WRONG_MODULE')
    if resume:
        prior,checkpoint_r1,previous_checkpoint,accepted,start=load_resume(resume,resume_sha)
        require(input("Confirm both robots stationary, motor supplies OFF, server stopped, no motion since last verified segment, scene unchanged; independently verify stop after failed cleanup. Type RESUME STOPPED DEMO: ").strip()=="RESUME STOPPED DEMO","RESUME_CANCELLED")
    else:
        require(input('NEW recording only. Initial positions restored; motors OFF; prior evidence preserved. Type NEW LONG DEMO: ').strip()=='NEW LONG DEMO','CANCELLED')
    out=E/('exp64_exp66v_long_demo_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'));out.mkdir(mode=0o700)
    report=dict(experiment='EXP66V_LONG_SEGMENTED_DEMO',result='FAIL',error=None,segments=[],verified_totals=dict.fromkeys(RIDS,0),last_verified_report=None,navigation_authorized=False,mission_goal_verified=False,continuous_single_session=False,script_sha256=digest(__file__))
    r1path=previous=None
    if not resume:start=0
    if resume:
        r1path=checkpoint_r1;previous=previous_checkpoint
        report.update(segments=list(prior['segments']),verified_totals=dict(prior['verified_totals']),last_verified_report=str(previous),last_verified_sha256=digest(previous),resumed_from=str(resume.resolve()),resumed_from_sha256=resume_sha,recovery_anchor_sha256=ANCHOR_SHA,acknowledged_cancelled_executions=accepted)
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
            # The physical child retains both original operator confirmations.
            # Start the server only at its CONNECT prompt, avoiding accept timeout.
            print('Do not start Pi4 yet. Review the images before the child safety confirmation.',flush=True)
            print('WHEN THE CHILD ASKS CONNECT, start Pi4 in its own terminal:',flush=True)
            print(f'python3 scripts/run_exp66l_server_v422.py --execute --max-pulses {maximum}',flush=True)
            print(f'Pi4 confirmation: SUPERVISED EXP66L {maximum}',flush=True)
            print(f'ATENCAO: LIMITE EXATO DO PI4 = {maximum}; nao use 5 por defeito.',flush=True)
            print(f'Check MAXIMUM PULSES: {maximum}, SERVER READY and existing SSH tunnel before CONNECT.',flush=True)
            print(f'Use o numero indicado na frase Pi4 EXP66L maximum {maximum} ready. Se o servidor tiver outro numero, nao ligue.',flush=True)
            print('Child confirmations (copy exactly, without leading/trailing spaces):',flush=True)
            print('REVIEWED CLEAR SEGMENT',flush=True)
            print(('SUPERVISED EXP66V R1 1' if stage=='r1' else f'SUPERVISED EXP66V R2 {maximum}' if stage=='r2' else f"SUPERVISED EXP66V R2.1 {caps['0']} {caps['1']}"),flush=True)
            print('CONNECT EXP66V '+{'r1':'R1','r2':'R2','r21':'R2.1'}[stage],flush=True)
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
            require(input('Type BOTH STOPPED to proceed, or any other text to end: ').strip()=='BOTH STOPPED','OPERATOR_ENDED')
        else:report['result']='SEGMENT_LIMIT_REACHED'
    except BaseException as e:
        report['result']='STOPPED_NO_RETRY';report['error']=repr(e)
    finally:
        p=save();print('RESULT:',report['result'],'TOTALS:',report['verified_totals'],'ERROR:',report['error'],'REPORT:',p,'SHA256:',digest(p),flush=True)
        print('CUT BOTH MOTOR POWERS; VERIFY STOP. No automatic retry. Goal not certified.',flush=True)
    return int(report['result']=='STOPPED_NO_RETRY')


def main():
    p=argparse.ArgumentParser(description=__doc__);g=p.add_mutually_exclusive_group(required=True);g.add_argument('--check',action='store_true');g.add_argument('--resume-current',action='store_true');a=p.parse_args();check();recovery_checks();r5_checks()
    if a.check:return 0
    return mission(*current_checkpoint())

if __name__=='__main__':raise SystemExit(main())

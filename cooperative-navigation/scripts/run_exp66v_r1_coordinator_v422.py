#!/usr/bin/env python3
"""EXP66V-R1: bounded dual-robot supervised forward integration.
Preview is offline; execution needs a NEW reviewed preflight, real stop checks,
unchanged scene and independently cleared physical corridor. Original physical
S0 is an additional gate, not replaced by the experimental R4.2 model.
No automatic retry, no rotations, no physical claim of full MVP success.
"""
import argparse
import copy
import hashlib
import json
import math
import time
import uuid
from contextlib import ExitStack
from datetime import datetime
from pathlib import Path
from types import SimpleNamespace

ROOT=Path(__file__).resolve().parents[1]
EVIDENCE=ROOT/'evidencias/seguranca/v422'
RIDS=('0','1')
HYP=('RAW_CONTACT_HYPOTHESIS','CORRECTED_CENTER_HYPOTHESIS')
TTL=500_000_000
RESERVE=50_000_000

def require(ok,reason):
    if not ok: raise RuntimeError(reason)

def digest(p): return hashlib.sha256(Path(p).read_bytes()).hexdigest()

def verified(p,sha):
    require(digest(p)==sha,'HASH_MISMATCH:'+str(p));return json.loads(Path(p).read_text())

def pose_close(a,b):
    return all(math.hypot(a[r]['x_cm']-b[r]['x_cm'],a[r]['y_cm']-b[r]['y_cm'])<=.3 and abs((a[r]['robot_heading_deg']-b[r]['robot_heading_deg']+180)%360-180)<=2. for r in RIDS)

def goal(sup,r,p):
    g=sup.gaps(r,p)
    return set(g)==set(HYP) and all(math.isfinite(x) and 15<=x<=20 for x in g.values())

def candidate(model,sup,s0,scales,action,poses,r):
    """Shared preview/live candidate, original S0 AND experimental staging gate."""
    if goal(sup,r,poses[r]): return None,'STAGING_GOAL'
    if not sup.static(poses)[0]:return None,'STAGING_STATIC'
    for name,scene in sup.scenes.items():
        q=s0.evaluate_static(poses,model.bodies,scene)
        if q['conservative_pass'] is not True or q['physical_motion_authorized'] is not False:return None,'PHYSICAL_S0_STATIC:'+name
    ends=[model.endpoint(r,poses[r],action,k) for k in (1.,scales[r])]
    if not all(all(math.isfinite(z[k]) for k in ('x_cm','y_cm','robot_heading_deg')) for z in ends):return None,'NONFINITE_ENDPOINT'
    before=sup.gaps(r,poses[r]); old=poses[r]
    for z in ends:
        dx,dy=z['x_cm']-old['x_cm'],z['y_cm']-old['y_cm']; h=math.radians(old['robot_heading_deg'])
        if not (80<=old['robot_heading_deg']<=100 and 80<=z['robot_heading_deg']<=100 and dy>0 and .3<=dx*math.cos(h)+dy*math.sin(h)<=2.5 and math.hypot(dx,dy)<=2.5 and abs(-dx*math.sin(h)+dy*math.cos(h))<=.75 and abs((z['robot_heading_deg']-old['robot_heading_deg']+180)%360-180)<=5):return None,'LEGACY_PHYSICAL_FORWARD_LIMIT'
        gs=sup.gaps(r,z)
        if set(gs)!=set(HYP) or min(gs.values())<15 or min(before[k]-gs[k] for k in HYP)<.2:return None,'STAGING_PROGRESS_OR_FLOOR'
    margin,reason=sup.sweep(r,poses,'FORWARD',ends)
    if margin is None or margin<.5:return None,'STAGING_SWEEP:'+reason
    c=dict(robot_id=r,action='FORWARD',candidate_accepted=True,physical_motion_authorized=False,navigation_authorized=False,predicted_pose=ends[0],amplified_pose=ends[1])
    for name,scene in sup.scenes.items():
        for z in ends:
            try:q=s0.evaluate_candidate(r,poses,dict(c,predicted_pose=z),model.bodies,scene)
            except RuntimeError as ex:
                if str(ex)=='INVALID_CANDIDATE_MOTION':return None,'PHYSICAL_S0_MOTION_LIMIT'
                raise
            if q['conservative_pass'] is not True or q['physical_motion_authorized'] is not False or q['conservative_margin_cm']<.5:return None,'PHYSICAL_S0_CANDIDATE:'+name
            margin=min(margin,q['conservative_margin_cm'])
    return dict(robot_id=r,action='FORWARD',endpoint=ends[0],amplified_endpoint=ends[1],margin_cm=margin),'ACCEPTED_DUAL_GATE'

class Segment:
    def __init__(self):self.attempts=dict.fromkeys(RIDS,0);self.verified=dict.fromkeys(RIDS,0);self.pending=None;self.fault=False
    def claim(self,r):
        require(r in RIDS and not self.fault and self.pending is None and self.attempts[r]==0,'SEGMENT_CLAIM_REJECTED')
        self.attempts[r]+=1;self.pending=r
    def confirm(self,r):
        require(not self.fault and self.pending==r and self.verified[r]==0,'SEGMENT_CONFIRMATION_REJECTED')
        self.verified[r]+=1;self.pending=None
    def abort(self):self.fault=True

def preview(model,sup,s0,scales,action,poses):
    poses=copy.deepcopy(poses); steps=[];blocked={}
    for r in RIDS:
        d,reason=candidate(model,sup,s0,scales,action,poses,r)
        if d is None:blocked[r]=reason;continue
        steps.append(d);poses[r].update(d['endpoint'])
    return dict(steps=steps,blocks=blocked,final_poses=poses,final_gaps_cm={r:sup.gaps(r,poses[r]) for r in RIDS})

def self_test():
    class Model:
        bodies={}
        def endpoint(self,r,p,a,k):return dict(p,y_cm=p['y_cm']+k)
    class Sup:
        scenes={k:{} for k in HYP}
        def static(self,p):return True,5.
        def gaps(self,r,p):return {k:40-p['y_cm'] for k in HYP}
        def sweep(self,*a):return 3.,'OK'
    class S0:
        def evaluate_static(self,*a):return dict(conservative_pass=True,physical_motion_authorized=False)
        def evaluate_candidate(self,*a):return dict(conservative_pass=True,physical_motion_authorized=False,conservative_margin_cm=2.)
    model,sup,s0=Model(),Sup(),S0(); scales={'0':1.1,'1':1.1}
    p={r:dict(x_cm=0.,y_cm=0.,robot_heading_deg=90.) for r in RIDS}
    q=preview(model,sup,s0,scales,'FORWARD',p);assert len(q['steps'])==2 and q['final_poses']['1']['y_cm']==1 and p['1']['y_cm']==0
    assert candidate(model,sup,s0,scales,'FORWARD',p,'0')[0]['margin_cm']==2
    assert pose_close(p,p);bad=copy.deepcopy(p);bad['1']['x_cm']=1;assert not pose_close(p,bad)
    bad=copy.deepcopy(p);bad['0']['robot_heading_deg']=60;assert candidate(model,sup,s0,scales,'FORWARD',bad,'0')[0] is None
    bad=copy.deepcopy(p);bad['0']['y_cm']=22;assert goal(sup,'0',bad['0']) and candidate(model,sup,s0,scales,'FORWARD',bad,'0')[0] is None
    s0.evaluate_candidate=lambda *a:dict(conservative_pass=False,physical_motion_authorized=False,conservative_margin_cm=0.)
    assert candidate(model,sup,s0,scales,'FORWARD',p,'0')[0] is None
    b=Segment();b.claim('0')
    try:b.claim('1')
    except RuntimeError:pass
    else:raise AssertionError('CONCURRENT_DISPATCH')
    b.confirm('0');b.claim('1');b.confirm('1');assert b.verified=={'0':1,'1':1}
    b=Segment();b.claim('0');b.abort()
    try:b.claim('0')
    except RuntimeError:pass
    else:raise AssertionError('RETRY_ACCEPTED')
    print('EXP66V-R1 CONTRACTS: PASS (10 synthetic checks, no hardware)',flush=True)

def load_context(a):
    import run_exp66u_catalog_plan_v422 as u
    import run_exp66u_r4_2_approach_v422 as r4
    import run_exp66l_r3_coordinator_v422 as r3
    from run_exp66j_offline import SCALES
    from src.navigation.incremental_controller import Action
    from src.navigation import conservative_supervisor_v422 as s0
    from rotation_envelope_exp66_r3_v422 import LIMITS
    session=a.session.resolve(); scene=u.read_scene(session,a.sha256)
    planner,base,_=r3.prepare_offline();model=planner.model
    sup=r4.ApproachSupervisor(model.bodies,scene['scenes'],s0,LIMITS,5.,HYP)
    return u,r3,scene,planner,base,model,sup,s0,SCALES,Action.FORWARD

def make_folder(label):
    p=EVIDENCE/('exp64_exp66v_r1_'+label+'_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'));p.mkdir(mode=0o700);return p

def publish(folder,report):
    path=folder/'summary.json';path.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n');print('RESULT:',report['result'],'REPORT:',path,'SHA256:',digest(path),flush=True)

def do_preview(a,ctx):
    u,r3,scene,planner,base,model,sup,s0,scales,action=ctx
    import run_exp66u_r5_common_goal_v422 as r5
    f=make_folder('preview'); q=preview(model,sup,s0,scales,action,scene['poses'])
    review=r5.make_review(a.session.resolve(),f,scene,u)
    report=dict(experiment='EXP66V_R1_DUAL_GATE_PREVIEW',result='PREVIEW_BOTH_ADMISSIBLE' if len(q['steps'])==2 else 'PREVIEW_PARTIAL_OR_BLOCKED',source_sha256=a.sha256,script_sha256=digest(__file__),catalog_sha256=scene['catalog_sha256'],preview=q,review=review,unresolved_counts=scene['unresolved_counts'],frame_audit=scene['frame_audit'],simulation_only=True,physical_commands_sent=0,navigation_authorized=False,mission_goal_verified=False)
    print('PREVIEW:',json.dumps(q),flush=True)
    print('REVIEW IMAGE:',review['path'],flush=True)
    for frame in scene['frame_audit']:
        print('UNRESOLVED FRAME',frame['frame_id'],[(o['class_name'],o['confidence'],o['contact_cm']) for o in frame['unresolved']],flush=True)
    publish(f,report);return 0 if len(q['steps'])==2 else 1

def execute(a,ctx):
    u,r3,scene,planner,base,model,sup,s0,scales,action=ctx
    import run_exp66s_coordinator_v422 as s
    import thymio_persistent_exp66s as persistent
    from src.navigation.physical_feedback_exp65f_v422 import verify_action_pair, verify_post_stop_stability
    from src.execution.cooperative_mission_transport_v421 import CooperativeTransport
    from src.execution.thymio_cooperative_telemetry_v421 import CooperativeTelemetryCapture
    from scripts.run_cooperative_physical_trial_v421 import thymio_stopped
    require(a.review_report and a.review_sha256 and a.bench_report and a.bench_sha256,'REVIEW_AND_BENCH_REQUIRED')
    review=verified(a.review_report,a.review_sha256)
    require(review['experiment']=='EXP66V_R1_DUAL_GATE_PREVIEW' and review['result']=='PREVIEW_BOTH_ADMISSIBLE' and review['source_sha256']==a.sha256 and review['script_sha256']==digest(__file__) and review['catalog_sha256']==scene['catalog_sha256'],'PREVIEW_MISMATCH')
    require(digest(review['review']['path'])==review['review']['sha256'],'REVIEW_IMAGE_CHANGED')
    s.verify_sources();bench=s.validate_bench(a.bench_report,a.bench_sha256)
    p=r3.prepare_live(planner,base);c=p['c'];old=p['old'];ipc=p['ipc']
    acq=u.load(a.session/'acquisition.json');stamp=acq['frames'][-1]['row']['sensor_timestamp_ns']
    # Same boot / recent preflight only. Operator confirms no scene changes.
    require(0<=c.clock()-stamp<=900_000_000_000,'PREFLIGHT_TOO_OLD_OR_WRONG_BOOT')
    print('FIRST INTEGRATED SUPERVISED SEGMENT ONLY. ONE FORWARD PER ROBOT, ORIGINAL S0 RETAINED. Review ALL five images and all unresolved detections; no unidentified physical obstacle may remain. Camera/markers/objects fixed since preflight; contained level arena; no persons or animals in movement area; independent immediate motor cutoffs; battery protection; Pi4 USB-C disconnected; no concurrent motor controllers; independently verified actual clear corridor >=10 cm from entire body to edges, obstacles, other robot and target throughout planned steps including stop. Abort if scene changes. No automatic retry.',flush=True)
    require(input('Type REVIEWED CLEAR SEGMENT: ')=='REVIEWED CLEAR SEGMENT','REVIEW_CANCELLED')
    require(input('Type SUPERVISED EXP66V R1 1: ')=='SUPERVISED EXP66V R1 1','EXECUTION_CANCELLED')
    f=make_folder('execute');budget=Segment();report=dict(experiment='EXP66V_R1_SUPERVISED_DUAL_SEGMENT',result='FAIL',error=None,source_sha256=a.sha256,review_sha256=a.review_sha256,bench_sha256=a.bench_sha256,script_sha256=digest(__file__),sources=p['sources'],rows=[],actions=[],blocks=[],attempts=budget.attempts,verified=budget.verified,physical_commands_sent=0,navigation_authorized=False,mission_goal_verified=False,continuous_bounds_certified=False,cleanup_completed=False)
    cam=r3.camera_class(p)(ipc,f,44,report)
    try:
        with ExitStack() as stack:
            stack.callback(cam.close);cam.start()
            transport=CooperativeTransport(port=r3.PORT);adapter=persistent.make_adapter(bench);capture=CooperativeTelemetryCapture()
            stack.callback(transport.close);stack.callback(capture.close);capture.install();stack.callback(adapter.close)
            status=adapter.connect();capture.bind_controller(adapter.controller)
            require(adapter.controller.firmware_source_sha==bench['firmware_source_sha'] and status['stopped'] is True and status['executor_loaded'] is True,'THYMIO_INITIAL_STATE_INVALID')
            thymio_stopped(adapter,capture)
            require(input('Pi4 EXP66L maximum 1 ready; type CONNECT EXP66V R1: ')=='CONNECT EXP66V R1','CONNECT_CANCELLED')
            deadline=c.clock()+175_000_000_000;transport.connect()
            with transport.lock:transport.stream=c.PhysicalStream(transport.stream)
            def health():transport.check_health();require(c.clock()<deadline,'MISSION_TIMEOUT')
            def both_stopped():
                health();res=transport.send('HEARTBEAT')
                require(res.get('experiment')==r3.EXPERIMENT and res.get('maximum_pulses')==1 and all(res.get(k) is True for k in ('healthy','disarmed','software_stopped')),'REMOTE_NOT_STOPPED')
                return thymio_stopped(adapter,capture)
            gate=SimpleNamespace(bodies=model.bodies,scenes=scene['scenes'])
            def read(cutoff):
                row=cam.read(cutoff,health);r3.static_r2(gate,row);require(sup.static(row['robots'])[0],'STAGING_STATIC_REJECTED');return row
            def pair(cutoff):
                x=read(cutoff);y=read(x['sensor_timestamp_ns']+c.PAIR_NS);verify_post_stop_stability(x,y);return x,y
            both_stopped();_,previous=pair(c.clock());require(pose_close(scene['poses'],previous['robots']),'POSE_CHANGED_AFTER_PREFLIGHT');report['initial_observation']=previous
            for rid in RIDS:
                both_stopped();row=read(c.clock());verify_post_stop_stability(previous,row)
                d,reason=candidate(model,sup,s0,scales,action,row['robots'],rid)
                if d is None:report['blocks'].append(dict(robot_id=rid,reason=reason));previous=row;continue
                if rid=='1':
                    expected,scheduled=old.phase(row['sensor_timestamp_ns'],c.clock())
                    while c.clock()<scheduled:health();time.sleep(min(max(0,(scheduled-c.clock())/1e9),.002))
                    health();start=c.clock();require(0<=start-scheduled<=old.PHASE_TOL,'CHALLENGE_SCHEDULE_MISSED')
                    grant=transport.send('CHALLENGE');received=c.clock();require(grant['ttl_ms']==500 and isinstance(grant['nonce'],str) and grant['nonce'],'INVALID_GRANT')
                    before=read(received);require(before['sensor_timestamp_ns']>received and abs(before['sensor_timestamp_ns']-expected)<old.PHASE_TOL,'EXPECTED_SENSOR_PHASE_MISSED')
                else:before=read(row['sensor_timestamp_ns'])
                verify_post_stop_stability(row,before)
                d,reason=candidate(model,sup,s0,scales,action,before['robots'],rid)
                # A pending challenge is never reused. Abort if fresh recheck fails.
                require(d is not None,'FRESH_DECISION_REJECTED:'+reason)
                health();require(adapter.status()['stopped'] is True,'THYMIO_STOP_NOT_CONFIRMED')
                sensor=before['sensor_timestamp_ns'];remaining=sensor+TTL-c.clock();require(RESERVE<=remaining<=TTL,'INSUFFICIENT_DISPATCH_RESERVE')
                motor=p['g'].ACTIONS[rid]['FORWARD'];require(motor==((100,100,500) if rid=='0' else (30,30,100)),'MOTOR_PROFILE_CHANGED')
                rec=dict(robot_id=rid,action='FORWARD',before=before,decision=d,result='PENDING');report['actions'].append(rec)
                if rid=='0':
                    budget.claim(rid);report['physical_commands_sent']+=1
                    remaining=sensor+TTL-c.clock();require(remaining>=RESERVE,'STALE_BEFORE_LOCAL_DISPATCH')
                    m=adapter.controller.impulso(100,100,.5,deadline=time.monotonic()+remaining/1e9)
                    require(m['ack_persisted'] is True and m['done_persisted'] is True and m['confirmation_method']=='PERSISTENT_FIRMWARE_STATE','THYMIO_UNCONFIRMED')
                    rec['movement']=m;cutoff=both_stopped()
                else:
                    rec['dispatch_timing']=c.validate_dispatch(sensor,c.clock(),start,received);budget.claim(rid);report['physical_commands_sent']+=1
                    action_start=c.clock();command_id=uuid.uuid4().hex
                    result=transport.send('ACTION',nonce=grant['nonce'],command_id=command_id,action='FORWARD',visual_session=before['session'],frame_id=before['frame_id'],perception_valid=True)
                    stop_ns=c.clock();rec['remote_response']=result
                    require(result['simulated'] is False and result['software_stopped'] is True and result['disarmed'] is True and result['command_id']==command_id and transport.physical_attempts==result['physical_move_attempts']==1,'REMOTE_ACTION_UNCONFIRMED')
                    rec['activation_reserve_ms']=c.activation_reserve(result);cutoff=stop_ns+c.SETTLE_NS
                    while c.clock()<cutoff:health();time.sleep(.01)
                x,y=pair(cutoff);rec.update(after1=x,after2=y,motion_metrics=verify_action_pair(before,x,y,rid,'FORWARD'))
                for after in (x,y):
                    gs=sup.gaps(rid,after['robots'][rid]);bs=sup.gaps(rid,before['robots'][rid])
                    require(min(gs.values())>=15 and min(bs[k]-gs[k] for k in HYP)>=.2,'POST_MOVE_PROGRESS_OR_FLOOR')
                if rid=='1':
                    health();c.validate_dispatch(y['sensor_timestamp_ns'],c.clock());v=transport.send('VERIFY',command_id=command_id,visual_session=y['session'],frame_id=y['frame_id'],visual_stop_verified=True);ack=c.clock();rec['verify_response']=v
                    require(v['completed_pulses']==1 and 0<=ack-y['sensor_timestamp_ns']<=TTL and 0<=ack-action_start<2_000_000_000,'VERIFY_WINDOW_OR_COUNTER_INVALID')
                both_stopped();budget.confirm(rid);rec['result']='PASS';previous=y
                print('VERIFIED:',rid,budget.verified,'GAPS:',sup.gaps(rid,y['robots'][rid]),flush=True)
            both_stopped();final=transport.send('COMPLETE');report['remote_final']=final
            require(final['trial_completed'] is True and final['completed_pulses']==final['physical_move_attempts']==budget.verified['1'],'REMOTE_COMPLETE_FAILED')
            report['final_observation']=previous;report['estimated_gaps_cm']={r:sup.gaps(r,previous['robots'][r]) for r in RIDS};cam.finish()
        report['cleanup_completed']=True;report['result']='DUAL_SEGMENT_VERIFIED' if all(budget.verified.values()) else 'PARTIAL_SAFE_STOP'
    except BaseException as ex:
        budget.abort();report['error']=repr(ex);print('CUT BOTH MOTOR POWERS; VERIFY STOP; NO AUTOMATIC RETRY',flush=True)
    publish(f,report);return 0 if report['result']=='DUAL_SEGMENT_VERIFIED' else 1

def main():
    ap=argparse.ArgumentParser(description=__doc__);mode=ap.add_mutually_exclusive_group(required=True)
    for m in ('check','preview','execute'):mode.add_argument('--'+m,action='store_true')
    ap.add_argument('--session',type=Path);ap.add_argument('--sha256');ap.add_argument('--review-report',type=Path);ap.add_argument('--review-sha256');ap.add_argument('--bench-report',type=Path);ap.add_argument('--bench-sha256')
    a=ap.parse_args();self_test()
    if a.check:return 0
    require(a.session and a.sha256,'SOURCE_REQUIRED');ctx=load_context(a)
    return do_preview(a,ctx) if a.preview else execute(a,ctx)

if __name__=='__main__':raise SystemExit(main())

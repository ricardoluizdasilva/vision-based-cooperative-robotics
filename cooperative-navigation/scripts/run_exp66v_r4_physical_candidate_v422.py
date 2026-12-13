#!/usr/bin/env python3
"""R4 candidate physical integration, intentionally release-locked.
This source is for review only. Use run_exp66v_r4_integration_v422.py for offline tests.
R2's S0, deadline, fresh frame, peer-stop, budgets and no replay are retained.
Remaining release work: actual rotation evidence, action-specific scene review,
server policy/driver tests, physical R1/R2 reports, and integration timing.
"""
import argparse
import copy
import math
import time
import uuid
from contextlib import ExitStack
from types import SimpleNamespace
from pathlib import Path
import run_exp66v_r2_coordinator_v422 as r2
from run_exp66v_r2_coordinator_v422 import (RIDS, HYP, TTL, RESERVE, FRAME_CAP, require,
    digest, verified, pose_close, goal, Segment, validate_r1, load_context, publish)
import run_exp66v_r3_rotation_plan_v422 as rotation_plan
import exp66v_r4_actions as core


def select_action(model,sup,s0,scales,enum,limits,poses,rid):
    # Forward preferred where admissible; a blocked forward may be corrected
    # by a turn which improves the worst heading error. This is a bounded
    # local selector, not a general obstacle-detour planner.
    d,reason=rotation_plan.candidate(r2,model,sup,s0,scales,enum,limits,poses,rid,'FORWARD')
    if d is not None:return d,reason
    if reason=='STAGING_GOAL':return None,reason
    def worst(p):return max(abs(rotation_plan.heading_error(p,scene[rotation_plan.ASSIGN[rid]]['measured_center_cm'])) for scene in sup.scenes.values())
    start=worst(poses[rid]);eligible=[]
    for label in ('TURN_LEFT','TURN_RIGHT'):
        q,_=rotation_plan.candidate(r2,model,sup,s0,scales,enum,limits,poses,rid,label)
        if q is not None:
            new=max(worst(q['endpoint']),worst(q['amplified_endpoint']))
            if new<start:eligible.append((new,-q['margin_cm'],label,q))
    return (min(eligible,key=lambda x:x[:3])[3],'ROTATION_MODEL_CANDIDATE') if eligible else (None,'NO_ADMISSIBLE_CORRECTION:'+reason)


def validate_rotation_bench(path,sha,persistent):
    q=verified(path,sha)
    require(q.get('experiment')=='EXP66V_R3_SUSPENDED_ROTATION_BENCH' and q.get('result')=='PASS' and q.get('error') is None and q.get('cleanup_completed') is True and q.get('arena_motion') is False and q.get('navigation_authorized') is False and q.get('attempts')==3,'ROTATION_BENCH_REQUIRED')
    require(q.get('controller_sha256')==digest(persistent.__file__) and q.get('legacy_sources')==persistent.legacy_fingerprints(),'ROTATION_BENCH_SOURCE_CHANGED')
    require(q.get('script_sha256')=='4584cc9aa8fd102d723f08adc5d9952d57dcf6d21f6aea0cd67d5f09712584b4' and isinstance(q.get('device_uuid'),str) and bool(q['device_uuid']),'ROTATION_BENCH_IDENTITY_INVALID')
    require([x['action'] for x in q['proofs']]==list(core.LABELS),'ROTATION_BENCH_ACTION_MISMATCH')
    for x in q['proofs']:core.persistent_proof(x['proof'],x['action'])
    return q

def make_folder(label):
    from datetime import datetime
    p=r2.EVIDENCE/('exp64_exp66v_r4_'+label+'_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    p.mkdir(mode=0o700);return p

def execute(a,ctx):
    # Deliberately blocked before imports, prompts, camera, serial or socket.
    raise RuntimeError("R4_PHYSICAL_RELEASE_BLOCKED")
    u,r3,scene,planner,base,model,sup,s0,scales,action=ctx
    import run_exp66s_coordinator_v422 as s
    import thymio_persistent_exp66v_r3_bench as persistent
    from src.navigation.incremental_controller import Action
    from rotation_envelope_exp66_r3_v422 import LIMITS
    from src.navigation.physical_feedback_exp65f_v422 import verify_action_pair, verify_post_stop_stability
    from src.execution.cooperative_mission_transport_v421 import CooperativeTransport
    from src.execution.thymio_cooperative_telemetry_v421 import CooperativeTelemetryCapture
    from scripts.run_cooperative_physical_trial_v421 import thymio_stopped
    require(a.review_report and a.review_sha256 and a.bench_report and a.bench_sha256 and a.r1_report and a.r1_sha256,'REVIEW_BENCH_AND_R1_REQUIRED')
    validate_r1(verified(a.r1_report,a.r1_sha256))
    # This R2 preview establishes the forward baseline only. A dedicated
    # action-specific R4 rotation review is required before physical release.
    review=verified(a.review_report,a.review_sha256)
    require(review['experiment']=='EXP66V_R2_DUAL_GATE_PREVIEW' and review.get('maximum')==a.max_pulses and review['result']=='PREVIEW_CAP_ADMISSIBLE' and review['preview']['counts']==dict.fromkeys(RIDS,a.max_pulses) and review['source_sha256']==a.sha256 and review['script_sha256']==digest(r2.__file__) and review['catalog_sha256']==scene['catalog_sha256'],'PREVIEW_MISMATCH')
    require(digest(review['review']['path'])==review['review']['sha256'],'REVIEW_IMAGE_CHANGED')
    s.verify_sources();bench=validate_rotation_bench(a.bench_report,a.bench_sha256,persistent)
    p=r3.prepare_live(planner,base);c=p['c'];old=p['old'];ipc=p['ipc']
    acq=u.load(a.session/'acquisition.json');stamp=acq['frames'][-1]['row']['sensor_timestamp_ns']
    # Same boot / recent preflight only. Operator confirms no scene changes.
    require(0<=c.clock()-stamp<=900_000_000_000,'PREFLIGHT_TOO_OLD_OR_WRONG_BOOT')
    print('BOUNDED INTEGRATED SUPERVISED SEGMENT. AT MOST FIVE REVIEWED ACTIONS PER ROBOT, ORIGINAL S0 RETAINED. Review ALL five images and all unresolved detections; no unidentified physical obstacle may remain. Camera/markers/objects fixed since preflight; contained level arena; no persons or animals in movement area; independent immediate motor cutoffs; battery protection; Pi4 USB-C disconnected; no concurrent motor controllers; independently verified actual clear corridor >=10 cm from entire body to edges, obstacles, other robot and target throughout planned steps including stop. Abort if scene changes. No automatic retry.',flush=True)
    require(input('Type REVIEWED CLEAR SEGMENT: ')=='REVIEWED CLEAR SEGMENT','REVIEW_CANCELLED')
    phrase=f'SUPERVISED EXP66V R4 {a.max_pulses}';require(input('Type '+phrase+': ')==phrase,'EXECUTION_CANCELLED')
    f=make_folder('execute');budget=Segment(a.max_pulses);report=dict(experiment='EXP66V_R4_SUPERVISED_DUAL_SEGMENT',maximum=a.max_pulses,r1_sha256=a.r1_sha256,result='FAIL',error=None,source_sha256=a.sha256,review_sha256=a.review_sha256,bench_sha256=a.bench_sha256,script_sha256=digest(__file__),sources=p['sources'],rows=[],actions=[],blocks=[],attempts=budget.attempts,verified=budget.verified,physical_commands_sent=0,navigation_authorized=False,mission_goal_verified=False,continuous_bounds_certified=False,cleanup_completed=False)
    cam=r3.camera_class(p)(ipc,f,44,report)
    try:
        with ExitStack() as stack:
            stack.callback(cam.close);cam.start()
            transport=CooperativeTransport(port=r3.PORT);adapter=persistent.make_adapter(bench);capture=CooperativeTelemetryCapture()
            stack.callback(transport.close);stack.callback(capture.close);capture.install();stack.callback(adapter.close)
            status=adapter.connect();capture.bind_controller(adapter.controller)
            require(adapter.controller.firmware_source_sha==bench['firmware_source_sha'] and status['stopped'] is True and status['executor_loaded'] is True,'THYMIO_INITIAL_STATE_INVALID')
            thymio_stopped(adapter,capture)
            require(input(f'Pi4 EXP66V R4 maximum {a.max_pulses} ready; type CONNECT EXP66V R4: ')=='CONNECT EXP66V R4','CONNECT_CANCELLED')
            deadline=c.clock()+175_000_000_000;transport.connect()
            with transport.lock:transport.stream=c.PhysicalStream(transport.stream)
            def health():transport.check_health();require(c.clock()<deadline,'MISSION_TIMEOUT')
            def both_stopped():
                health();res=transport.send('HEARTBEAT')
                require(res.get('experiment')=='EXP66V_R4_SUPERVISED_SEGMENT' and res.get('maximum_pulses')==a.max_pulses and all(res.get(k) is True for k in ('healthy','disarmed','software_stopped')),'REMOTE_NOT_STOPPED')
                return thymio_stopped(adapter,capture)
            gate=SimpleNamespace(bodies=model.bodies,scenes=scene['scenes'])
            def read(cutoff):
                row=cam.read(cutoff,health);r3.static_r2(gate,row);require(sup.static(row['robots'])[0],'STAGING_STATIC_REJECTED');return row
            def pair(cutoff):
                x=read(cutoff);y=read(x['sensor_timestamp_ns']+c.PAIR_NS);verify_post_stop_stability(x,y);return x,y
            both_stopped();_,previous=pair(c.clock());require(pose_close(scene['poses'],previous['robots']),'POSE_CHANGED_AFTER_PREFLIGHT');report['initial_observation']=previous
            for rid in budget.schedule():
                if cam.i+4>=FRAME_CAP:
                    report['blocks'].append(dict(reason='CAMERA_BUDGET_LIMIT'));break
                both_stopped();row=read(c.clock());verify_post_stop_stability(previous,row)
                d,reason=select_action(model,sup,s0,scales,Action,LIMITS,row['robots'],rid)
                label=d['action'] if d is not None else None
                if d is None:report['blocks'].append(dict(robot_id=rid,reason=reason));previous=row;continue
                if rid=='1':
                    expected,scheduled=old.phase(row['sensor_timestamp_ns'],c.clock())
                    while c.clock()<scheduled:health();time.sleep(min(max(0,(scheduled-c.clock())/1e9),.002))
                    health();start=c.clock();require(0<=start-scheduled<=old.PHASE_TOL,'CHALLENGE_SCHEDULE_MISSED')
                    grant=transport.send('CHALLENGE');received=c.clock();require(grant['ttl_ms']==500 and isinstance(grant['nonce'],str) and grant['nonce'],'INVALID_GRANT')
                    before=read(received);require(before['sensor_timestamp_ns']>received and abs(before['sensor_timestamp_ns']-expected)<old.PHASE_TOL,'EXPECTED_SENSOR_PHASE_MISSED')
                else:before=read(row['sensor_timestamp_ns'])
                verify_post_stop_stability(row,before)
                d,reason=rotation_plan.candidate(r2,model,sup,s0,scales,Action,LIMITS,before['robots'],rid,label)
                # A pending challenge is never reused. Abort if fresh recheck fails.
                require(d is not None,'FRESH_DECISION_REJECTED:'+reason)
                health();require(adapter.status()['stopped'] is True,'THYMIO_STOP_NOT_CONFIRMED')
                sensor=before['sensor_timestamp_ns'];remaining=sensor+TTL-c.clock();require(RESERVE<=remaining<=TTL,'INSUFFICIENT_DISPATCH_RESERVE')
                motor=p['g'].ACTIONS[rid][label];require(motor==core.profile(rid,label),'MOTOR_PROFILE_CHANGED')
                rec=dict(robot_id=rid,action=label,before=before,decision=d,result='PENDING');report['actions'].append(rec)
                if rid=='0':
                    budget.claim(rid);report['physical_commands_sent']+=1
                    remaining=sensor+TTL-c.clock();require(remaining>=RESERVE,'STALE_BEFORE_LOCAL_DISPATCH')
                    m=adapter.controller.impulso(motor[0],motor[1],motor[2]/1000,deadline=time.monotonic()+remaining/1e9)
                    core.persistent_proof(m,label)
                    rec['movement']=m;cutoff=both_stopped()
                else:
                    rec['dispatch_timing']=c.validate_dispatch(sensor,c.clock(),start,received);budget.claim(rid);report['physical_commands_sent']+=1
                    action_start=c.clock();command_id=uuid.uuid4().hex
                    result=transport.send('ACTION',nonce=grant['nonce'],command_id=command_id,action=label,visual_session=before['session'],frame_id=before['frame_id'],perception_valid=True)
                    stop_ns=c.clock();rec['remote_response']=result
                    require(result['simulated'] is False and result['software_stopped'] is True and result['disarmed'] is True and result['command_id']==command_id and transport.physical_attempts==result['physical_move_attempts']==budget.attempts['1'],'REMOTE_ACTION_UNCONFIRMED')
                    require(result.get('action')==label and result.get('motor_profile')==list(motor),'REMOTE_ACTION_BINDING_MISMATCH')
                    rec['activation_reserve_ms']=c.activation_reserve({**result,'physical_move_attempts':1});cutoff=stop_ns+c.SETTLE_NS
                    while c.clock()<cutoff:health();time.sleep(.01)
                x,y=pair(cutoff);rec.update(after1=x,after2=y,motion_metrics=verify_action_pair(before,x,y,rid,label))
                for after in (x,y):
                    core.motion_metrics(before['robots'],after['robots'],rid,label,LIMITS)
                    core.post_geometry(sup,s0,model,rid,label,before['robots'],after['robots'])
                if rid=='1':
                    health();c.validate_dispatch(y['sensor_timestamp_ns'],c.clock());v=transport.send('VERIFY',command_id=command_id,visual_session=y['session'],frame_id=y['frame_id'],visual_stop_verified=True);ack=c.clock();rec['verify_response']=v
                    require(v['completed_pulses']==budget.attempts['1'] and 0<=ack-y['sensor_timestamp_ns']<=TTL and 0<=ack-action_start<2_000_000_000,'VERIFY_WINDOW_OR_COUNTER_INVALID')
                both_stopped();budget.confirm(rid);rec['result']='PASS';previous=y
                print('VERIFIED:',rid,budget.verified,'GAPS:',sup.gaps(rid,y['robots'][rid]),flush=True)
            require(budget.pending is None and budget.attempts==budget.verified,'UNVERIFIED_SEGMENT_COMPLETION')
            both_stopped();final=transport.send('COMPLETE');report['remote_final']=final
            require(final['trial_completed'] is True and final['completed_pulses']==final['physical_move_attempts']==budget.verified['1'],'REMOTE_COMPLETE_FAILED')
            report['final_observation']=previous;report['estimated_gaps_cm']={r:sup.gaps(r,previous['robots'][r]) for r in RIDS};cam.finish()
        report['cleanup_completed']=True;report['result']='MULTIPULSE_CAP_VERIFIED' if all(v==a.max_pulses for v in budget.verified.values()) else 'PARTIAL_SAFE_STOP'
        report['staging_goals_estimated']={r:goal(sup,r,previous['robots'][r]) for r in RIDS}
    except BaseException as ex:
        budget.abort();report['result']='FAIL';report['error']=repr(ex);print('CUT BOTH MOTOR POWERS; VERIFY STOP; NO AUTOMATIC RETRY',flush=True)
    publish(f,report);return 0 if report['result']=='MULTIPULSE_CAP_VERIFIED' else 1

if __name__=='__main__':
    raise SystemExit('R4_PHYSICAL_RELEASE_BLOCKED: use run_exp66v_r4_integration_v422.py --check / --replay')

"""EXP66O: independent mission-level goals on the existing R3 dispatcher.

The original R3 camera, planner, preflight, execution checks and physical
limits are retained. Both goal statuses are refreshed from the SAME current
frame before choosing at most one action. No change to physical safety policy.
A physical segment can finish without the logical mission ending. Continuation
links verified reports without using the previous pose to authorize actuation.
Model goals are estimates, not physical goal verification.
"""
import argparse
import hashlib
import json
import time
import uuid
from contextlib import ExitStack
from datetime import datetime
from pathlib import Path

import run_exp66l_r3_coordinator_v422 as r3
import mission_scheduler_exp66o_v422 as scheduler
from mission_scheduler_exp66o_v422 import schedule_mission, mission_status
from run_exp66l_r3_coordinator_v422 import (
    require, digest, read_verified, find_initial_trial, camera_class,
    static_r2, live_poses, select, fresh_selection, bound_fresh_request,
    diagnosis, publish, EVIDENCE, ROOT, RIDS, TTL, PORT, EXPERIMENT, LIVE_LIMITS,
)

R3_SHA = '997ff08f128af9e5454c8cc9481e5258060669c189e287e1765fdfe5232b553e'
SCHEDULER_SHA = '315ea700752cb270efd488d4499357e48e67235153854641c8448ec1aa096259'

def verify_sources():
    require(digest(r3.__file__)==R3_SHA, 'R3_SOURCE_CHANGED')
    require(digest(scheduler.__file__)==SCHEDULER_SHA, 'O_SCHEDULER_SOURCE_CHANGED')


def report_folder(label):
    folder = EVIDENCE / ('exp64_exp66o_' + label + '_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    folder.mkdir(mode=0o700)
    return folder


def verified_segment(report):
    """Strictly require completed, acknowledged, visually verified segments."""
    require(report['experiment']==EXPERIMENT and report['mode']=='EXECUTE'
            and report['revision'] in ('R3','O1')
            and report['result'] in ('SEGMENT_VERIFIED','PARTIAL_SAFE_STOP')
            and report['error'] is None and report['cleanup_completed'] is True
            and report['navigation_authorized'] is False
            and report['mission_goal_verified'] is False,
            'PREVIOUS_SEGMENT_NOT_VERIFIED')
    require(report['script_sha256']==(R3_SHA if report['revision']=='R3' else digest(__file__)),
            'PREVIOUS_COORDINATOR_MISMATCH')
    if report['revision']=='O1':
        require(report['scheduler_sha256']==SCHEDULER_SHA and report['original_coordinator_sha256']==R3_SHA,
                'PREVIOUS_SCHEDULER_MISMATCH')
        require(report['mission_status'] in ('IN_PROGRESS_SEGMENT_LIMIT','PAUSED_NO_ADMISSIBLE_ACTION'),
                'PREVIOUS_MISSION_NOT_CONTINUABLE')
    counts=report['completed_pulses']
    require(set(counts)==set(RIDS) and all(type(v) is int and 0<=v<=5 for v in counts.values())
            and counts==report['physical_move_attempts'], 'PREVIOUS_MOTION_UNVERIFIED')
    remote=report['remote_final']
    require(remote['trial_completed'] is True and remote['completed_pulses']==counts['1']
            and remote['physical_move_attempts']==counts['1'], 'PREVIOUS_REMOTE_MISMATCH')
    verified=dict.fromkeys(RIDS,0)
    for a in report['actions']:
        require(a['result']=='PASS' and a['robot_id'] in RIDS,'PREVIOUS_ACTION_UNVERIFIED')
        verified[a['robot_id']]+=1
    require(verified==counts, 'PREVIOUS_ACTION_COUNT_MISMATCH')
    row=report['final_observation']
    require(row['feedback_checks_pass'] is True and row['experimental_geometry_pass'] is True
            and row['navigation_authorized'] is False and row['localization_valid'] is False,
            'PREVIOUS_FINAL_FRAME_INVALID')
    return counts,row


def continuation_from(path, sha, sources=None):
    if path is None:
        require(sha is None,'UNEXPECTED_PREVIOUS_SHA')
        return {'mission_id':uuid.uuid4().hex,'previous_segment':None,'previous_verified_pulses':dict.fromkeys(RIDS,0)},None
    require(sha is not None, 'PREVIOUS_REPORT_SHA_REQUIRED')
    report=read_verified(path,sha)
    counts,row=verified_segment(report)
    if sources is not None:
        require(report['sources']==sources,'PREVIOUS_SOURCE_MISMATCH')
    if report['revision']=='R3':
        mission_id='R3-'+sha[:24]
        totals=dict(counts)
    else:
        mission_id=report['mission_id'];totals=report['cumulative_verified_pulses']
        require(isinstance(mission_id,str) and bool(mission_id) and set(totals)==set(RIDS)
                and all(type(totals[r]) is int and totals[r]>=counts[r] for r in RIDS),
                'INVALID_MISSION_CONTINUITY')
        require(all(totals[r]==report['previous_verified_pulses'][r]+counts[r] for r in RIDS),
                'INVALID_CUMULATIVE_COUNT')
    return {'mission_id':mission_id,'previous_segment':{'path':str(path),'sha256':sha},
            'previous_verified_pulses':totals},row


def audit(planner, path, sha):
    continuation,row=continuation_from(path,sha)
    require(row is not None,'REPORT_REQUIRED')
    static_r2(planner.model,row)
    print('HISTORICAL FINAL OBSERVATION ONLY; NOT LIVE POSITION OR AUTHORIZATION')
    print('MISSION ID:',continuation['mission_id'])
    print('VERIFIED IN LINKED SEGMENTS:',continuation['previous_verified_pulses'])
    goals={}
    for rid in RIDS:
        kind,d=select(planner,row,rid,0,[])
        goals[rid]=kind=='GOAL'
        print('ROBOT:',rid,'STATUS:',kind,'NEXT:',d.get('proposed_action'),'REASON:',d['reason'])
    print('BOTH GOALS ESTIMATED:',all(goals.values()))
    print(json.dumps(diagnosis(planner,row),indent=2))
    print('PHYSICAL COMMANDS SENT: 0')
    return 0


def execute(p, pre, pre_sha, maximum, continuation):
    from run_exp66k_coordinator_v422 import Budget
    from src.navigation.physical_feedback_exp65f_v422 import verify_action_pair, verify_post_stop_stability
    from src.execution.cooperative_mission_transport_v421 import CooperativeTransport
    from src.execution.thymio_physical import ThymioPhysicalAdapter
    from src.execution.thymio_cooperative_telemetry_v421 import CooperativeTelemetryCapture
    from scripts.run_cooperative_physical_trial_v421 import thymio_stopped
    g,c,ipc,old,planner = p['g'],p['c'],p['ipc'],p['old'],p['planner']
    initial_trial=find_initial_trial(p) if maximum>1 else None
    require(maximum==1 or initial_trial is not None,'R3_VERIFIED_INITIAL_PULSE_REQUIRED_FOR_MULTI_PULSE')
    print('R3 experimental marker limits 6/12; fresh camera poses, no claimed independent current position measurement. Historical sampled checks used only as calibration evidence. Experimental supervised forward and Keyestudio right rotation only. No autonomous authorization. No automatic retry.')
    print('Required: physically contained level arena; no persons or animals in movement area; independent immediate motor power cutoffs; operator present outside movement area; video recording; battery protection; Pi4 USB-C disconnected; no concurrent motor controllers; fixed camera/markers/objects. Entire planned corridor must have independently measured unobstructed clearance of at least 10 cm from the entire moving body to rigid obstacles, other robot and arena edge, including the right rotation envelope; Keyestudio goal is an empty waypoint, not an unmodelled obstacle.')
    phrase='SUPERVISED EXP66L '+str(maximum)
    require(input('Type '+phrase+': ')==phrase,'OPERATOR_CANCELLED')
    folder=report_folder('execute'); budget=Budget(maximum)
    report=dict(experiment=EXPERIMENT,mode='EXECUTE',result='FAIL',error=None,rows=[],decisions=[],actions=[],blocks=[],
                sources=p['sources'],script_sha256=digest(__file__),preflight_sha256=pre_sha,
                revision='O1',maximum_pulses=maximum,initial_trial_evidence=initial_trial,
                mission_id=continuation['mission_id'],previous_segment=continuation['previous_segment'],
                previous_verified_pulses=continuation['previous_verified_pulses'],
                mission_status='NOT_COMPLETED',mission_history=[],scheduler_sha256=SCHEDULER_SHA,
                original_coordinator_sha256=R3_SHA,
                historical_calibration=p['historical_calibration'],independent_current_position_certified=False,
                physical_move_attempts=budget.attempts,completed_pulses=budget.completed,live_marker_limits=LIVE_LIMITS,
                navigation_authorized=False,mission_goal_verified=False,rotation_sweep_certified=False,
                uncertainty_bound_certified=False,physical_stopping_bound_certified=False,
                continuous_corridor_validated=False,cleanup_completed=False)
    cam=camera_class(p)(ipc,folder,44,report)
    terminal_stop=False
    try:
        with ExitStack() as stack:
            stack.callback(cam.close);cam.start()
            transport=CooperativeTransport(port=PORT);adapter=ThymioPhysicalAdapter();capture=CooperativeTelemetryCapture()
            def close_transport():
                if terminal_stop:
                    try:
                        if transport.stream is not None: transport.stream.close()
                    finally:
                        if transport.connection is not None: transport.connection.close()
                else: transport.close()
            stack.callback(close_transport);stack.callback(capture.close);capture.install();stack.callback(adapter.close)
            status=adapter.connect();capture.bind_controller(adapter.controller)
            require(status['stopped'] is True and status['executor_loaded'] is True,'THYMIO_INITIAL_STATE_INVALID')
            thymio_stopped(adapter,capture)
            require(input('Start EXP66L server with same maximum; type CONNECT EXP66L: ')=='CONNECT EXP66L','CONNECT_CANCELLED')
            deadline=c.clock()+175_000_000_000;transport.connect()
            with transport.lock:transport.stream=c.PhysicalStream(transport.stream)
            def health():transport.check_health();require(c.clock()<deadline,'MISSION_TIMEOUT')
            def both_stopped():
                health();res=transport.send('HEARTBEAT')
                require(res.get('experiment')==EXPERIMENT and res.get('maximum_pulses')==maximum,'WRONG_REMOTE_SERVER')
                require(all(res.get(k) is True for k in ('healthy','disarmed','software_stopped')),'REMOTE_NOT_STOPPED')
                t=thymio_stopped(adapter,capture);health();return t
            def read(cutoff):
                row=cam.read(cutoff,health);static_r2(planner.model,row);return row
            def pair(cutoff):
                a=read(cutoff);b=read(a['sensor_timestamp_ns']+c.PAIR_NS);verify_post_stop_stability(a,b);return a,b
            # Do not use prior robot positions as an execution reference.
            # Both current observations must pass static safety and stationarity;
            # all subsequent decisions are freshly computed on the new frames.
            both_stopped(); a,b=pair(c.clock())
            report['initial_observation']=b
            report['initial_poses']=live_poses(b)
            print('R3 EXECUTION CURRENT POSES:',json.dumps(report['initial_poses']),flush=True)
            previous=b
            def next_row():
                nonlocal previous
                row=read(c.clock());verify_post_stop_stability(previous,row);previous=row;return row
            def choose(row,rid,attempts):
                return select(planner,row,rid,attempts,report['decisions'])
            def stop_without_action(reason):
                nonlocal terminal_stop
                require(budget.pending is None and budget.attempts==budget.completed,'UNVERIFIED_ACTION')
                report['blocks'].append({'reason':reason})
                transport.shutdown.set()
                if transport.thread is not None:
                    transport.thread.join(timeout=1);require(not transport.thread.is_alive(),'HEARTBEAT_SHUTDOWN_TIMEOUT')
                require(transport.fault is None,'TRANSPORT_FAULT')
                ack=transport.send('STOP');require(ack['revoked'] is True,'STOP_UNCONFIRMED')
                require(ack['completed_pulses']==budget.completed['1']==ack['physical_move_attempts'],'REMOTE_STOP_COUNTER_MISMATCH')
                terminal_stop=True;report['remote_stop']=ack
            def dispatch(row,rid,d,budget):
                nonlocal previous
                rec=dict(robot_id=rid,action=d['proposed_action'],planning=row,planning_decision=d,result='PENDING');report['actions'].append(rec)
                if rid=='1':
                    expected,scheduled=old.phase(row['sensor_timestamp_ns'],c.clock())
                    while c.clock()<scheduled:health();time.sleep(min(max(0,(scheduled-c.clock())/1e9),.002))
                    health();start=c.clock();require(0<=start-scheduled<=old.PHASE_TOL,'CHALLENGE_SCHEDULE_MISSED')
                    grant=transport.send('CHALLENGE');received=c.clock()
                    require(grant['ttl_ms']==500 and isinstance(grant['nonce'],str) and grant['nonce'],'INVALID_GRANT')
                    before=read(received);sensor=before['sensor_timestamp_ns']
                    require(sensor>received and abs(sensor-expected)<old.PHASE_TOL,'EXPECTED_SENSOR_PHASE_MISSED')
                    verify_post_stop_stability(row,before)
                    kind,d,proof,plan_ms=fresh_selection(p,before,rid,budget.attempts[rid],report['decisions'])
                else:
                    before=read(row['sensor_timestamp_ns']);sensor=before['sensor_timestamp_ns']
                    verify_post_stop_stability(row,before);kind,d,proof,plan_ms=fresh_selection(p,before,rid,budget.attempts[rid],report['decisions'])
                rec.update(before=before,decision=d,planner_ms=plan_ms)
                if kind!='ACTION':
                    rec['result']='NOT_EXECUTED';stop_without_action('FRESH_DECISION_REJECTED:'+d['reason']);return 'TERMINAL_STOP'
                health();require(adapter.status()['stopped'] is True,'THYMIO_STOP_NOT_CONFIRMED')
                req=bound_fresh_request(p,before,rid,d,proof);rec['execution_request']=req
                action=req['action'];rec['action']=action
                if rid=='0':
                    remaining=sensor+TTL-c.clock();require(remaining>=50_000_000,'INSUFFICIENT_DISPATCH_RESERVE');budget.claim(rid,action)
                    movement=adapter.controller.impulso(req['left'],req['right'],req['duration_ms']/1000,deadline=time.monotonic()+remaining/1e9)
                    require(movement['ack_received'] is True and movement['done_received'] is True,'THYMIO_EXECUTION_UNCONFIRMED')
                    done=capture.find_done(movement['sequence']);stop_ns=thymio_stopped(adapter,capture);health()
                    rec['execution']=dict(movement=movement,done_event=done,stop_ns=stop_ns);cutoff=max(stop_ns,both_stopped())
                else:
                    now=c.clock()
                    rec['timing_before_dispatch']=dict(frame_age_ms=(now-sensor)/1e6,
                        challenge_age_ms=(now-start)/1e6,remaining_ms=(start+TTL-now)/1e6,
                        challenge_rtt_ms=(received-start)/1e6,planner_ms=plan_ms)
                    print('R1 DISPATCH TIMING:',rec['timing_before_dispatch'],flush=True)
                    if start+TTL-now<c.MIN_DISPATCH_RESERVE:
                        rec['result']='NOT_EXECUTED';stop_without_action('INSUFFICIENT_AUTHORIZATION_RESERVE');return 'TERMINAL_STOP'
                    rec['dispatch_timing']=c.validate_dispatch(sensor,c.clock(),start,received);budget.claim(rid,action)
                    action_start=c.clock();command_id=uuid.uuid4().hex
                    result=transport.send('ACTION',nonce=grant['nonce'],command_id=command_id,action=action,visual_session=before['session'],frame_id=before['frame_id'],perception_valid=True)
                    stop_ns=c.clock();rec['execution']=dict(command_id=command_id,response=result,stop_ns=stop_ns)
                    require(result['simulated'] is False and result['software_stopped'] is True and result['disarmed'] is True and result['command_id']==command_id,'KEYESTUDIO_EXECUTION_UNCONFIRMED')
                    require(transport.physical_attempts==budget.attempts[rid]==result['physical_move_attempts'],'REMOTE_ATTEMPT_MISMATCH')
                    rec['activation_reserve_ms']=c.activation_reserve({**result,'physical_move_attempts':1})
                    cutoff=stop_ns+c.SETTLE_NS
                    while c.clock()<cutoff:health();time.sleep(.01)
                a,b=pair(cutoff);rec.update(after1=a,after2=b,motion_metrics=verify_action_pair(before,a,b,rid,action))
                if action=='FORWARD':
                    for after in (a,b):
                        require(planner.model.distance(rid,before['robots'][rid])-planner.model.distance(rid,after['robots'][rid])>=.2,'INSUFFICIENT_PROGRESS')
                if rid=='1':
                    health();c.validate_dispatch(b['sensor_timestamp_ns'],c.clock())
                    v=transport.send('VERIFY',command_id=command_id,visual_session=b['session'],frame_id=b['frame_id'],visual_stop_verified=True)
                    ack=c.clock();rec['verify_response']=v
                    require(v['completed_pulses']==budget.attempts[rid] and 0<=ack-b['sensor_timestamp_ns']<=TTL and 0<=ack-action_start<2_000_000_000,'VERIFY_WINDOW_OR_COUNTER_INVALID')
                both_stopped();budget.confirm(rid,action);rec['result']='PASS';previous=b
                print('VERIFIED:',rid,action,budget.completed,flush=True)
            state=schedule_mission(budget,next_row,choose,dispatch,report['blocks'],report['mission_history']);report['segment_state']=state
            if not terminal_stop:
                both_stopped();final=transport.send('COMPLETE');report['remote_final']=final
                require(final['trial_completed'] is True and final['completed_pulses']==budget.completed['1']==final['physical_move_attempts'] and final['mission_goal_verified'] is False,'REMOTE_COMPLETE_FAILED')
            report['final_observation']=previous;report['diagnosis']=diagnosis(planner,previous)
            report['estimated_goals']=dict(budget.goals)
            report['mission_status']=mission_status(state,terminal_stop)
            report['cumulative_verified_pulses']={r:continuation['previous_verified_pulses'][r]+budget.completed[r] for r in RIDS}
            cam.finish()
        report['cleanup_completed']=True
        report['result']='SEGMENT_VERIFIED' if state=='SEGMENT_COMPLETED' else 'PARTIAL_SAFE_STOP'
        print('MISSION STATUS:',report['mission_status'],flush=True)
        print('MISSION ID:',report['mission_id'],'CUMULATIVE VERIFIED:',report['cumulative_verified_pulses'],flush=True)
    except BaseException as exc:
        budget.abort();report['mission_status']='FAULT_REQUIRES_REVIEW';report['error']=repr(exc);print('CUT BOTH MOTOR POWERS; VERIFY STOP; NO AUTOMATIC RETRY',flush=True)
    return publish(p,folder,report)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    modes=parser.add_mutually_exclusive_group(required=True)
    modes.add_argument('--check',action='store_true')
    modes.add_argument('--audit',action='store_true')
    modes.add_argument('--execute',action='store_true')
    parser.add_argument('--max-pulses',type=int,choices=range(1,6),default=5)
    parser.add_argument('--preflight-report',type=Path)
    parser.add_argument('--preflight-sha256')
    parser.add_argument('--continue-report',type=Path)
    parser.add_argument('--continue-sha256')
    args=parser.parse_args()
    verify_sources()
    scheduler.self_test()
    if args.check:
        print('R3 SOURCE INTEGRITY: PASS; ORIGINAL PHYSICAL GATES UNCHANGED')
        return 0
    planner,base,_=r3.prepare_offline()
    if args.audit:
        return audit(planner,args.continue_report,args.continue_sha256)
    p=r3.prepare_live(planner,base)
    require(args.preflight_report is not None and args.preflight_sha256 is not None,'PREFLIGHT_REQUIRED')
    pre=r3.reviewed(p,args.preflight_report,args.preflight_sha256)
    continuity,_=continuation_from(args.continue_report,args.continue_sha256,p['sources'])
    print('MISSION ID:',continuity['mission_id'],'PREVIOUS VERIFIED:',continuity['previous_verified_pulses'])
    return execute(p,pre,args.preflight_sha256,args.max_pulses,continuity)

if __name__=='__main__':raise SystemExit(main())

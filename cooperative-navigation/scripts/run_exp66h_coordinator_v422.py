"""EXP66H generalized supervised coordinator, including localized rotation validation.

--check: historical replay, no hardware.
--preflight: new camera-only observations.
--validate-rotation: ONE planner-selected rotation of ONE robot, under independent
physical clearance/containment checks; gathers endpoint evidence, NOT certification.
--execute: full physical mission blocked until corridor/rotation evidence reviewed.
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

ROOT = Path(__file__).resolve().parents[1]
EVIDENCE = ROOT / 'evidencias/seguranca/v422'
RIDS = ('0', '1')
TTL = 500_000_000
LIVE_LIMITS = {'0': 6.0, '1': 8.0}
BASE = 'exp64_exp66g_20261213_084641_132793/summary.json'
BASE_SHA = '8c59351e229ce20aa583deaff8f2c0fbe11bbbd76235156003ff2e91c7b6ab6d'
SOURCE = {
    'scripts/run_exp66g_coordinator_candidate_v422.py': 'f0c9c3dea02c049a39d8192b12c0e64bd6abab02ae82560e272250bb23624995',
    'scripts/run_exp66g_forward_single_v422.py': '905b60fea8fcaf505bcacbcf0ab206633cacb039eb93bab2ecaf3ae69eb785ba',
    'scripts/planner_exp66_generalized_r3_v422.py': '4778a62c38af06bd7bc36ebcd360575f8f897b7192146303ab5c0a29e79f9f55',
    'scripts/rotation_envelope_exp66_r3_v422.py': '90162a4358eb12462ce1e06e9e0776887071a85987f6c5cade135b8424bb821a',
    'scripts/planner_exp66_hysteresis_v422.py': '3496e8665164a1d6cc087d54b1183ab6ff9420feb0994e23b3d9ca682c09e8f9',
    'scripts/producer_m4_extended_v422.py': '42d967d0a15853893ce41da059d3fe81211cf525e5e4c7a4009cde268f5648cd',
}
ROTATIONS = ('TURN_LEFT', 'TURN_RIGHT')


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def verified(path, sha):
    raw = Path(path).read_bytes()
    require(hashlib.sha256(raw).hexdigest() == sha, 'HASH_MISMATCH:'+str(path))
    return json.loads(raw)


def fresh_action(kind, decision, rid, validate, bind, sensor, now):
    """The fresh post-CHALLENGE decision is authoritative. The nonce is issued
    without an action, consumed once for the validated new frame/action.
    No preliminary decision can be sent after rejection. No retry.
    """
    if kind != 'ACTION':
        return None
    action = decision['proposed_action']
    return bind(validate(decision, rid, sensor, now), rid, action)


def schedule_segment(budget, next_row, choose, execute, log):
    """Generic scheduler; a blocked robot can remain stationary while the other
    progresses, only if next_row/choose independently pass global static checks.
    Stop if neither can progress. Execute callback must verify every action.
    """
    try:
        while True:
            if all(budget.goals.values()):
                return 'BOTH_ESTIMATED_GOALS_REACHED'
            if all(budget.goals[r] or budget.completed[r] >= budget.maximum for r in RIDS):
                return 'SEGMENT_COMPLETED'
            advanced = False
            for rid in RIDS:
                if budget.goals[rid] or budget.completed[rid] >= budget.maximum:
                    continue
                row = next_row()
                kind, d = choose(row, rid, budget.attempts[rid])
                if kind == 'GOAL':
                    budget.set_goal(rid)
                    advanced = True
                    continue
                if kind == 'BLOCKED':
                    log.append({'robot_id': rid, 'reason': d['reason'], 'frame_id': row['frame_id']})
                    continue
                require(kind == 'ACTION', 'INVALID_DECISION_KIND')
                expected = dict(budget.completed)
                expected[rid] += 1
                # The callback binds and claims the final fresh action, not the preliminary one.
                if execute(row, rid, d, budget) == 'TERMINAL_STOP':
                    require(budget.pending is None and budget.attempts == budget.completed, 'UNVERIFIED_ACTION')
                    return 'BLOCKED_SAFE_SEGMENT'
                require(budget.pending is None and budget.attempts == budget.completed == expected, 'UNVERIFIED_ACTION')
                advanced = True
            if not advanced:
                return 'BLOCKED_SAFE_SEGMENT'
    except BaseException:
        budget.abort()
        raise


def prepare():
    for name, sha in SOURCE.items():
        require(digest(ROOT/name) == sha, 'SOURCE_CHANGED:'+name)
    import run_exp66g_coordinator_candidate_v422 as g
    old, c, ipc, _, validate, Budget, _, old_sources = g.prepare()
    from planner_exp66_hysteresis_v422 import make_planner
    base = verified(EVIDENCE/BASE, BASE_SHA)
    require(base['experiment'] == 'EXP66G_FORWARD_SINGLE' and base['result'] == 'FAIL'
            and base['error'] == "RuntimeError('POST_CHALLENGE_DECISION_CHANGED')"
            and base['script_sha256'] == SOURCE['scripts/run_exp66g_forward_single_v422.py']
            and base['physical_move_attempts'] == base['completed_pulses'] == {'0': 1, '1': 0}
            and base['navigation_authorized'] is False, 'INVALID_PHYSICAL_PREFIX')
    require(len(base['rows']) == 7 and base['rows'][-1]['frame_id'] == 7, 'INVALID_BASE_FRAME')
    require(base['sources'] == old_sources, 'BASE_SOURCE_MISMATCH')
    good = [a for a in base['actions'] if a['result'] == 'PASS']
    require(len(good) == 1 and good[0]['robot_id'] == '0' and good[0]['action'] == 'FORWARD', 'UNVERIFIED_PHYSICAL_PREFIX')
    require(ipc.LIMITS == LIVE_LIMITS, 'LIVE_POLICY_CHANGED')
    for i in (6, 7):
        row = base['rows'][i-1]
        raw = json.loads((EVIDENCE/BASE).parent.joinpath(f'frame_{i:03}.json').read_text())['row']
        require(all(raw[k] == row[k] for k in ('session','frame_id','sensor_timestamp_ns','robots','experimental_geometry_pass','inside_arena')), 'FRAME_BINDING_MISMATCH')
        g.validate_row(row)
    integrated = verified(EVIDENCE/old.INTEGRATED, old.INTEGRATED_SHA)
    sources = {**old_sources, **SOURCE}
    require(all(sources[k] == v for k,v in old_sources.items()), 'SOURCE_BINDING_CONFLICT')
    return dict(g=g, old=old, c=c, ipc=ipc, validate=validate, Budget=Budget, base=base, integrated=integrated, make_planner=make_planner, sources=sources)


def new_planner(p, seed=True):
    return p['make_planner'](ROOT, p['integrated'], p['base']['rows'][-1] if seed else None)


def check(p):
    g, validate = p['g'], p['validate']
    from planner_exp66_hysteresis_v422 import AngularHysteresis
    h = AngularHysteresis()
    assert not h.update('1', -4.99475375379231)
    assert h.update('1', -5.022022327310765)
    assert h.update('1', -4.99475375379231)
    assert not h.update('1', -4.0)
    assert not h.update('0', 8.9)
    assert h.update('0', 9.1) and h.update('0', 8.9) and not h.update('0', 7.0)
    print('HYSTERESIS: BOTH ROBOTS PASS')
    planner = new_planner(p, seed=False)
    rows = p['base']['rows'][5:7]
    actual = []
    for row in rows:
        kind, d = g.select(planner, row, '1', 0, [])
        require(kind == 'ACTION', 'REPLAY_BLOCK:'+str(d['reason']))
        req = fresh_action(kind,d,'1',validate,g.bind,row['sensor_timestamp_ns'],row['sensor_timestamp_ns']+350_000_000)
        actual.append(req['action'])
        print('REPLAY FRAME:',row['frame_id'],'ACTION:',req['action'],'PASS; SYNTHETIC CLOCK')
    require(actual == ['FORWARD','TURN_RIGHT'], 'REPLAY_ACTION_CHANGE')
    require(planner.angular_hysteresis.active['1'], 'HYSTERESIS_NOT_LATCHED')
    # Reverse replay is deliberately synthetic ordering; same nearby error must retain correction.
    kind, d = g.select(planner, rows[0], '1', 0, [])
    require(kind=='ACTION' and d['proposed_action']=='TURN_RIGHT', 'HYSTERESIS_BAND_REGRESSION')
    print('HYSTERESIS FRAME 7 -> FRAME 6 (SYNTHETIC ORDER): TURN_RIGHT RETAINED')
    require(fresh_action('BLOCKED',{},'1',validate,g.bind,1,1) is None,'REJECTED_ACTION_ACCEPTED')
    print('POST-CHALLENGE FRESH DECISION AND REJECTION: PASS')
    scheduler_checks(p['Budget'])
    print('EXP66H CHECK: PASS; NO CAMERA, TCP OR MOTOR ACCESS')


def scheduler_checks(Budget):
    for first, second in (('0','1'),('1','0')):
        b=Budget(3); seen=[]; blocks=[]
        def choose(row,rid,attempts):
            if rid == first:
                return 'BLOCKED', {'reason':'SYNTHETIC_BLOCK'}
            return 'ACTION', {'proposed_action': ('TURN_LEFT','TURN_RIGHT','FORWARD')[attempts]}
        def execute(row,rid,d,budget):
            a=d['proposed_action']; budget.claim(rid,a); seen.append((rid,a));budget.confirm(rid,a)
        state=schedule_segment(b,lambda:{'frame_id':1},choose,execute,blocks)
        require(state=='BLOCKED_SAFE_SEGMENT' and b.completed[first]==0 and b.completed[second]==3 and len(seen)==3,'INDEPENDENT_BLOCK_TEST')
    b=Budget(1)
    require(schedule_segment(b,lambda:{'frame_id':1},lambda *args:('ACTION',{'proposed_action':'TURN_RIGHT'}),lambda *args:'TERMINAL_STOP',[])=='BLOCKED_SAFE_SEGMENT' and not any(b.attempts.values()),'TERMINAL_STOP_TEST')
    b=Budget(1)
    try:
        schedule_segment(b,lambda:{'frame_id':1},lambda *args:('ACTION',{'proposed_action':'FORWARD'}),lambda *args:None,[])
    except RuntimeError as exc:
        require(str(exc)=='UNVERIFIED_ACTION' and b.fault,'FAULT_NOT_LATCHED')
    else:
        raise AssertionError('UNVERIFIED_ACTION_ACCEPTED')
    print('INDEPENDENT BLOCK / TERMINAL STOP / FAULT SCHEDULER: 4/4 PASS (SYNTHETIC)')


def preflight(p):
    g,c,ipc=p['g'],p['c'],p['ipc']
    from src.navigation.physical_feedback_v421 import verify_stationary
    from src.navigation.physical_feedback_exp65f_v422 import verify_post_stop_stability
    planner=new_planner(p)
    require(input('Both motor supplies OFF; no physical server; fixed scene unchanged. Type READY: ')=='READY','OPERATOR_CONFIRMATION_DENIED')
    folder=EVIDENCE/('exp64_exp66h_preflight_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'));folder.mkdir(mode=0o700)
    report=dict(experiment='EXP66H_PREFLIGHT',result='FAIL',error=None,rows=[],decisions=[],requests=[],blocks=[],sources=p['sources'],baseline_sha256=BASE_SHA,script_sha256=digest(Path(__file__)),physical_commands_sent=0,navigation_authorized=False,cleanup_completed=False,rotation_sweep_certified=False,uncertainty_bound_certified=False,live_marker_limits=LIVE_LIMITS)
    cam=g.camera_class(c)(ipc,folder,4,report)
    try:
        with ExitStack() as stack:
            stack.callback(cam.close);cam.start()
            a=cam.read(c.clock());b=cam.read(a['sensor_timestamp_ns']+c.PAIR_NS)
            g.static(planner,a);g.static(planner,b);verify_post_stop_stability(a,b)
            verify_stationary(p['base']['rows'][-1],a);verify_stationary(p['base']['rows'][-1],b)
            for rid in RIDS:
                row=cam.read(c.clock());g.static(planner,row);verify_post_stop_stability(b,row);b=row
                kind,d=g.select(planner,row,rid,0,report['decisions'])
                if kind!='ACTION':
                    report['blocks'].append({'robot_id':rid,'kind':kind,'reason':d['reason']})
                    print('ROBOT:',rid,'|',kind,'|',d['reason'],flush=True)
                    continue
                req=fresh_action(kind,d,rid,p['validate'],g.bind,row['sensor_timestamp_ns'],c.clock())
                report['requests'].append(req)
                print('ROBOT:',rid,'ACTION:',req['action'],'RESERVE MS:',req['remaining_ms'],'PASS',flush=True)
            cam.finish()
        report['cleanup_completed']=True
        report['result']='PASS' if report['requests'] else 'BLOCKED'
    except BaseException as exc:
        report['error']=repr(exc)
    finally:
        path=folder/'summary.json';ipc.publish(path,report)
        print(json.dumps({k:v for k,v in report.items() if k not in ('rows','decisions','startup','sources')},indent=2))
        print('REPORT:',path,'SHA256:',digest(path))
    return int(report['result']!='PASS')


def reviewed(p, path, sha, rid):
    require(path is not None and sha is not None and rid in RIDS,'REVIEWED_PREFLIGHT_REQUIRED')
    path=path.resolve()
    require(path.name=='summary.json' and path.parent.parent==EVIDENCE.resolve() and path.parent.name.startswith('exp64_exp66h_preflight_'),'INVALID_PREFLIGHT_PATH')
    pre=verified(path,sha)
    require(pre['result']=='PASS' and pre['cleanup_completed'] is True and pre['error'] is None and pre['baseline_sha256']==BASE_SHA
            and pre['sources']==p['sources'] and pre['script_sha256']==digest(Path(__file__)) and pre['physical_commands_sent']==0
            and pre['navigation_authorized'] is False and len(pre['rows'])==4,'INVALID_PREFLIGHT')
    items=[x for x in pre['requests'] if x['robot_id']==rid]
    require(len(items)==1 and items[0]['action'] in ROTATIONS,'NO_REVIEWED_ROTATION_FOR_ROBOT:'+rid)
    return pre,items[0]['action']


def validate_rotation(p, pre, pre_sha, rid, reviewed_action):
    """One localized supervised validation impulse. No mission continuation."""
    g,c,ipc,old=p['g'],p['c'],p['ipc'],p['old']
    planner=new_planner(p)
    from src.navigation.physical_feedback_exp65f_v422 import verify_action_pair, verify_post_stop_stability
    from src.navigation.physical_feedback_v421 import verify_stationary
    from src.execution.cooperative_mission_transport_v421 import CooperativeTransport
    from src.execution.thymio_physical import ThymioPhysicalAdapter
    from src.execution.thymio_cooperative_telemetry_v421 import CooperativeTelemetryCapture
    from scripts.run_cooperative_physical_trial_v421 import thymio_stopped
    # Mandatory independent physical clearance check; NOT inferred from M4.
    print('VALIDATION ONLY. ONE impulse; no autonomous continuation or automatic retry.')
    print('Required: measured unobstructed >=10 cm gap from selected entire robot body to every rigid obstacle, other robot and arena boundary; level physically contained arena; no persons in movement area; independent immediate cutoffs; operator present outside movement area; high-frame-rate fixed video with scale; battery protection; Pi4 USB-C disconnected; no concurrent motor controllers; scene unchanged.')
    print('The 10 cm independent clearance is a trial condition, NOT a certified stopping or continuous motion bound.')
    phrase='VALIDATE EXP66H '+rid+' '+reviewed_action
    require(input('Type '+phrase+': ')==phrase,'OPERATOR_CONFIRMATION_DENIED')
    folder=EVIDENCE/('exp64_exp66h_rotation_validation_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'));folder.mkdir(mode=0o700)
    budget=p['Budget'](1)
    report=dict(experiment='EXP66H_LOCALIZED_ROTATION_VALIDATION',result='FAIL',error=None,rows=[],decisions=[],actions=[],blocks=[],sources=p['sources'],baseline_sha256=BASE_SHA,preflight_sha256=pre_sha,script_sha256=digest(Path(__file__)),selected_robot=rid,reviewed_action=reviewed_action,physical_move_attempts=budget.attempts,completed_pulses=budget.completed,navigation_authorized=False,mission_goal_verified=False,rotation_sweep_certified=False,uncertainty_bound_certified=False,physical_stopping_bound_certified=False,continuous_corridor_validated=False,independent_clearance_operator_confirmed=True,video_review_required=True,cleanup_completed=False,live_marker_limits=LIVE_LIMITS)
    cam=g.camera_class(c)(ipc,folder,6 if rid=='1' else 5,report)
    terminal_stop=False
    try:
        with ExitStack() as stack:
            stack.callback(cam.close);cam.start()
            transport=CooperativeTransport(port=18772);adapter=ThymioPhysicalAdapter();capture=CooperativeTelemetryCapture()
            def close_transport():
                if terminal_stop:
                    try:
                        if transport.stream is not None: transport.stream.close()
                    finally:
                        if transport.connection is not None: transport.connection.close()
                else:
                    transport.close()
            stack.callback(close_transport);stack.callback(capture.close);capture.install();stack.callback(adapter.close)
            status=adapter.connect();capture.bind_controller(adapter.controller)
            require(status['stopped'] is True and status['executor_loaded'] is True,'THYMIO_INITIAL_STATE_INVALID');thymio_stopped(adapter,capture)
            require(input('Start only EXP66H ROTATION VALIDATION server for robot '+rid+'. Type CONNECT EXP66H: ')=='CONNECT EXP66H','CONNECT_CANCELLED')
            deadline=c.clock()+175_000_000_000;transport.connect()
            with transport.lock:transport.stream=c.PhysicalStream(transport.stream)
            def health():transport.check_health();require(c.clock()<deadline,'MISSION_TIMEOUT')
            def both_stopped():
                health();res=transport.send('HEARTBEAT')
                require(res.get('experiment')=='EXP66H_ROTATION_VALIDATION' and res.get('maximum_pulses')==1 and res.get('selected_robot')==rid,'WRONG_REMOTE_SERVER')
                require(all(res.get(k) is True for k in ('healthy','disarmed','software_stopped')),'REMOTE_NOT_STOPPED')
                stop=thymio_stopped(adapter,capture);health();return stop
            def read(cutoff):
                row=cam.read(cutoff,health);g.static(planner,row);return row
            def pair(cutoff):
                a=read(cutoff);b=read(a['sensor_timestamp_ns']+c.PAIR_NS);verify_post_stop_stability(a,b);return a,b
            def stop_without_action(reason):
                nonlocal terminal_stop
                require(budget.pending is None and budget.attempts==budget.completed,'UNVERIFIED_ACTION')
                report['blocks'].append({'robot_id':rid,'reason':reason})
                # Stop the heartbeat before sending terminal STOP to avoid any command after revocation.
                transport.shutdown.set()
                if transport.thread is not None:
                    transport.thread.join(timeout=1)
                    require(not transport.thread.is_alive(),'HEARTBEAT_SHUTDOWN_TIMEOUT')
                require(transport.fault is None,'TRANSPORT_FAULT')
                ack=transport.send('STOP');require(ack['revoked'] is True,'STOP_UNCONFIRMED')
                terminal_stop=True;report['remote_stop']=ack
            both_stopped();a,b=pair(c.clock());verify_stationary(pre['rows'][-1],a);verify_stationary(pre['rows'][-1],b)
            row=read(c.clock());verify_post_stop_stability(b,row)
            kind,d=g.select(planner,row,rid,0,report['decisions'])
            if kind!='ACTION' or d.get('proposed_action')!=reviewed_action:
                stop_without_action('REVIEWED_ROTATION_NOT_CURRENTLY_SELECTED:'+str(d['reason']))
            else:
                rec=dict(robot_id=rid,action=reviewed_action,planning=row,planning_decision=d,result='PENDING');report['actions'].append(rec)
                if rid=='1':
                    expected,scheduled=old.phase(row['sensor_timestamp_ns'],c.clock())
                    while c.clock()<scheduled:health();time.sleep(min(max(0,(scheduled-c.clock())/1e9),.002))
                    health();start=c.clock();require(0<=start-scheduled<=old.PHASE_TOL,'CHALLENGE_SCHEDULE_MISSED')
                    grant=transport.send('CHALLENGE');received=c.clock();require(grant['ttl_ms']==500 and isinstance(grant['nonce'],str) and grant['nonce'],'INVALID_GRANT')
                    before=read(received);sensor=before['sensor_timestamp_ns'];rec['sync']=dict(expected_sensor_ns=expected,challenge_start_ns=start,challenge_ack_ns=received,sensor_ns=sensor,phase_error_ms=(sensor-expected)/1e6)
                    require(sensor>received and abs(sensor-expected)<old.PHASE_TOL,'EXPECTED_SENSOR_PHASE_MISSED');verify_post_stop_stability(row,before)
                    kind,d=g.select(planner,before,rid,0,report['decisions'])
                else:
                    before=row;sensor=before['sensor_timestamp_ns']
                rec.update(before=before,decision=d)
                # This validation is specifically for the reviewed rotation. The generic scheduler
                # may bind a different accepted action, but not within a one-action validation.
                if kind!='ACTION' or d.get('proposed_action')!=reviewed_action:
                    rec['result']='NOT_EXECUTED';stop_without_action('FRESH_ROTATION_REJECTED_OR_CHANGED:'+str(d['reason']))
                else:
                    health();require(adapter.status()['stopped'] is True,'THYMIO_STOP_NOT_CONFIRMED')
                    req=fresh_action(kind,d,rid,p['validate'],g.bind,sensor,c.clock());rec['execution_request']=req
                    action=req['action'];require(action==reviewed_action and action in ROTATIONS,'VALIDATION_ACTION_MISMATCH')
                    if rid=='0':
                        remaining=sensor+TTL-c.clock();require(remaining>=50_000_000,'INSUFFICIENT_DISPATCH_RESERVE');budget.claim(rid,action)
                        movement=adapter.controller.impulso(req['left'],req['right'],req['duration_ms']/1000,deadline=time.monotonic()+remaining/1e9)
                        require(movement['ack_received'] is True and movement['done_received'] is True,'THYMIO_EXECUTION_UNCONFIRMED')
                        done=capture.find_done(movement['sequence']);stop_ns=thymio_stopped(adapter,capture);health();rec['execution']=dict(movement=movement,done_event=done,stop_ns=stop_ns)
                        cutoff=max(stop_ns,both_stopped())
                    else:
                        rec['dispatch_timing']=c.validate_dispatch(sensor,c.clock(),start,received);budget.claim(rid,action);action_start=c.clock();command_id=uuid.uuid4().hex
                        result=transport.send('ACTION',nonce=grant['nonce'],command_id=command_id,action=action,visual_session=before['session'],frame_id=before['frame_id'],perception_valid=True)
                        stop_ns=c.clock();rec['execution']=dict(command_id=command_id,response=result,stop_ns=stop_ns)
                        require(result['simulated'] is False and result['software_stopped'] is True and result['disarmed'] is True and result['command_id']==command_id,'KEYESTUDIO_EXECUTION_UNCONFIRMED')
                        require(transport.physical_attempts==budget.attempts[rid]==result['physical_move_attempts']==1,'REMOTE_ATTEMPT_MISMATCH')
                        rec['activation_reserve_ms']=c.activation_reserve(result)
                        cutoff=stop_ns+c.SETTLE_NS
                        while c.clock()<cutoff:health();time.sleep(.01)
                    a,b=pair(cutoff);rec.update(after1=a,after2=b,motion_metrics=verify_action_pair(before,a,b,rid,action))
                    if rid=='1':
                        health();c.validate_dispatch(b['sensor_timestamp_ns'],c.clock());v=transport.send('VERIFY',command_id=command_id,visual_session=b['session'],frame_id=b['frame_id'],visual_stop_verified=True);ack=c.clock();rec['verify_response']=v
                        require(v['completed_pulses']==1 and 0<=ack-b['sensor_timestamp_ns']<=TTL and 0<=ack-action_start<2_000_000_000,'VERIFY_WINDOW_OR_COUNTER_INVALID')
                    both_stopped();budget.confirm(rid,action);rec['result']='PASS'
                    final=transport.send('COMPLETE');report['remote_final']=final
                    require(final['trial_completed'] is True and final['completed_pulses']==budget.completed['1']==final['physical_move_attempts'] and final['mission_goal_verified'] is False,'REMOTE_COMPLETE_FAILED')
            cam.finish()
        report['cleanup_completed']=True;report['result']='PREVENTIVE_STOP' if terminal_stop else 'PASS_ENDPOINTS_ONLY'
    except BaseException as exc:
        budget.abort();report['error']=repr(exc);print('CUT BOTH MOTOR POWERS; VERIFY STOP; NO AUTOMATIC RETRY',flush=True)
    finally:
        path=folder/'summary.json';ipc.publish(path,report)
        print(json.dumps({k:v for k,v in report.items() if k not in ('rows','decisions','actions','startup','sources')},indent=2))
        print('REPORT:',path,'SHA256:',digest(path))
    return int(report['result']=='FAIL')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    mode=parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--check',action='store_true');mode.add_argument('--preflight',action='store_true');mode.add_argument('--validate-rotation',action='store_true');mode.add_argument('--execute',action='store_true')
    parser.add_argument('--robot',choices=RIDS);parser.add_argument('--preflight-report',type=Path);parser.add_argument('--preflight-sha256')
    args=parser.parse_args()
    if args.execute:
        raise SystemExit('FULL PHYSICAL MISSION DISABLED: CORRIDOR AND ROTATION EVIDENCE REQUIRED')
    p=prepare()
    if args.check:check(p);return 0
    if args.preflight:return preflight(p)
    pre,action=reviewed(p,args.preflight_report,args.preflight_sha256,args.robot)
    return validate_rotation(p,pre,args.preflight_sha256,args.robot,action)

if __name__=='__main__':raise SystemExit(main())

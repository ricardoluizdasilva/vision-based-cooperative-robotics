"""EXP66G generalized supervised-segment candidate.

--check: verified historical replay and scheduler contract, no hardware.
--preflight: current M4 observations, no TCP or motor access.
--execute: supervised single FORWARD per robot only. Rotations remain blocked.
"""
import argparse
import copy
import hashlib
import json
import os
import subprocess
import time
import uuid
from contextlib import ExitStack
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
EVIDENCE = ROOT / 'evidencias/seguranca/v422'
RIDS = ('0', '1')
LIMIT = 1
REVIEWED_PRE = "exp64_exp66g_preflight_20261213_084126_791995/summary.json"
REVIEWED_PRE_SHA = "81809134522e075e151a6403469866c03479a11a6df418d99bfa33ea578f9112"
CANDIDATE_SHA = "f0c9c3dea02c049a39d8192b12c0e64bd6abab02ae82560e272250bb23624995"
TTL = 500_000_000
LIVE_LIMITS = {'0': 6.0, '1': 8.0}
SOURCE = {
    'scripts/mission_budget_exp66_v422.py': '72b9db56426068e679edee806e7a9fb7dc0ae1cef87a55452d31ac4f0f5a1793',
    'scripts/run_exp66a2_forward_candidate_v422.py': '5cd97204b7349c7a4b503b1278284e665e1fb783ac6262ba5774664385e65f21',
    'scripts/planner_exp66_generalized_candidate_v422.py': '1f4404e424d78686a71a1de32c0d30d309021b4e35f226fb3c7b291367c596f0',
    'scripts/execution_exp66_generalized_candidate_v422.py': '788d5ea4023787812b507881dd6d445a1a9473e6200be85ec33049147a72db1c',
    'scripts/rotation_envelope_exp66_r2_v422.py': 'a458b6a3ebd2cfc8e95ee7b9f909a68c5a45ce43cd0de3f90a24c44fbaa31bf3',
    'src/navigation/physical_feedback_exp65f_v422.py': '76399ade53af8a186eb622c50cd5b8f2d1865b0a7cedd89e5e4e95b0a85ef23d',
}
BASE = 'exp64_exp66a2_20261213_081352_673592/summary.json'
BASE_SHA = '0eaa9be2ccb6adc4403a7f1d81ac4cc7bb75cfac975bd120633a457558e34977'
ACTIONS = {'0': {'FORWARD': (100,100,500), 'TURN_LEFT': (-100,100,500), 'TURN_RIGHT': (100,-100,500)},
           '1': {'FORWARD': (30,30,100), 'TURN_LEFT': (-30,30,100), 'TURN_RIGHT': (30,-30,100)}}


def require(ok, reason):
    if not ok: raise RuntimeError(reason)


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def verified(path, sha):
    raw=Path(path).read_bytes()
    require(hashlib.sha256(raw).hexdigest()==sha, 'HASH_MISMATCH:'+str(path))
    return json.loads(raw)


def bind(request, rid, action):
    require(rid in ACTIONS and action in ACTIONS[rid], 'INVALID_ACTION')
    require(request['robot_id']==rid and request['action']==action, 'ACTION_BINDING_MISMATCH')
    require(tuple(request[k] for k in ('left','right','duration_ms'))==ACTIONS[rid][action], 'MOTOR_PARAMETER_MISMATCH')
    require(request['execution_enabled'] is False and request['physical_motion_authorized'] is False, 'UNEXPECTED_AUTHORIZATION')
    require(50_000_000<=request['remaining_ns']<=TTL, 'INVALID_RESERVE')
    return request


def validate_row(row):
    require(row['feedback_checks_pass'] is True and row['experimental_geometry_pass'] is True and row['inside_arena'] is True, 'INVALID_FEEDBACK')
    require(row['navigation_authorized'] is False and row['localization_valid'] is False, 'INVALID_SHADOW_STATE')
    for rid in RIDS:
        require(0<=row['robots'][rid]['marker_size_max_error_percent']<=LIVE_LIMITS[rid], 'LIVE_DIMENSIONAL_BLOCK:'+rid)


def select(planner,row,rid,attempts,report):
    validate_row(row)
    d=planner.evaluate(row,rid,attempts)
    report.append({'robot_id':rid,'frame_id':row['frame_id'],'decision':d})
    require(d['action']=='STOP' and d['physical_motion_authorized'] is False and d['navigation_authorized'] is False, 'UNEXPECTED_AUTHORIZATION')
    if d['estimated_goal']:
        return 'GOAL',d
    if not (d['candidate_accepted'] is True and d['safety_accepted'] is True):
        return 'BLOCKED',d
    require(d['proposed_action'] in ACTIONS[rid], 'INVALID_ACTION')
    return 'ACTION',d


def segment(budget, next_row, choose, execute, log):
    """Independent scheduler. No automatic retry. Execute must verify before returning."""
    try:
        while True:
            if all(budget.goals.values()): return 'BOTH_ESTIMATED_GOALS_REACHED'
            if all(budget.goals[r] or budget.completed[r]>=budget.maximum for r in RIDS):
                return 'SEGMENT_COMPLETED'
            for rid in RIDS:
                if budget.goals[rid] or budget.completed[rid]>=budget.maximum: continue
                row=next_row()
                kind,d=choose(row,rid,budget.attempts[rid])
                if kind=='GOAL':
                    budget.set_goal(rid); continue
                if kind=='BLOCKED':
                    log.append({'robot_id':rid,'reason':d['reason'],'frame_id':row['frame_id']})
                    return 'BLOCKED_SAFE_SEGMENT'
                require(kind=='ACTION','INVALID_DECISION_KIND')
                action=d['proposed_action']
                # Callback performs fresh authorization and claims before any actuation.
                expected=dict(budget.completed);expected[rid]+=1
                execute(row,rid,d,budget)
                require(budget.pending is None and budget.attempts==budget.completed==expected,'UNVERIFIED_ACTION')
    except BaseException:
        budget.abort(); raise


def prepare():
    for name,expected in SOURCE.items():
        require(digest(ROOT/name)==expected,'SOURCE_CHANGED:'+name)
    import run_exp66a2_forward_candidate_v422 as old
    c,ipc,_,_,_,sources=old.prepare()
    from planner_exp66_generalized_candidate_v422 import GeneralizedDecisionCandidate
    from execution_exp66_generalized_candidate_v422 import validate_execution_request, PHYSICAL_EXECUTION_ENABLED
    from mission_budget_exp66_v422 import MissionBudget
    require(PHYSICAL_EXECUTION_ENABLED is False,'EXECUTION_CONTRACT_CHANGED')
    base=verified(EVIDENCE/BASE,BASE_SHA)
    require(base['result']=='FAIL' and base['error']=="RuntimeError('INVALID_CANDIDATE')" and base['navigation_authorized'] is False,'INVALID_BASELINE')
    require(base['physical_move_attempts']==base['completed_pulses']=={'0':4,'1':3},'UNVERIFIED_BASELINE')
    require(base['script_sha256']=='36b17687db73a9529b2a503248a92dc9d945825b0ac49d4e35a21f4dbbe20187','BASE_SCRIPT_MISMATCH')
    require(len(base['rows'])==26 and base['rows'][-1]['frame_id']==26,'INVALID_BASE_FRAME')
    require(all(sources.get(k)==v for k,v in base['sources'].items()),'BASE_SOURCE_MISMATCH')
    counts=dict.fromkeys(RIDS,0)
    for a in base['actions']:
        if a['result']=='PASS': counts[a['robot_id']]+=1
    require(counts==base['completed_pulses'],'BASE_ACTION_COUNT_MISMATCH')
    require(ipc.LIMITS==LIVE_LIMITS,'LIVE_POLICY_CHANGED')
    integrated=verified(EVIDENCE/old.INTEGRATED,old.INTEGRATED_SHA)
    planner=GeneralizedDecisionCandidate(ROOT,integrated)
    all_sources={**sources,**SOURCE}
    return old,c,ipc,planner,validate_execution_request,MissionBudget,base,all_sources


def replay(prepared):
    _,_,_,planner,validate,_,base,_=prepared
    row=base['rows'][-1]; log=[]
    for rid,action in (('0','FORWARD'),('1','TURN_RIGHT')):
        kind,d=select(planner,row,rid,0,log)
        require(kind=='ACTION' and d['proposed_action']==action,'BASE_DECISION_MISMATCH:'+rid)
        req=bind(validate(d,rid,row['sensor_timestamp_ns'],row['sensor_timestamp_ns']+350_000_000),rid,action)
        print('REPLAY:',rid,action,'PASS; SYNTHETIC CLOCK',flush=True)
    return log


def scheduler_tests(Budget):
    # Exercise the actual scheduler with injected synthetic decisions and verified callbacks.
    # No hardware or real feedback is claimed in these tests.
    for first,second in (('0','1'),('1','0')):
        b=Budget(5); seen=[]; stops=[]
        def choose(row,rid,count):
            if rid==first or count==3: return 'GOAL',{}
            return 'ACTION',{'proposed_action':('TURN_LEFT','TURN_RIGHT','FORWARD')[count]}
        def execute(row,rid,d,budget):
            action=d['proposed_action']; budget.claim(rid,action);seen.append((rid,action));budget.confirm(rid,action)
        require(segment(b,lambda:{'frame_id':1},choose,execute,stops)=='BOTH_ESTIMATED_GOALS_REACHED','INDEPENDENT_GOALS')
        require(seen==[(second,a) for a in ('TURN_LEFT','TURN_RIGHT','FORWARD')],'SCHEDULER_SEQUENCE')
    b=Budget(5)
    require(segment(b,lambda:{'frame_id':1},lambda *args:('BLOCKED',{'reason':'TEST_BLOCK'}),lambda *args:None,[])=='BLOCKED_SAFE_SEGMENT','BLOCK_NOT_HANDLED')
    require(b.attempts=={'0':0,'1':0},'BLOCKED_MOVE')
    b=Budget(1)
    def fail(row,rid,d,budget):
        budget.claim(rid,d['proposed_action']);raise RuntimeError('TEST_FAILURE')
    try: segment(b,lambda:{'frame_id':1},lambda *args:('ACTION',{'proposed_action':'FORWARD'}),fail,[])
    except RuntimeError as exc: require(str(exc)=='TEST_FAILURE' and b.fault and b.pending==('0','FORWARD'),'FAULT_NOT_LATCHED')
    else: raise AssertionError('FAULT_NOT_RAISED')
    b=Budget(1)
    try: segment(b,lambda:{'frame_id':1},lambda *args:('ACTION',{'proposed_action':'FORWARD'}),lambda *args:None,[])
    except RuntimeError as exc: require(str(exc)=='UNVERIFIED_ACTION' and b.fault,'FAULT_NOT_LATCHED')
    else: raise AssertionError('MISSING_CONFIRMATION_ACCEPTED')
    print('SCHEDULER SCENARIOS: 5/5 PASS (SYNTHETIC)',flush=True)


def camera_class(c):
    class Camera(c.CameraSession):
        def start(self):
            env=os.environ.copy();env['PYTHONPATH']=str(ROOT)+':'+str(ROOT/'scripts')
            env.pop('PYTHONHOME',None);env.pop('LD_LIBRARY_PATH',None)
            self.child=subprocess.Popen(['/usr/bin/python3',str(ROOT/'scripts/producer_m4_extended_v422.py'),'--folder',str(self.folder),'--frames',str(self.count)],cwd=ROOT,env=env)
            start=self.ipc.await_file(self.folder/'startup.json',self.child,30)
            require(start['session']==self.folder.name and start['navigation_authorized'] is False,'INVALID_STARTUP')
            self.report['startup']=start
            print('M4 CAMERA READY',flush=True)
        def finish(self):
            if self.i==self.count:
                return super().finish()
            self.ipc.publish(self.folder/'finish.json',dict(session=self.folder.name,completed_frames=self.i,diagnostic_only=True))
            ack=self.ipc.await_file(self.folder/'finished.json',self.child,5)
            require(ack['session']==self.folder.name and ack['completed_frames']==self.i and ack['navigation_authorized'] is False,'INVALID_FINISH_ACK')
            require(self.child.wait(timeout=5)==0,'PRODUCER_FAILED')
    return Camera


def static(planner,row):
    validate_row(row)
    from src.navigation import conservative_supervisor_v422 as s0
    for name,targets in planner.scenes.items():
        q=s0.evaluate_static(row['robots'],planner.bodies,targets)
        require(q['conservative_pass'] is True and q['physical_motion_authorized'] is False,'STATIC_REJECTED:'+name)


def preflight(prepared):
    _,c,ipc,planner,validate,_,base,sources=prepared
    from src.navigation.physical_feedback_v421 import verify_stationary
    from src.navigation.physical_feedback_exp65f_v422 import verify_post_stop_stability
    require(input('Both motor supplies OFF; no physical server; fixed scene unchanged. Type READY: ')=='READY','OPERATOR_CONFIRMATION_DENIED')
    folder=EVIDENCE/('exp64_exp66g_preflight_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'));folder.mkdir(mode=0o700)
    report=dict(experiment='EXP66G_PREFLIGHT',result='FAIL',error=None,rows=[],decisions=[],requests=[],sources=sources,baseline_sha256=BASE_SHA,script_sha256=digest(Path(__file__)),physical_commands_sent=0,navigation_authorized=False,cleanup_completed=False,rotation_sweep_certified=False,uncertainty_bound_certified=False,live_marker_limits=LIVE_LIMITS)
    cam=camera_class(c)(ipc,folder,4,report)
    try:
        with ExitStack() as stack:
            stack.callback(cam.close);cam.start()
            a=cam.read(c.clock());b=cam.read(a['sensor_timestamp_ns']+c.PAIR_NS)
            static(planner,a);static(planner,b);verify_post_stop_stability(a,b)
            verify_stationary(base['rows'][-1],a);verify_stationary(base['rows'][-1],b)
            for rid in RIDS:
                row=cam.read(c.clock());static(planner,row);verify_post_stop_stability(b,row);b=row
                kind,d=select(planner,row,rid,0,report['decisions'])
                require(kind=='ACTION','PREFLIGHT_REJECTED:'+rid+':'+str(d['reason']))
                req=bind(validate(d,rid,row['sensor_timestamp_ns'],c.clock()),rid,d['proposed_action'])
                report['requests'].append(req)
                print('ROBOT:',rid,'ACTION:',req['action'],'RESERVE MS:',req['remaining_ms'],'PASS',flush=True)
            cam.finish()
        report['cleanup_completed']=True;report['result']='PASS'
    except BaseException as exc:
        report['error']=repr(exc)
    finally:
        path=folder/'summary.json';ipc.publish(path,report)
        print(json.dumps({k:v for k,v in report.items() if k not in ('rows','decisions','startup','sources')},indent=2))
        print('REPORT:',path,'SHA256:',digest(path))
    return int(report['result']!='PASS')


def reviewed(prepared):
    pre=verified(EVIDENCE/REVIEWED_PRE,REVIEWED_PRE_SHA)
    require(pre['result']=='PASS' and pre['cleanup_completed'] is True and pre['baseline_sha256']==BASE_SHA and pre['sources']==prepared[-1] and pre['script_sha256']==CANDIDATE_SHA,'INVALID_PREFLIGHT')
    require(pre['physical_commands_sent']==0 and pre['navigation_authorized'] is False and len(pre['rows'])==4,'INVALID_PREFLIGHT_STATE')
    require([(r['robot_id'],r['action']) for r in pre['requests']]==[('0','FORWARD'),('1','FORWARD')],'INVALID_PREFLIGHT_ACTIONS')
    return pre


def forward_only(kind, decision):
    if kind=='ACTION' and decision['proposed_action']!='FORWARD':
        return 'BLOCKED', {**decision, 'reason':'ROTATION_PHYSICAL_ENVELOPE_NOT_VALIDATED'}
    return kind,decision


def physical_candidate(prepared, reviewed_preflight):
    # Reviewed, limited FORWARD-only segment. Rotation actuation remains blocked.
    old,c,ipc,planner,validate,Budget,base,sources=prepared
    from src.navigation.physical_feedback_exp65f_v422 import verify_action_pair, verify_post_stop_stability
    from src.navigation.physical_feedback_v421 import verify_stationary
    from src.execution.cooperative_mission_transport_v421 import CooperativeTransport
    from src.execution.thymio_physical import ThymioPhysicalAdapter
    from src.execution.thymio_cooperative_telemetry_v421 import CooperativeTelemetryCapture
    from scripts.run_cooperative_physical_trial_v421 import thymio_stopped
    require(reviewed_preflight['result']=='PASS' and reviewed_preflight['cleanup_completed'] is True and reviewed_preflight['baseline_sha256']==BASE_SHA and reviewed_preflight['sources']==sources and reviewed_preflight['script_sha256']==CANDIDATE_SHA,'INVALID_PREFLIGHT')
    print('REQUIRED: contained level arena, independent immediate motor power cutoffs, operator present, battery protection, USB-C Pi4 disconnected, no concurrent controllers, scene unchanged, video ready.')
    require(input('Type SUPERVISED EXP66G FORWARD SINGLE: ')=='SUPERVISED EXP66G FORWARD SINGLE','OPERATOR_CONFIRMATION_DENIED')
    folder=EVIDENCE/('exp64_exp66g_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'));folder.mkdir(mode=0o700)
    budget=Budget(LIMIT)
    report=dict(experiment='EXP66G_FORWARD_SINGLE',reviewed_preflight_sha256=REVIEWED_PRE_SHA,script_sha256=digest(Path(__file__)),result='FAIL',error=None,rows=[],decisions=[],actions=[],blocks=[],sources=sources,baseline_sha256=BASE_SHA,physical_move_attempts=budget.attempts,completed_pulses=budget.completed,navigation_authorized=False,mission_goal_verified=False,rotation_sweep_certified=False,uncertainty_bound_certified=False,physical_stopping_bound_certified=False,continuous_corridor_validated=False,objects_live_redetected=False,cleanup_completed=False,live_marker_limits=LIVE_LIMITS)
    cam=camera_class(c)(ipc,folder,9,report)
    try:
        with ExitStack() as stack:
            stack.callback(cam.close);cam.start()
            transport=CooperativeTransport(port=18772);adapter=ThymioPhysicalAdapter();capture=CooperativeTelemetryCapture()
            stack.callback(transport.close);stack.callback(capture.close);capture.install();stack.callback(adapter.close)
            status=adapter.connect();capture.bind_controller(adapter.controller)
            require(status['stopped'] is True and status['executor_loaded'] is True,'THYMIO_INITIAL_STATE_INVALID');thymio_stopped(adapter,capture)
            require(input('Start only EXP66G FORWARD SINGLE server. Type CONNECT EXP66G FORWARD: ')=='CONNECT EXP66G FORWARD','CONNECT_CANCELLED')
            deadline=c.clock()+175_000_000_000;transport.connect()
            with transport.lock:transport.stream=c.PhysicalStream(transport.stream)
            def health():transport.check_health();require(c.clock()<deadline,'MISSION_TIMEOUT')
            def both_stopped():
                health();p=transport.send('HEARTBEAT')
                require(p.get('experiment')=='EXP66G_FORWARD_SINGLE' and p.get('maximum_pulses')==LIMIT,'WRONG_REMOTE_SERVER')
                require(all(p.get(k) is True for k in ('healthy','disarmed','software_stopped')),'REMOTE_NOT_STOPPED')
                t=thymio_stopped(adapter,capture);health();return t
            def read(cutoff):
                row=cam.read(cutoff,health);static(planner,row);return row
            def pair(cutoff):
                a=read(cutoff);b=read(a['sensor_timestamp_ns']+c.PAIR_NS);verify_post_stop_stability(a,b);return a,b
            both_stopped();a,b=pair(c.clock());verify_stationary(reviewed_preflight['rows'][-1],a);verify_stationary(reviewed_preflight['rows'][-1],b)
            previous=b
            def next_row():
                nonlocal previous
                row=read(c.clock());verify_post_stop_stability(previous,row);previous=row;return row
            def choose(row,rid,attempts):return forward_only(*select(planner,row,rid,attempts,report['decisions']))
            def execute(row,rid,d,budget):
                nonlocal previous
                action=d['proposed_action'];rec=dict(robot_id=rid,action=action,planning=row,decision=d,result='PENDING');report['actions'].append(rec)
                # No rotation may be dispatched until its physical envelope is reviewed.
                require(action=='FORWARD','ROTATION_PHYSICAL_ENVELOPE_NOT_VALIDATED')
                if rid=='1':
                    expected,scheduled=old.phase(row['sensor_timestamp_ns'],c.clock())
                    while c.clock()<scheduled:health();time.sleep(min(max(0,(scheduled-c.clock())/1e9),.002))
                    health();start=c.clock();require(0<=start-scheduled<=old.PHASE_TOL,'CHALLENGE_SCHEDULE_MISSED')
                    grant=transport.send('CHALLENGE');received=c.clock();require(grant['ttl_ms']==500 and isinstance(grant['nonce'],str) and grant['nonce'],'INVALID_GRANT')
                    before=read(received);sensor=before['sensor_timestamp_ns'];rec['sync']=dict(expected_sensor_ns=expected,challenge_start_ns=start,challenge_ack_ns=received,sensor_ns=sensor,phase_error_ms=(sensor-expected)/1e6)
                    require(sensor>received and abs(sensor-expected)<old.PHASE_TOL,'EXPECTED_SENSOR_PHASE_MISSED');verify_post_stop_stability(row,before)
                    kind,d=choose(before,rid,budget.attempts[rid]);require(kind=='ACTION' and d['proposed_action']==action,'POST_CHALLENGE_DECISION_CHANGED')
                else:before=row;sensor=before['sensor_timestamp_ns']
                rec.update(before=before,decision=d)
                health();require(adapter.status()['stopped'] is True,'THYMIO_STOP_NOT_CONFIRMED')
                req=bind(validate(d,rid,sensor,c.clock()),rid,action);rec['execution_request']=req
                if rid=='0':
                    budget.claim(rid,action);remaining=sensor+TTL-c.clock();require(remaining>=50_000_000,'INSUFFICIENT_DISPATCH_RESERVE')
                    movement=adapter.controller.impulso(req['left'],req['right'],req['duration_ms']/1000,deadline=time.monotonic()+remaining/1e9)
                    require(movement['ack_received'] is True and movement['done_received'] is True,'THYMIO_EXECUTION_UNCONFIRMED')
                    done=capture.find_done(movement['sequence']);stop_ns=thymio_stopped(adapter,capture);health();rec['execution']=dict(movement=movement,done_event=done,stop_ns=stop_ns)
                    cutoff=max(stop_ns,both_stopped())
                else:
                    rec['dispatch_timing']=c.validate_dispatch(sensor,c.clock(),start,received);budget.claim(rid,action);action_start=c.clock();command_id=uuid.uuid4().hex
                    result=transport.send('ACTION',nonce=grant['nonce'],command_id=command_id,action=action,visual_session=before['session'],frame_id=before['frame_id'],perception_valid=True)
                    stop_ns=c.clock();rec['execution']=dict(command_id=command_id,response=result,stop_ns=stop_ns)
                    require(result['simulated'] is False and result['software_stopped'] is True and result['disarmed'] is True and result['command_id']==command_id,'KEYESTUDIO_EXECUTION_UNCONFIRMED')
                    require(transport.physical_attempts==budget.attempts[rid]==result['physical_move_attempts'],'REMOTE_ATTEMPT_MISMATCH')
                    rec['activation_reserve_ms']=c.activation_reserve({**result,'physical_move_attempts':1})
                    cutoff=stop_ns+c.SETTLE_NS
                    while c.clock()<cutoff:health();time.sleep(.01)
                a,b=pair(cutoff);rec.update(after1=a,after2=b,motion_metrics=verify_action_pair(before,a,b,rid,action))
                if action=='FORWARD':
                    for after in (a,b):require(planner.distance(rid,before['robots'][rid])-planner.distance(rid,after['robots'][rid])>=.2 and after['robots'][rid]['y_cm']-before['robots'][rid]['y_cm']>=.2,'INSUFFICIENT_PROGRESS')
                if rid=='1':
                    health();c.validate_dispatch(b['sensor_timestamp_ns'],c.clock());v=transport.send('VERIFY',command_id=command_id,visual_session=b['session'],frame_id=b['frame_id'],visual_stop_verified=True);ack=c.clock();rec['verify_response']=v
                    require(v['completed_pulses']==budget.attempts[rid] and 0<=ack-b['sensor_timestamp_ns']<=TTL and 0<=ack-action_start<2_000_000_000,'VERIFY_WINDOW_OR_COUNTER_INVALID')
                both_stopped();budget.confirm(rid,action);rec['result']='PASS';previous=b
            state=segment(budget,next_row,choose,execute,report['blocks']);report['segment_state']=state
            both_stopped();final=transport.send('COMPLETE');report['remote_final']=final
            require(final['trial_completed'] is True and final['completed_pulses']==budget.completed['1']==final['physical_move_attempts'] and final['mission_goal_verified'] is False,'REMOTE_COMPLETE_FAILED')
            cam.finish()
        report['cleanup_completed']=True;report['result']='PARTIAL' if state=='BLOCKED_SAFE_SEGMENT' else 'PASS'
    except BaseException as exc:
        budget.abort();report['error']=repr(exc);print('CUT BOTH MOTOR POWERS; VERIFY STOP; NO AUTOMATIC RETRY',flush=True)
    finally:
        path=folder/'summary.json';ipc.publish(path,report);print(json.dumps({k:v for k,v in report.items() if k not in ('rows','decisions','actions','startup','sources')},indent=2));print('REPORT:',path,'SHA256:',digest(path))
    return int(report['result']=='FAIL')


def main():
    p=argparse.ArgumentParser(description=__doc__);mode=p.add_mutually_exclusive_group(required=True)
    mode.add_argument('--check',action='store_true');mode.add_argument('--preflight',action='store_true');mode.add_argument('--execute',action='store_true')
    a=p.parse_args()
    prepared=prepare();scheduler_tests(prepared[5]);replay(prepared)
    pre=reviewed(prepared)
    if a.check:print('EXP66G FORWARD SINGLE CHECK: PASS; NO CAMERA, TCP OR MOTOR ACCESS');return 0
    if a.execute:return physical_candidate(prepared,pre)
    return preflight(prepared)

if __name__=='__main__':raise SystemExit(main())

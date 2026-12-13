"""EXP66A bounded supervised trial: at most five FORWARD attempts per robot.

Not autonomous navigation authorization, not a complete goal-directed mission.
No automatic retry. A successful preflight is evidence, not motor permission.
"""
import argparse
import hashlib
import json
import signal
import os
import subprocess
import copy
import time
from contextlib import ExitStack
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
EVIDENCE = ROOT / 'evidencias/seguranca/v422'
RIDS = ('0', '1')
LIMIT = 5
FRAME_BUDGET = 36
BASE = 'exp63dc_exp66a_single_20261213_080316_236705/summary.json'
BASE_SHA = 'fbc210e5035ca0ab38e686bd4dfd8d7357589d90b58388d9676592630328c82e'
TTL = 500_000_000
PERIOD = 100_014_000
LEAD = 40_000_000
PHASE_TOL = 5_000_000
PRE = 'exp63dc_exp65f_preflight_20261213_080056_849562/summary.json'
PRE_SHA = '7090fee65035c7f64a6e38d4a7942017ef20d4f08093a8d81d8cc00b6a68c50f'
INTEGRATED = 'exp64d2_integrated_simulated_20261212_205634_277779/summary.json'
INTEGRATED_SHA = 'ca7e4bec496aec22625d83cf3a71c2f8d47c028b576a3c8237bb107638088ebd'
SOURCES = {
    'scripts/producer_m4_extended_v422.py': '42d967d0a15853893ce41da059d3fe81211cf525e5e4c7a4009cde268f5648cd',
    'scripts/run_exp65f_physical_preflight_v422.py': '690b9a5a73f66b95f27bc30234d76a9a2f9faba362c85a9d16956059e0e465da',
    'scripts/planner_exp65f_physical_candidate.py': '98a713d756c75adadec6bcc7b7e87e78515bc7c8f1fca60fa0af890fed8756dc',
    'scripts/execution_exp65f_candidate_v422.py': 'a9813dbdd9da97c6d0ec3c7b3c7f67d0dacb34fe573775dc4bd9eb63087d7997',
    'src/navigation/physical_feedback_exp65f_v422.py': '76399ade53af8a186eb622c50cd5b8f2d1865b0a7cedd89e5e4e95b0a85ef23d',
    'scripts/run_cooperative_two_pulse_trial_v422.py': '9d5fe96c3137c1ae66ebcb4ee255aa00a39f35964cba8a345ba7917e428d5d55',
    'scripts/run_cooperative_physical_trial_v421.py': '9236a41eb92418009bbac1d364207d738b93534ffc7b1968b4d97ca67dd30735',
    'scripts/planner_exp65e_simulated.py': '5403d48de38c11aa8944700d6dccb00e1a676a4354dd3b84f8c79fd261130b0a',
    'src/navigation/physical_feedback_v421.py': '0d6d80b98ccb95594abb522d0ea7da01a0f476c5ebb05d755efbf06e5d6173d6',
    'src/execution/cooperative_mission_transport_v421.py': 'afa645c5444ca311f248b2b2c7c09baa02ed46bfae1197457f53accf7c798845',
}


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def verified(path, sha):
    raw = Path(path).read_bytes()
    require(hashlib.sha256(raw).hexdigest() == sha, 'HASH_MISMATCH:' + str(path))
    return json.loads(raw)


def phase(reference, now):
    require(type(reference) is int and type(now) is int and 0 <= now-reference <= TTL,
            'INVALID_PHASE_REFERENCE')
    steps = max(1, (now + LEAD - reference)//PERIOD + 1)
    expected = reference + steps*PERIOD
    return expected, expected-LEAD


def bound_forward(request, rid):
    params = {'0': (100, 100, 500), '1': (30, 30, 100)}
    require(rid in params and request['robot_id'] == rid and request['action'] == 'FORWARD', 'FORWARD_ONLY')
    require((request['left'], request['right'], request['duration_ms']) == params[rid], 'MOTOR_PARAMETER_MISMATCH')
    require(request['execution_enabled'] is False and request['physical_motion_authorized'] is False,
            'INVALID_PREFLIGHT_REQUEST')
    require(50_000_000 <= request['remaining_ns'] <= TTL, 'INVALID_RESERVE')


class Budget:
    def __init__(self):
        self.attempts = dict.fromkeys(RIDS, 0)
        self.completed = dict.fromkeys(RIDS, 0)
        self.fault = False

    def claim(self, rid):
        require(not self.fault and rid in RIDS and self.attempts[rid] < LIMIT, 'NO_RETRY')
        require(self.attempts == self.completed, 'NO_RETRY')
        require(self.completed['0'] == self.completed['1'] + int(rid == '1'), 'ROBOT_ORDER')
        self.attempts[rid] += 1

    def confirm(self, rid):
        require(not self.fault and rid in RIDS and self.attempts[rid] == self.completed[rid]+1, 'INVALID_CONFIRMATION')
        self.completed[rid] += 1


def self_test():
    tests = 0
    def reject(fn, reason):
        nonlocal tests
        try:
            fn()
        except RuntimeError as exc:
            require(str(exc) == reason, 'WRONG_REJECTION:' + str(exc))
        else:
            raise AssertionError('UNEXPECTED_ACCEPTANCE:' + reason)
        tests += 1
    expected, start = phase(1_000_000_000, 1_330_000_000)
    require(expected == 1_400_056_000 and start == 1_360_056_000, 'PHASE_TEST'); tests += 1
    reject(lambda: phase(1_000_000_000, 1_500_000_001), 'INVALID_PHASE_REFERENCE')
    reject(lambda: phase(1_000_000_000, 999_999_999), 'INVALID_PHASE_REFERENCE')
    for rid, pair, duration in [('0',100,500),('1',30,100)]:
        req = dict(robot_id=rid,action='FORWARD',left=pair,right=pair,duration_ms=duration,
                   execution_enabled=False,physical_motion_authorized=False,remaining_ns=50_000_000)
        bound_forward(req,rid); tests += 1
        reject(lambda: bound_forward({**req,'action':'TURN_RIGHT'},rid), 'FORWARD_ONLY')
        reject(lambda: bound_forward({**req,'left':-pair},rid), 'MOTOR_PARAMETER_MISMATCH')
        reject(lambda: bound_forward({**req,'remaining_ns':49_999_999},rid), 'INVALID_RESERVE')
        reject(lambda: bound_forward({**req,'execution_enabled':True},rid), 'INVALID_PREFLIGHT_REQUEST')
    b = Budget()
    reject(lambda: b.claim('1'), 'ROBOT_ORDER')
    b.claim('0'); tests += 1
    reject(lambda: b.claim('0'), 'NO_RETRY')
    b.confirm('0'); b.claim('1'); b.confirm('1'); tests += 1
    reject(lambda: b.claim('1'), 'ROBOT_ORDER')
    reject(lambda: b.confirm('1'), 'INVALID_CONFIRMATION')
    for _ in range(4):
        b.claim('0'); b.confirm('0'); b.claim('1'); b.confirm('1'); tests += 1
    require(b.completed == {'0':5,'1':5}, 'BUDGET_TEST'); tests += 1
    reject(lambda: b.claim('0'), 'NO_RETRY')
    reject(lambda: b.claim('1'), 'NO_RETRY')
    b.fault = True
    reject(lambda: b.claim('0'), 'NO_RETRY')
    print(f'EXP66A LOCAL CONTRACTS: {tests}/{tests} PASS', flush=True)


def prepare():
    pre = verified(EVIDENCE/PRE, PRE_SHA)
    require(pre['result']=='PASS' and pre['cleanup_completed'] is True and pre['error'] is None
            and pre['physical_commands_sent']==0 and pre['navigation_authorized'] is False
            and pre['physical_execution_enabled'] is False and len(pre['rows'])==3
            and len(pre['decisions'])==2, 'INVALID_REVIEWED_PREFLIGHT')
    all_sources = {**pre['sources'], **SOURCES}
    require(all(all_sources.get(k)==v for k,v in pre['sources'].items()), 'SOURCE_BINDING_CONFLICT')
    for name, sha in all_sources.items():
        require(digest(ROOT/name)==sha, 'SOURCE_CHANGED:'+name)
    for rid, record in zip(RIDS, pre['decisions']):
        require(record['robot_id']==rid and record['decision']['safety_accepted'] is True, 'PREFLIGHT_DECISION_INVALID')
        bound_forward(record['execution_request'], rid)
    print('REVIEWED PREFLIGHT AND SOURCE INTEGRITY: PASS', flush=True)
    import run_cooperative_two_pulse_trial_v422 as c
    from planner_exp65f_physical_candidate import PhysicalDecisionCandidate
    from execution_exp65f_candidate_v422 import validate_execution_request, PHYSICAL_EXECUTION_ENABLED
    require(PHYSICAL_EXECUTION_ENABLED is False, 'CANDIDATE_MODULE_CHANGED')
    ipc,_,_,_,_,_,_,sources = c.prepare()
    require(all(all_sources.get(k)==v for k,v in sources.items()), 'PREPARE_SOURCE_MISMATCH')
    integrated = verified(EVIDENCE/INTEGRATED,INTEGRATED_SHA)
    require(integrated['result']=='PASS' and integrated['physical_commands_sent']==0, 'INVALID_INTEGRATED_EVIDENCE')
    base = verified(EVIDENCE/BASE, BASE_SHA)
    require(base['result']=='PASS' and base['cleanup_completed'] is True
            and base['completed_pulses']==base['physical_move_attempts']=={'0':1,'1':1}
            and base['navigation_authorized'] is False and base['preflight_sha256']==PRE_SHA
            and base['script_sha256']=='fe6d3be8a94eb4192d973eeb9cfd22e3cc2287de2058dba537c27a2580d44b57'
            and len(base['rows'])==8, 'INVALID_PHYSICAL_BASELINE')
    require(all(all_sources.get(k)==v for k,v in base['sources'].items()), 'BASE_SOURCE_MISMATCH')
    print('PHYSICAL BASELINE INTEGRITY: PASS',flush=True)
    return c, ipc, PhysicalDecisionCandidate(ROOT, integrated), validate_execution_request, base, all_sources


def run():
    c, ipc, planner, validate, pre, sources = prepare()
    from src.navigation.physical_feedback_v421 import verify_stationary
    from src.navigation.physical_feedback_exp65f_v422 import verify_action_pair, verify_post_stop_stability
    from src.navigation import conservative_supervisor_v422 as s0
    from src.execution.cooperative_mission_transport_v421 import CooperativeTransport
    from src.execution.thymio_physical import ThymioPhysicalAdapter
    from src.execution.thymio_cooperative_telemetry_v421 import CooperativeTelemetryCapture
    from scripts.run_cooperative_physical_trial_v421 import execute_thymio, execute_keyestudio, thymio_stopped
    print('REQUIRED: level contained arena; no persons or unexpected obstacles in movement area;')
    print('operator present and able to cut BOTH motor supplies immediately; battery protection checked;')
    print('Pi4 USB-C power disconnected; no concurrent motor controllers; camera and marker mounting checked;')
    print('Coca-Cola unchanged; cup absent; flat marker secured; initial poses unchanged; video ready.')
    print('EXPERIMENTAL ONLY: no certified braking or uncertainty bounds; up to five FORWARD per robot; no retry.')
    require(input('Type SUPERVISED EXP66A2 FIVE PULSES: ')=='SUPERVISED EXP66A2 FIVE PULSES', 'OPERATOR_CONFIRMATION_DENIED')
    folder = EVIDENCE/('exp64_exp66a2_' +datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    folder.mkdir(mode=0o700)
    budget = Budget()
    report = dict(experiment='EXP66A2_FORWARD_SUPERVISED', baseline_sha256=BASE_SHA, result='FAIL', error=None,
                  script_sha256=digest(Path(__file__)), preflight_sha256=PRE_SHA, sources=sources,
                  rows=[], actions=[], physical_move_attempts=budget.attempts, completed_pulses=budget.completed,
                  navigation_authorized=False, mission_goal_verified=False,
                  physical_stopping_bound_certified=False, uncertainty_bound_certified=False,
                  continuous_corridor_validated=False, scene_assumed_unchanged_operator_checked=True,
                  objects_live_redetected=False, cleanup_completed=False, live_marker_limits={'0':6,'1':8})
    class TrialCamera(c.CameraSession):
        def start(self):
            env=os.environ.copy()
            env['PYTHONPATH']=str(ROOT)+':'+str(ROOT/'scripts')
            env.pop('PYTHONHOME',None); env.pop('LD_LIBRARY_PATH',None)
            self.child=subprocess.Popen(['/usr/bin/python3',str(ROOT/'scripts/producer_m4_extended_v422.py'),
                '--folder',str(self.folder),'--frames',str(self.count)],cwd=ROOT,env=env)
            start=self.ipc.await_file(self.folder/'startup.json',self.child,30)
            require(start['session']==self.folder.name and start['navigation_authorized'] is False,'INVALID_STARTUP')
            self.report['startup']=start
            print('M4 CAMERA READY',flush=True)
    cam=TrialCamera(ipc,folder,FRAME_BUDGET,report)
    def static(row):
        require(row['feedback_checks_pass'] is True, 'INVALID_FEEDBACK')
        for name, targets in planner.scenes.items():
            q=s0.evaluate_static(row['robots'],planner.bodies,targets)
            require(q['conservative_pass'] is True and q['physical_motion_authorized'] is False,
                    'STATIC_REJECTED:'+name)
    def read(cutoff, health=None):
        row=cam.read(cutoff,health); static(row); return row
    def pair(cutoff,health=None):
        a=read(cutoff,health); b=read(a['sensor_timestamp_ns']+c.PAIR_NS,health)
        verify_post_stop_stability(a,b); return a,b
    def decision(row,rid):
        d=planner.evaluate(row,rid,budget.attempts[rid])
        require(d['reason']=='PREFLIGHT_ONLY' and d['proposed_action']=='FORWARD', 'NO_FORWARD_CANDIDATE:'+rid+':'+str(d['reason']))
        req=validate(d,rid,row['sensor_timestamp_ns'],c.clock()); bound_forward(req,rid)
        return d,req
    def postcheck(before,a,b,rid):
        metrics=verify_action_pair(before,a,b,rid,'FORWARD')
        for row in (a,b):
            static(row)
            require(planner.distance(rid,before['robots'][rid])-planner.distance(rid,row['robots'][rid])>=.2,
                    'INSUFFICIENT_TARGET_PROGRESS:'+rid)
            require(row['robots'][rid]['y_cm']-before['robots'][rid]['y_cm']>=.2,'INSUFFICIENT_Y_PROGRESS:'+rid)
        return metrics
    def interrupted(signum,frame):
        raise KeyboardInterrupt('SIGNAL:'+str(signum))
    handlers={s:signal.signal(s,interrupted) for s in (signal.SIGTERM,signal.SIGHUP)}
    try:
        with ExitStack() as stack:
            stack.callback(cam.close); cam.start()
            transport=CooperativeTransport(port=18772)
            adapter=ThymioPhysicalAdapter(); capture=CooperativeTelemetryCapture()
            stack.callback(transport.close); stack.callback(capture.close); capture.install(); stack.callback(adapter.close)
            status=adapter.connect(); capture.bind_controller(adapter.controller)
            require(status['stopped'] is True and status['executor_loaded'] is True,'THYMIO_INITIAL_STATE_INVALID')
            thymio_stopped(adapter,capture)
            print('THYMIO STOPPED. Start only EXP66A2 five-forward physical server on Pi4.',flush=True)
            require(input('Type CONNECT EXP66A2: ')=='CONNECT EXP66A2','CONNECT_CANCELLED')
            session_start=c.clock(); deadline=session_start+175_000_000_000
            transport.connect()
            with transport.lock: transport.stream=c.PhysicalStream(transport.stream)
            def health():
                transport.check_health(); require(c.clock()<deadline,'MISSION_TIMEOUT')
            def both_stopped():
                health(); p=transport.send('HEARTBEAT')
                require(p.get('experiment')=='EXP66A2_FIVE_FORWARD' and p.get('maximum_pulses')==LIMIT,'WRONG_REMOTE_SERVER')
                require(all(p.get(k) is True for k in ('healthy','disarmed','software_stopped')),'REMOTE_NOT_STOPPED')
                t=thymio_stopped(adapter,capture); health(); return t
            both_stopped()
            require(transport.physical_attempts==0,'INITIAL_REMOTE_COUNTER')
            a,b=pair(c.clock(),health)
            verify_stationary(pre['rows'][-1],a); verify_stationary(pre['rows'][-1],b)
            report['initial_observation']=b
            for cycle in range(1,LIMIT+1):
                if cycle > 1:
                    previous=b
                    b=read(c.clock(),health)
                    verify_post_stop_stability(previous,b)
                print('CYCLE:',cycle,flush=True)
                d,req=decision(b,'0')
                rec=dict(cycle=cycle,robot_id='0',action='FORWARD',before=b,decision=d,execution_request=req,result='PENDING');report['actions'].append(rec)
                health(); require(adapter.status()['stopped'] is True,'THYMIO_STOP_NOT_CONFIRMED')
                bound_forward(validate(d,'0',b['sensor_timestamp_ns'],c.clock()),'0')
                budget.claim('0')
                execution=execute_thymio(adapter,capture,transport,b); rec['execution']=execution
                before=b
                a,b=pair(max(execution['stop_ns'],both_stopped()),health)
                rec.update(after1=a,after2=b,motion_metrics=postcheck(before,a,b,'0'))
                both_stopped(); budget.confirm('0'); rec['result']='PASS'; print('THYMIO: FORWARD VERIFIED',flush=True)
                planning=read(c.clock(),health); verify_post_stop_stability(b,planning)
                # Preliminary decision is never reused as authorization after CHALLENGE.
                d,req=decision(planning,'1')
                rec=dict(cycle=cycle,robot_id='1',action='FORWARD',planning=planning,planning_decision=d,result='PENDING');report['actions'].append(rec)
                health(); expected,scheduled=phase(planning['sensor_timestamp_ns'],c.clock())
                sync=dict(expected_sensor_ns=expected,scheduled_start_ns=scheduled);rec['sync']=sync
                while c.clock()<scheduled:
                    health(); left=scheduled-c.clock()
                    if left>0: time.sleep(min(left/1e9,.002))
                health(); start=c.clock();sync['challenge_start_ns']=start
                require(0<=start-scheduled<=PHASE_TOL,'CHALLENGE_SCHEDULE_MISSED')
                grant=transport.send('CHALLENGE');received=c.clock();sync['challenge_ack_ns']=received
                require(grant['ttl_ms']==500 and isinstance(grant['nonce'],str) and grant['nonce'],'INVALID_GRANT')
                before=read(received,health);sensor=before['sensor_timestamp_ns'];sync.update(sensor_ns=sensor,phase_error_ms=(sensor-expected)/1e6)
                require(sensor>received and abs(sensor-expected)<PHASE_TOL,'EXPECTED_SENSOR_PHASE_MISSED')
                verify_post_stop_stability(planning,before)
                d,req=decision(before,'1');rec.update(before=before,decision=d,execution_request=req)
                health();require(adapter.status()['stopped'] is True,'THYMIO_STOP_NOT_CONFIRMED')
                bound_forward(validate(d,'1',sensor,c.clock()),'1')
                rec['dispatch_timing']=c.validate_dispatch(sensor,c.clock(),start,received)
                budget.claim('1'); action_start=c.clock()
                execution=execute_keyestudio(transport,grant,before);rec['execution']=execution
                require(transport.physical_attempts==cycle,'REMOTE_ATTEMPT_MISMATCH')
                require(type(execution['response']['physical_move_attempts']) is int and execution['response']['physical_move_attempts']==cycle,'REMOTE_PAYLOAD_COUNTER_MISMATCH')
                rec['activation_reserve_ms']=c.activation_reserve({**execution['response'],'physical_move_attempts':1})
                cutoff=execution['stop_ns']+c.SETTLE_NS
                while c.clock()<cutoff: health();time.sleep(.01)
                a,b=pair(cutoff,health);rec.update(after1=a,after2=b,motion_metrics=postcheck(before,a,b,'1'))
                health();verify_start=c.clock();c.validate_dispatch(b['sensor_timestamp_ns'],verify_start)
                response=transport.send('VERIFY',command_id=execution['command_id'],visual_session=b['session'],frame_id=b['frame_id'],visual_stop_verified=True)
                ack=c.clock();rec['verify_response']=response
                rec['verify_timing']=dict(frame_age_at_ack_ms=(ack-b['sensor_timestamp_ns'])/1e6,action_to_ack_ms=(ack-action_start)/1e6)
                require(response['completed_pulses']==cycle and 0<=ack-b['sensor_timestamp_ns']<=TTL and 0<=ack-action_start<2_000_000_000,'VERIFY_WINDOW_OR_COUNTER_INVALID')
                both_stopped();budget.confirm('1');rec['result']='PASS';print('KEYESTUDIO: FORWARD VERIFIED',flush=True)
            require(budget.completed=={'0':LIMIT,'1':LIMIT},'INCOMPLETE_TRIAL')
            report['final_observation']=b
            both_stopped();final=transport.send('COMPLETE');report['remote_final']=final
            require(final['trial_completed'] is True and final['completed_pulses']==LIMIT and final['physical_move_attempts']==LIMIT and final['mission_goal_verified'] is False,'REMOTE_COMPLETE_FAILED')
            cam.finish()
        report['cleanup_completed']=True;report['result']='PASS'
    except BaseException as exc:
        budget.fault=True;report['error']=repr(exc)
        print('ABORT:',report['error'],flush=True)
        print('CUT BOTH MOTOR POWERS; VERIFY STOP; NO AUTOMATIC RETRY',flush=True)
    finally:
        for s,h in handlers.items():signal.signal(s,h)
        report['completed_frames']=cam.i
        out=folder/'summary.json';ipc.publish(out,report)
        print(json.dumps({k:v for k,v in report.items() if k not in ('rows','startup','sources','actions','initial_observation','final_observation')},indent=2),flush=True)
        print('REPORT:',out,'SHA256:',digest(out),flush=True)
        print('NAVIGATION AUTHORIZED: FALSE',flush=True)
    return int(report['result']!='PASS')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    modes=parser.add_mutually_exclusive_group(required=True)
    modes.add_argument('--self-test',action='store_true')
    modes.add_argument('--check',action='store_true')
    modes.add_argument('--execute',action='store_true')
    args=parser.parse_args();self_test()
    if args.self_test:return 0
    if args.check:
        prepare();print('DEPENDENCY CHECK: PASS; NO CAMERA, TCP OR MOTOR ACCESS');return 0
    raise SystemExit("EXP66A2 CANDIDATE: PHYSICAL EXECUTION DISABLED")


if __name__=='__main__':raise SystemExit(main())

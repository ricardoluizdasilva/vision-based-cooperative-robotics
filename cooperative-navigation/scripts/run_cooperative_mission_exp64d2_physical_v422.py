"""EXP64D2 supervised physical candidate; no autonomous authorization."""
import time
import argparse
import signal
import copy
import json
import os
import subprocess
from datetime import datetime
from pathlib import Path
from contextlib import ExitStack
import run_cooperative_two_pulse_trial_v422 as c
import validar_missao_prolongada_v422 as extended
import preflight_exp64d_v422 as p
from run_cooperative_mission_exp64d_v422_r1 import TrialCamera as OriginalCamera
from src.navigation.mission_planner_continuation_v422 import ContinuationPlanner, SCALES
from src.navigation.physical_feedback_v421 import verify_stationary, verify_forward
from src.navigation.mission_budget_v422 import MissionBudget
from run_cooperative_mission_exp64d2_v422_r1 import simulate

PRELIMINARY = 'exp64d_preflight_20261212_135458_637944/summary.json'
PRELIMINARY_SHA = 'ef828b7eb764b032997aec7ad4f2d111bac2c2abeb2c5d9649c9bec7a9d5bbe9'
EXPECTED_COUNTS = {'0':5,'1':5} # historical reports only
BASELINE = 'exp64d_bounded_execute_20261212_201902_468456/summary.json'
BASELINE_SHA = '8b9eb989f8e8e374c1f0c738e894d30c984180a7edafc9fe32d994b012d1b605'
LIMIT = 10
FRAME_BUDGET = 84
RIDS = ('0','1')
require = c.require
clock = c.clock

class TrialCamera(OriginalCamera):
    def start(self):
        env = os.environ.copy()
        env['PYTHONPATH'] = str(c.ROOT)+':'+str(c.ROOT/'scripts')
        env.pop('PYTHONHOME', None)
        env.pop('LD_LIBRARY_PATH', None)
        self.child = subprocess.Popen([
            '/usr/bin/python3', str(c.ROOT/'scripts/producer_m4_continuation_v422.py'),
            '--folder', str(self.folder), '--frames', str(self.count),
        ], cwd=c.ROOT, env=env)
        start = self.ipc.await_file(self.folder/'startup.json', self.child, 30)
        require(start['session']==self.folder.name and start['navigation_authorized'] is False, 'INVALID_STARTUP')
        self.report['startup'] = start
        print('M4 READY', flush=True)

    def finish(self):
        if self.i == self.count:
            c.CameraSession.finish(self)
        else:
            super().finish()


PERIOD_NS = 100_014_000
LEAD_NS = 30_000_000
PHASE_TOLERANCE_NS = 5_000_000


def next_phase(reference, now):
    require(type(reference) is int and 0 <= now-reference <= 500_000_000,
            'INVALID_PHASE_REFERENCE')
    steps = max(1, (now + LEAD_NS - reference)//PERIOD_NS + 1)
    expected = reference + steps*PERIOD_NS
    return expected, expected-LEAD_NS


def physical_activation(response, n):
    require(type(n) is int and 1 <= n <= LIMIT, 'INVALID_ATTEMPT_COUNT')
    require(type(response['physical_move_attempts']) is int and response['physical_move_attempts']==n, 'REMOTE_ATTEMPT_MISMATCH')
    # Reuse the exact approved activation trace checks, adapting only the cumulative count.
    return c.activation_reserve({**response, 'physical_move_attempts':1})


def postcheck(planner, before, a, b, rid):
    metrics = [verify_forward(before, row, rid) for row in (a,b)]
    verify_stationary(a,b)
    for row in (a,b):
        planner.validate_scene(row['robots'])
        require(row['robots'][rid]['y_cm']-before['robots'][rid]['y_cm'] >= .2, 'INSUFFICIENT_Y_PROGRESS')
        require(planner.distance(rid,before['robots'][rid])-planner.distance(rid,row['robots'][rid]) >= .2, 'INSUFFICIENT_TARGET_PROGRESS')
    return metrics


def verify_remote(transport, execution, b, record, n, action_start, health):
    health()
    start = clock()
    c.validate_dispatch(b['sensor_timestamp_ns'], start)
    timing = dict(frame_id=b['frame_id'], sensor_timestamp_ns=b['sensor_timestamp_ns'], verify_start_ns=start,
                  frame_age_ms=(start-b['sensor_timestamp_ns'])/1e6,
                  stop_to_verify_ms=(start-execution['stop_ns'])/1e6)
    record['verify_timing'] = timing
    response = transport.send('VERIFY',command_id=execution['command_id'],visual_session=b['session'],
                              frame_id=b['frame_id'],visual_stop_verified=True)
    ack = clock()
    record['verify_response'] = response
    timing.update(verify_ack_ns=ack, verify_rtt_ms=(ack-start)/1e6,
                  frame_age_at_ack_ms=(ack-b['sensor_timestamp_ns'])/1e6,
                  action_send_to_verify_ack_ms=(ack-action_start)/1e6)
    require(response['completed_pulses']==n, 'REMOTE_VERIFICATION_MISMATCH')
    require(0<=timing['frame_age_at_ack_ms']<=500 and 0<=timing['action_send_to_verify_ack_ms']<2000, 'VERIFY_WINDOW_NOT_DEMONSTRATED')
    print('VERIFY TIMING:',json.dumps(timing),flush=True)


def self_test():
    # Standard-library activation contracts; not physical testing.
    response = dict(simulated=False, software_stopped=True, disarmed=True,
                    activation=dict(available=True,activation_valid=True,authorization_expired=False,
                                    pwm_first_on_ns=10,pwm_all_on_ns=20,authorization_deadline_ns=30,stop_completed_ns=40))
    count = 0
    for n in range(1,LIMIT+1):
        require(physical_activation({**response,'physical_move_attempts':n},n)==10/1e6,'SELF_TEST_ACTIVATION')
        count += 1
    good = {**response,'physical_move_attempts':5}
    for bad,n in [({**good,'simulated':True},5),(good,4),(good,6),
                  ({**good,'physical_move_attempts':True},1),(good,0),
                  ({**good,'activation':{**good['activation'],'authorization_expired':True}},5),
                  ({**good,'activation':{**good['activation'],'pwm_all_on_ns':30}},5),
                  ({**good,'software_stopped':False},5)]:
        try: physical_activation(bad,n)
        except RuntimeError: pass
        else: raise AssertionError('UNEXPECTED_ACTIVATION_ACCEPTANCE')
        count += 1
    print(f'EXP64D ACTIVATION CONTRACTS: {count}/{count} PASS')
    print('PHYSICAL COMMANDS SENT: 0')


def run(args):
    hashes = {**extended.HASHES,
              'scripts/validar_missao_prolongada_v422.py':'0c69446e16653f06c753bd3f31e4240a4512ed44b45aced9591b00f65160aa81',
              'scripts/producer_m4_extended_v422.py':'42d967d0a15853893ce41da059d3fe81211cf525e5e4c7a4009cde268f5648cd',
              'scripts/preflight_exp64d_v422.py':'0cb97ca83653f36d94b2136512ef96fefbfbd5a838f2be10b5ae6958f5662ba6',
              'scripts/run_cooperative_mission_v422.py':'47f69ed28da8a29b7afa1bd4303b2c1749850234809cf3bb924163abcbe57c51'}
    hashes.update({
        'scripts/validar_exp64d2_integrado_v422.py': '806df1d41d6ef455a614a2bf428bb89a81199804ed9706ae20093baf4654d7df',
        'scripts/run_cooperative_mission_exp64d_v422_r1.py': '783a6af15bd3dff987f56dadc499321ef4e7d54678b64d95f246419e72f17dbb',
        'scripts/producer_m4_continuation_v422.py': '7bc5b1167c8df171991e6f39119ba441a473fd67e51be58bf968b7f34def9f17',
        'src/navigation/mission_planner_continuation_v422.py': '40af2ab905e1268315e31d4d4123ab3cb4415ffc5fa711c9227008ed56c6b5a2',
    })
    for name,sha in hashes.items(): require(c.digest(c.ROOT/name)==sha,'SOURCE_CHANGED:'+name)
    ipc,g,sup,targets,observed,bodies,motion,sources = c.prepare()
    sources.update(hashes)
    sim = ipc.verified(c.EVIDENCE/p.SIM,p.SIM_SHA)
    physical = ipc.verified(c.EVIDENCE/extended.C_REPORT,extended.C_SHA)
    flat = ipc.verified(c.EVIDENCE/extended.FLAT_REPORT,extended.FLAT_SHA)
    yolo = ipc.verified(c.EVIDENCE/p.YOLO,p.YOLO_SHA)
    preliminary = ipc.verified(c.EVIDENCE/PRELIMINARY,PRELIMINARY_SHA)
    require(sim['result']=='PASS' and sim['cleanup_completed'] is True and sim['actual_robots_stationary'] is True and sim['physical_commands_sent']==0 and sim['completed_frames']==34 and sim['budget']['completed']==EXPECTED_COUNTS and sim['complete_response']['simulated'] is True and sim['complete_response']['trial_completed'] is True,'INVALID_SIMULATION')
    require(physical['result']=='PASS' and physical['cleanup_completed'] is True and physical['completed_pulses']=={'0':2,'1':2},'INVALID_PHYSICAL_BASELINE')
    require(flat['summary']['unique_detections']==5 and flat['navigation_authorized'] is False,'INVALID_FLAT_BASELINE')
    require(yolo['target_summary']['bottle']['samples']==5 and yolo['physical_commands_sent']==0,'INVALID_YOLO_BASELINE')
    planner = ContinuationPlanner(sup,g.predict,motion,bodies,targets,observed,flat['summary']['mean_center_cm'])
    current = copy.deepcopy(planner.scenes['MEASURED'])
    current['coca_cola']['measured_center_cm'] = yolo['target_summary']['bottle']['mean_contact_xy_cm']
    planner.scenes['OBSERVED_CURRENT_M4'] = current
    scene_centers = {n:o['coca_cola']['measured_center_cm'] for n,o in planner.scenes.items()}
    require(len(scene_centers)==3 and all(set(o)=={'coca_cola'} for o in planner.scenes.values()),'INVALID_SCENE_SET')
    require(preliminary['result']=='PASS' and preliminary['cleanup_completed'] is True and preliminary['physical_commands_sent']==0 and preliminary['navigation_authorized'] is False and preliminary['predicted_counts']==EXPECTED_COUNTS and preliminary['script_sha256']==hashes['scripts/preflight_exp64d_v422.py'] and preliminary['simulation_sha256']==p.SIM_SHA and preliminary['physical_baseline_sha256']==extended.C_SHA and preliminary['flat_target_sha256']==extended.FLAT_SHA and preliminary['yolo_sha256']==p.YOLO_SHA and preliminary['scene_centers']==scene_centers and preliminary['goal_center_cm']==list(planner.center),'INVALID_PRELIMINARY')
    require(all(sources.get(k)==v for k,v in preliminary['sources'].items()),'PRELIMINARY_SOURCE_MISMATCH')
    previous=ipc.verified(c.EVIDENCE/BASELINE,BASELINE_SHA)
    require(previous['result']=='PASS' and previous['mode']=='EXECUTE' and previous['cleanup_completed'] is True and previous['completed_pulses']==EXPECTED_COUNTS and previous['physical_move_attempts']==EXPECTED_COUNTS and previous['budget']['pending'] is None and previous['budget']['fault'] is None and previous['budget']['completed']==EXPECTED_COUNTS and previous['remote_final']['trial_completed'] is True and previous['remote_final']['completed_pulses']==5 and previous['navigation_authorized'] is False and previous['mission_goal_verified'] is False,'INVALID_CONTINUATION_BASELINE')
    require(previous['script_sha256']==hashes['scripts/run_cooperative_mission_exp64d_v422_r1.py'] and all(sources.get(k)==v for k,v in previous['sources'].items()),'BASELINE_SOURCE_MISMATCH')
    require(previous['scene_centers']==scene_centers and previous['goal_center_cm']==list(planner.center),'BASELINE_SCENE_MISMATCH')
    historical=previous['final_observation']
    require(historical==previous['rows'][-1] and historical['frame_id']==41 and historical['feedback_checks_pass'] is True,'INVALID_FINAL_OBSERVATION')
    pre_sha = 'fdcfa2343d19d97055a97d8ab71f8666d3d3ceb0427ee77438b7e5481d925fd8'
    pre = ipc.verified(c.EVIDENCE/'exp64d2_preflight_20261212_204308_224710/summary.json', pre_sha)
    require(pre['result']=='PASS' and pre['mode']=='PREFLIGHT' and pre['cleanup_completed'] is True and pre['physical_commands_sent']==0 and pre['navigation_authorized'] is False and pre['completed_frames']==3, 'INVALID_PREFLIGHT')
    preflight_sources = dict(sources)
    del preflight_sources['scripts/validar_exp64d2_integrado_v422.py']
    require(c.digest(c.ROOT/'scripts/run_cooperative_mission_exp64d2_v422_r1.py') == pre['script_sha256'], 'PREFLIGHT_SCRIPT_CHANGED')
    require(pre['script_sha256']=='af7d2a8e70b24aa1a5689f9899511c08344f23acdd1abd183b7c84622daaba19' and pre['sources']==preflight_sources and pre['baseline_sha256']==BASELINE_SHA and pre['scene_centers']==scene_centers and pre['goal_center_cm']==list(planner.center) and pre['scales']==SCALES, 'PREFLIGHT_MISMATCH')
    require(set(pre['cases'])=={'predicted_pose','amplified_pose'} and all(q['counts']=={'0':LIMIT,'1':LIMIT} and not q['blocked'] for q in pre['cases'].values()), 'PREFLIGHT_PROGRESSION_INVALID')
    integrated_sha = 'ca7e4bec496aec22625d83cf3a71c2f8d47c028b576a3c8237bb107638088ebd'
    integrated = ipc.verified(c.EVIDENCE/'exp64d2_integrated_simulated_20261212_205634_277779/summary.json', integrated_sha)
    require(c.digest(c.ROOT/'scripts/validar_exp64d2_integrado_v422_r2.py') == integrated['script_sha256'] == 'd72abb84b98f4957dcacfdb84f4f6c33381d9ca4e2978bfbf77e95b77aec3b79','INTEGRATED_SCRIPT_CHANGED')
    require(integrated['sources']==sources and integrated['baseline_sha256']==BASELINE_SHA and integrated['preflight_sha256']==pre_sha and integrated['scene_centers']==scene_centers and integrated['goal_center_cm']==list(planner.center) and integrated['scales']==SCALES,'INTEGRATED_BINDING')
    require(integrated['result']=='PASS' and integrated['cleanup_completed'] is True and integrated['actual_robots_stationary'] is True and integrated['physical_commands_sent']==0 and integrated['navigation_authorized'] is False and integrated['synthetic_motion'] is True and integrated['completed_frames']==74 and integrated['budget']['completed']==dict.fromkeys(RIDS,LIMIT) and integrated['budget']['fault'] is None and integrated['complete_response']['simulated'] is True and integrated['complete_response']['trial_completed'] is True,'INVALID_INTEGRATED')
    sources.update({'scripts/validar_exp64d2_integrado_v422_r2.py':integrated['script_sha256'], 'scripts/run_cooperative_mission_exp64d2_v422_r1.py':pre['script_sha256']})
    sha=c.digest(Path(__file__))
    if args.execute:
        require(args.preflight_report is not None and args.preflight_sha256 is not None,'REVIEWED_PREFLIGHT_REQUIRED')
        path=args.preflight_report.resolve()
        require(path.parent.parent==c.EVIDENCE.resolve() and path.parent.name.startswith('exp64d2_physical_preflight_') and path.name=='summary.json','INVALID_PREFLIGHT_PATH')
        pre=ipc.verified(path,args.preflight_sha256)
        require(pre['result']=='PASS' and pre['mode']=='PREFLIGHT' and pre['script_sha256']=='6a25887156bf5c4d05670281f77ceb1952a0d612b28be88e336ff10fc624da96' and pre['sources']==sources and pre['baseline_sha256']==BASELINE_SHA and pre['integrated_sha256']==integrated_sha and pre['validation_preflight_sha256']==pre_sha and pre['scene_centers']==scene_centers and pre['goal_center_cm']==list(planner.center) and pre['scales']==SCALES and pre['cleanup_completed'] is True and pre['physical_move_attempts']==dict.fromkeys(RIDS,0) and pre['navigation_authorized'] is False and pre['completed_frames']==3,'PHYSICAL_PREFLIGHT_MISMATCH')
        require(set(pre['cases'])=={'predicted_pose','amplified_pose'} and all(q['counts']==dict.fromkeys(RIDS,LIMIT) and not q['blocked'] for q in pre['cases'].values()),'PHYSICAL_PREFLIGHT_PROGRESSION')
        print('REQUIRED: level contained arena, clear movement area, operator present, independent immediate motor power cutoff for BOTH robots; battery protection checked; Pi4 USB-C disconnected; no concurrent motor controllers; camera, markers and physical positions verified; cup physically absent, flat marker secured, Coca-Cola unchanged; no new obstacles; video ready.')
        print('EXPERIMENTAL ONLY: no certified stopping/uncertainty bounds; max ten impulses per robot, no retry.')
        require(input('Type SUPERVISED EXP64D2 V422: ')=='SUPERVISED EXP64D2 V422','OPERATOR_AUTHORIZATION_DENIED')
    else:
        require(input('Both motor powers physically disabled; no motion server; cup removed, flat marker secured, Coca-Cola and camera geometry unchanged, arena clear. Type READY: ')=='READY','OPERATOR_CONFIRMATION_DENIED')
    mode='EXECUTE' if args.execute else 'PREFLIGHT'
    folder=c.EVIDENCE/('exp64d2_physical_'+mode.lower()+'_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    folder.mkdir(mode=0o700)
    budget=MissionBudget(LIMIT)
    report=dict(experiment='EXP64D2_PHYSICAL_ITERATIVE_SYNC',mode=mode,result='FAIL',error=None,script_sha256=sha,sources=sources,
                baseline_sha256=BASELINE_SHA,integrated_sha256=integrated_sha,validation_preflight_sha256=pre_sha,scales=SCALES,simulation_sha256=p.SIM_SHA,flat_target_sha256=extended.FLAT_SHA,yolo_sha256=p.YOLO_SHA,preliminary_sha256=PRELIMINARY_SHA,preflight_sha256=args.preflight_sha256 if args.execute else None,scene_centers=scene_centers,goal_center_cm=list(planner.center),rows=[],actions=[],physical_move_attempts=budget.attempts,completed_pulses=budget.completed,
                navigation_authorized=False,mission_goal_verified=False,physical_stopping_bound_certified=False,continuous_corridor_validated=False,
                uncertainty_bound_certified=False,scene_assumed_unchanged_operator_checked=True,objects_live_redetected=False,cleanup_completed=False)
    cam=TrialCamera(ipc,folder,FRAME_BUDGET,report)
    def read(cutoff,health=None):
        row=cam.read(cutoff,health)
        planner.validate_scene(row['robots'])
        return row
    def pair(cutoff,health=None):
        a=read(cutoff,health); b=read(a['sensor_timestamp_ns']+c.PAIR_NS,health)
        verify_stationary(a,b)
        return a,b
    def interrupted(signum,frame): raise KeyboardInterrupt('SIGNAL:'+str(signum))
    handlers={s:signal.signal(s,interrupted) for s in (signal.SIGTERM,signal.SIGHUP)}
    try:
        with ExitStack() as stack:
            stack.callback(cam.close); cam.start()
            if not args.execute:
                a,last=pair(clock()); verify_stationary(historical,a); verify_stationary(historical,last)
                report['initial_observation']=last
                report['cases']={endpoint:simulate(planner,last['robots'],endpoint) for endpoint in ('predicted_pose','amplified_pose')}
                require(all(q['counts']==dict.fromkeys(RIDS,LIMIT) and not q['blocked'] for q in report['cases'].values()),'TEN_CYCLE_PROGRESSION_NOT_DEMONSTRATED')
                final=read(clock()); verify_stationary(a,final); verify_stationary(historical,final); report['final_observation']=final
                cam.finish()
            else:
                a,b=pair(clock()); verify_stationary(pre['initial_observation'],a); verify_stationary(pre['initial_observation'],b); verify_stationary(historical,b)
                from src.execution.cooperative_mission_transport_v421 import CooperativeTransport
                from src.execution.thymio_physical import ThymioPhysicalAdapter
                from src.execution.thymio_cooperative_telemetry_v421 import CooperativeTelemetryCapture
                from scripts.run_cooperative_physical_trial_v421 import execute_thymio,execute_keyestudio,thymio_stopped
                transport=CooperativeTransport(port=18772)
                adapter=ThymioPhysicalAdapter(); capture=CooperativeTelemetryCapture()
                stack.callback(transport.close); stack.callback(capture.close); capture.install(); stack.callback(adapter.close)
                status=adapter.connect(); capture.bind_controller(adapter.controller)
                require(status['stopped'] is True and status['executor_loaded'] is True,'THYMIO_INITIAL_STATE_INVALID')
                thymio_stopped(adapter,capture)
                print('THYMIO STOPPED. Start only physical Pi4 server, then type CONNECT PHYSICAL.',flush=True)
                require(input()=='CONNECT PHYSICAL','CONNECT_CANCELLED')
                session_start=clock(); deadline=session_start+175_000_000_000
                transport.connect()
                with transport.lock: transport.stream=c.PhysicalStream(transport.stream)
                def health():
                    transport.check_health(); require(clock()<deadline,'MISSION_TIMEOUT')
                def both_stopped():
                    health(); p=transport.send('HEARTBEAT')
                    require(all(p.get(k) is True for k in ('healthy','disarmed','software_stopped')),'REMOTE_NOT_STOPPED')
                    t=thymio_stopped(adapter,capture); health(); return t
                both_stopped(); a,last=pair(clock(),health)
                verify_stationary(pre['initial_observation'],a); verify_stationary(pre['initial_observation'],last)
                verify_stationary(historical,last)
                require(transport.physical_attempts==0,'INITIAL_REMOTE_COUNTER')
                report['initial_observation']=last; budget.start()
                for cycle in range(1,LIMIT+1):
                    for rid in RIDS:
                        if not budget.available(rid): continue
                        both_stopped()
                        planning=read(clock(),health); verify_stationary(last,planning)
                        if rid=='1' and planner.distance(rid,planning['robots'][rid])<=2:
                            budget.block(rid,'ESTIMATED_GOAL_REGION'); last=planning; continue
                        d=planner.decide(rid,planning['robots'])
                        if d['action']=='STOP':
                            budget.block(rid,d['reason']); last=planning; print('CONSERVATIVE STOP:',rid,d['reason'],flush=True); continue
                        rec=dict(cycle=cycle,robot_id=rid,before=planning,decision=d,result='PENDING'); report['actions'].append(rec)
                        if rid=='1':
                            health()
                            reference=planning['sensor_timestamp_ns']
                            expected_sensor,scheduled_start=next_phase(reference,clock())
                            sync=dict(reference_ns=reference,expected_sensor_ns=expected_sensor,scheduled_start_ns=scheduled_start)
                            rec['sync']=sync
                            while clock()<scheduled_start:
                                health()
                                remaining=scheduled_start-clock()
                                if remaining>0: time.sleep(min(remaining/1e9,.002))
                            health(); start=clock()
                            sync.update(challenge_start_ns=start,schedule_lateness_ms=(start-scheduled_start)/1e6)
                            require(0<=start-scheduled_start<=PHASE_TOLERANCE_NS,'CHALLENGE_SCHEDULE_MISSED')
                            grant=transport.send('CHALLENGE'); received=clock()
                            sync.update(challenge_ack_ns=received,challenge_rtt_ms=(received-start)/1e6)
                            require(grant['ttl_ms']==500 and isinstance(grant['nonce'],str) and grant['nonce'],'INVALID_GRANT')
                            before=read(received,health); sensor=before['sensor_timestamp_ns']
                            sync.update(sensor_ns=sensor,frame_id=before['frame_id'],phase_error_ms=(sensor-expected_sensor)/1e6,ack_to_sensor_ms=(sensor-received)/1e6)
                            require(sensor>received and abs(sensor-expected_sensor)<PHASE_TOLERANCE_NS,'EXPECTED_SENSOR_PHASE_MISSED')
                            verify_stationary(planning,before)
                            t0=clock(); d=planner.decide(rid,before['robots']); rec['decision_ms']=(clock()-t0)/1e6
                            require(d['action']=='FORWARD','CANDIDATE_REJECTED_AFTER_CHALLENGE:'+d['reason'])
                            require(planner.distance(rid,before['robots'][rid])>2,'GOAL_REGION_AFTER_CHALLENGE')
                        else:
                            before=planning
                        rec.update(before=before,decision=d)
                        require(d['candidate_accepted'] is True and d['conservative_pass'] is True and d['physical_motion_authorized'] is False and d['navigation_authorized'] is False and set(d['evaluations'])==set(d['amplified_evaluations'])==set(planner.scenes),'INVALID_DECISION')
                        health(); require(adapter.status()['stopped'] is True,'THYMIO_STOP_NOT_CONFIRMED')
                        now=clock()
                        if rid=='1':
                            sync.update(dispatch_check_ns=now,raw_remaining_ms=(start+500_000_000-now)/1e6,dispatch_age_ms=(now-sensor)/1e6)
                            rec['timing']=c.validate_dispatch(sensor,now,start,received)
                            print('SYNC TIMING:',json.dumps(sync),flush=True)
                            rec['final_dispatch_timing']=c.validate_dispatch(sensor,clock(),start,received)
                        else:
                            rec['timing']=c.validate_dispatch(before['sensor_timestamp_ns'],now)
                        budget.claim(rid); action_start=clock()
                        if rid=='0':
                            execution=execute_thymio(adapter,capture,transport,before)
                            rec['execution']=execution; cutoff=max(execution['stop_ns'],both_stopped())
                        else:
                            execution=execute_keyestudio(transport,grant,before); rec['execution']=execution
                            n=budget.attempts['1']; require(transport.physical_attempts==n,'REMOTE_ATTEMPT_MISMATCH')
                            rec['remote_activation_reserve_ms']=physical_activation(execution['response'],n)
                            cutoff=execution['stop_ns']+c.SETTLE_NS
                            while clock()<cutoff: health(); time.sleep(.01)
                        a,b=pair(cutoff,health); rec.update(after1=a,after2=b)
                        rec['motion_metrics']=postcheck(planner,before,a,b,rid)
                        if rid=='1': verify_remote(transport,execution,b,rec,n,action_start,health)
                        both_stopped(); budget.confirm(rid); rec['result']='PASS'; last=b
                        print('CYCLE:',cycle,'ROBOT:',rid,'COMPLETED:',budget.completed[rid],'PASS',flush=True)
                state=budget.finish()
                both_stopped(); a,final=pair(clock(),health); verify_stationary(last,a); verify_stationary(last,final)
                report['final_observation']=final
                require(all(budget.completed[r]>0 for r in RIDS),'COOPERATIVE_PARTICIPATION_NOT_DEMONSTRATED')
                both_stopped(); remote=transport.send('COMPLETE')
                require(remote['trial_completed'] is True and remote['completed_pulses']==budget.completed['1'] and remote['physical_move_attempts']==budget.attempts['1'] and remote['mission_goal_verified'] is False,'REMOTE_COMPLETE_FAILED')
                report.update(remote_final=remote,mission_state=state,session_elapsed_ms=(clock()-session_start)/1e6,target_progress_cm={r:planner.distance(r,report['initial_observation']['robots'][r])-planner.distance(r,final['robots'][r]) for r in RIDS})
                cam.finish()
        report['cleanup_completed']=True; report['result']='PASS'
    except BaseException as exc:
        budget.abort(repr(exc)); report['error']=repr(exc)
        print('ABORT:',report['error'],flush=True)
        if args.execute: print('CUT BOTH MOTOR POWERS; VERIFY STOP; NO AUTOMATIC RETRY',flush=True)
    finally:
        for s,h in handlers.items(): signal.signal(s,h)
        report['budget']=budget.status(); report['completed_frames']=cam.i
        out=folder/'summary.json'; ipc.publish(out,report)
        print(json.dumps({k:v for k,v in report.items() if k not in ('rows','startup','sources','actions','predicted_actions','cases','initial_observation','final_observation')},indent=2))
        print('REPORT:',out,'\nSHA256:',c.digest(out),flush=True)
    return int(report['result']!='PASS')


def main():
    p=argparse.ArgumentParser(description=__doc__); m=p.add_mutually_exclusive_group(required=True)
    m.add_argument('--self-test',action='store_true'); m.add_argument('--preflight',action='store_true'); m.add_argument('--execute',action='store_true')
    p.add_argument('--preflight-report',type=Path); p.add_argument('--preflight-sha256')
    args=p.parse_args(); self_test()
    if args.self_test: return 0
    if args.execute:
        require(c.digest(c.ROOT/'scripts/run_cooperative_mission_exp64d2_physical_candidate_v422.py') == '6a25887156bf5c4d05670281f77ceb1952a0d612b28be88e336ff10fc624da96', 'REVIEWED_CANDIDATE_CHANGED')
        require(args.preflight_report is not None and args.preflight_sha256 == '1f81f621610b69584ab3a63cdf24e3d2b4d455f220460feb8a26878f97806122', 'REVIEWED_PREFLIGHT_REQUIRED')
        require(args.preflight_report.resolve() == (c.EVIDENCE/'exp64d2_physical_preflight_20261212_210253_231687/summary.json').resolve(), 'REVIEWED_PREFLIGHT_PATH_MISMATCH')
    return run(args)

if __name__=='__main__': raise SystemExit(main())

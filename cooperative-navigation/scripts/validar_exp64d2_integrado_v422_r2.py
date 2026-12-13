"""EXP64D2 integrated simulation: live camera and simulated GPIO only."""
import time
import uuid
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
from src.execution.cooperative_mission_transport_v421 import CooperativeTransport
from validar_verify_integrado_v422 import SimulatedStream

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


def main():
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
    initial = copy.deepcopy(pre['initial_observation']['robots'])
    poses = copy.deepcopy(initial)
    require(input('Both motor powers physically disabled; no physical server; cup absent; scene unchanged. Type READY: ')=='READY','OPERATOR_CONFIRMATION_DENIED')
    folder = c.EVIDENCE/('exp64d2_integrated_simulated_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    folder.mkdir(mode=0o700)
    budget = MissionBudget(LIMIT)
    report = dict(experiment='EXP64D2_INTEGRATED_SIMULATED_SYNC',result='FAIL',error=None, physical_commands_sent=0,navigation_authorized=False,mission_goal_verified=False,live_camera=True,synthetic_motion=True,physical_telemetry_exercised=False,script_sha256=c.digest(Path(__file__)),sources=sources,baseline_sha256=BASELINE_SHA,preflight_sha256=pre_sha,scene_centers=scene_centers,goal_center_cm=list(planner.center),scales=SCALES,rows=[],actions=[],initial_synthetic_poses=initial,actual_robots_stationary=False)
    cam = TrialCamera(ipc,folder,FRAME_BUDGET,report)
    transport = CooperativeTransport(port=18770)
    deadline = None
    real_initial = None

    def health():
        transport.check_health()
        require(deadline is not None and clock()<deadline, 'MISSION_TIMEOUT')

    def heartbeat():
        health()
        p = transport.send('HEARTBEAT')
        require(all(p.get(k) is True for k in ('healthy','disarmed','software_stopped')), 'REMOTE_NOT_STOPPED')

    def wait_until(end):
        while clock()<end:
            health()
            time.sleep(.005)

    def read(cutoff):
        row = cam.read(cutoff, health)
        planner.validate_scene(row['robots'])
        if real_initial is not None:
            verify_stationary(real_initial, row)
        return row

    def pair(cutoff):
        a = read(cutoff)
        b = read(a['sensor_timestamp_ns']+c.PAIR_NS)
        verify_stationary(a,b)
        return a,b

    try:
        cam.start()
        require(input()=='CONNECT', 'CONNECT_CANCELLED')
        deadline = clock()+175_000_000_000
        transport.connect()
        with transport.lock:
            transport.stream = SimulatedStream(transport.stream)
        heartbeat()
        require(transport.physical_attempts==0, 'UNEXPECTED_INITIAL_COUNTER')
        real_initial, last = pair(clock())
        verify_stationary(historical,real_initial)
        verify_stationary(historical,last)
        verify_stationary(pre['initial_observation'],real_initial)
        verify_stationary(pre['initial_observation'],last)
        budget.start()
        for cycle in range(1,LIMIT+1):
            for rid in ('0','1'):
                health()
                if not budget.available(rid):
                    continue
                heartbeat()
                planning = read(clock())
                verify_stationary(last,planning)
                decision = planner.decide(rid, poses)
                if decision['action']=='STOP':
                    budget.block(rid, decision['reason'])
                    print('STOP:',rid,decision['reason'],flush=True)
                    continue
                require(decision['candidate_accepted'] is True and decision['conservative_pass'] is True and decision['physical_motion_authorized'] is False, 'INVALID_DECISION')
                require(set(decision['evaluations'])==set(decision['amplified_evaluations'])==set(planner.scenes), 'MISSING_SCENE')
                rec = dict(cycle=cycle, robot_id=rid, decision=decision, result='PENDING', synthetic_before=copy.deepcopy(poses))
                report['actions'].append(rec)
                if rid=='1':
                    health()
                    reference=planning['sensor_timestamp_ns']
                    expected_sensor, scheduled_start=next_phase(reference,clock())
                    sync=dict(reference_ns=reference, expected_sensor_ns=expected_sensor,
                              scheduled_start_ns=scheduled_start)
                    rec['sync']=sync
                    while clock()<scheduled_start:
                        health()
                        remaining=scheduled_start-clock()
                        if remaining>0: time.sleep(min(remaining/1e9,.002))
                    health()
                    start=clock()
                    sync.update(challenge_start_ns=start, schedule_lateness_ms=(start-scheduled_start)/1e6)
                    require(0<=start-scheduled_start<=PHASE_TOLERANCE_NS,'CHALLENGE_SCHEDULE_MISSED')
                    grant=transport.send('CHALLENGE'); received=clock()
                    sync.update(challenge_ack_ns=received, challenge_rtt_ms=(received-start)/1e6)
                    require(grant['ttl_ms']==500 and isinstance(grant['nonce'],str) and grant['nonce'], 'INVALID_GRANT')
                    before=read(received)
                    sensor=before['sensor_timestamp_ns']
                    sync.update(sensor_ns=sensor, frame_id=before['frame_id'],
                                phase_error_ms=(sensor-expected_sensor)/1e6,
                                challenge_to_sensor_ms=(sensor-start)/1e6,
                                ack_to_sensor_ms=(sensor-received)/1e6,
                                frame_age_after_read_ms=(clock()-sensor)/1e6)
                    require(abs(sensor-expected_sensor)<PHASE_TOLERANCE_NS,'EXPECTED_SENSOR_PHASE_MISSED')
                    verify_stationary(planning,before)
                    t0=clock()
                    decision=planner.decide(rid,poses)
                    rec['decision_ms']=(clock()-t0)/1e6
                    require(decision['action']=='FORWARD' and decision['candidate_accepted'] is True and decision['conservative_pass'] is True and decision['physical_motion_authorized'] is False and decision['navigation_authorized'] is False and set(decision['evaluations'])==set(decision['amplified_evaluations'])==set(planner.scenes),'POST_CHALLENGE_DECISION_INVALID')
                    rec['decision']=decision
                    now=clock()
                    sync.update(dispatch_check_ns=now, raw_remaining_ms=(start+500_000_000-now)/1e6,
                                dispatch_age_ms=(now-sensor)/1e6)
                    rec['dispatch_timing']=c.validate_dispatch(sensor,now,start,received)
                    print('SYNC TIMING:',json.dumps(sync),flush=True)
                    cmd=uuid.uuid4().hex
                    action_start=clock()
                    rec['final_dispatch_timing']=c.validate_dispatch(sensor,action_start,start,received)
                    budget.claim(rid)
                    response=transport.send('ACTION', nonce=grant['nonce'], command_id=cmd,
                        action='FORWARD', visual_session=before['session'], frame_id=before['frame_id'], perception_valid=True)
                    stop=clock()
                    rec['remote_action_response']=response
                    n=budget.attempts['1']
                    require(response['simulated'] is True and response['simulated_move_attempts']==n and response['command_id']==cmd and response['software_stopped'] is True and response['disarmed'] is True and transport.physical_attempts==n, 'SIMULATED_ACTION_UNCONFIRMED')
                    a=response['activation']
                    require(a['available'] is True and a['activation_valid'] is True and a['authorization_expired'] is False and 0<a['pwm_first_on_ns']<=a['pwm_all_on_ns']<a['authorization_deadline_ns'] and a['stop_completed_ns']>=a['pwm_all_on_ns'], 'INVALID_ACTIVATION_TRACE')
                    rec['activation_reserve_ms']=(a['authorization_deadline_ns']-a['pwm_all_on_ns'])/1e6
                    cutoff=stop+c.SETTLE_NS
                else:
                    before=planning
                    rec['dispatch_timing']=c.validate_dispatch(before['sensor_timestamp_ns'],clock())
                    budget.claim(rid)
                    # No Thymio connection. Simulate only the duration of a pulse.
                    wait_until(clock()+500_000_000)
                    cutoff=clock()
                rec['live_before_frame']=before['frame_id']
                wait_until(cutoff)
                a,b=pair(cutoff)
                verify_stationary(before,a)
                rec['live_after_frames']=[a['frame_id'],b['frame_id']]
                synthetic=copy.deepcopy(poses)
                synthetic[rid].update(decision['predicted_pose'])
                rec['synthetic_motion_metrics']=verify_forward({'robots':poses},{'robots':synthetic},rid)
                require(planner.distance(rid,poses[rid])-planner.distance(rid,synthetic[rid])>=.2, 'NO_TARGET_PROGRESS')
                planner.validate_scene(synthetic)
                if rid=='1':
                    health()
                    verify_start=clock()
                    c.validate_dispatch(b['sensor_timestamp_ns'],verify_start)
                    v=transport.send('VERIFY',command_id=cmd,visual_session=b['session'],frame_id=b['frame_id'],visual_stop_verified=True)
                    ack=clock()
                    require(v['completed_pulses']==n, 'REMOTE_VERIFICATION_MISMATCH')
                    timing=dict(frame_id=b['frame_id'], frame_age_ms=(verify_start-b['sensor_timestamp_ns'])/1e6,
                                frame_age_at_ack_ms=(ack-b['sensor_timestamp_ns'])/1e6,
                                verify_rtt_ms=(ack-verify_start)/1e6,
                                action_send_to_verify_ack_ms=(ack-action_start)/1e6)
                    rec['verify_timing']=timing
                    require(0<=timing['frame_age_at_ack_ms']<=500 and 0<=timing['action_send_to_verify_ack_ms']<2000, 'VERIFY_WINDOW_NOT_DEMONSTRATED')
                    print('VERIFY TIMING:',json.dumps(timing),flush=True)
                # Simulate prolonged telemetry only AFTER VERIFY, never inside its window.
                wait_until(clock()+2_000_000_000)
                heartbeat()
                poses=synthetic
                rec['synthetic_after']=copy.deepcopy(poses)
                budget.confirm(rid)
                rec['result']='PASS'
                last=b
                print('CYCLE:',cycle,'| ROBOT:',rid,'| COMPLETED:',budget.completed[rid],'| PASS',flush=True)
        state=budget.finish()
        # An unexpected stop is a valid planner outcome, but not a full 2x2 regression pass.
        require(state=='PARTIAL_PROGRESS' and budget.completed=={'0':LIMIT,'1':LIMIT}, 'EXPECTED_TWENTY_PULSE_REGRESSION_NOT_COMPLETED')
        _,final_live=pair(clock())
        verify_stationary(real_initial,final_live)
        heartbeat()
        final=transport.send('COMPLETE')
        require(final['simulated'] is True and final['trial_completed'] is True and final['completed_pulses']==LIMIT and final['simulated_move_attempts']==LIMIT and final['mission_goal_verified'] is False, 'REMOTE_COMPLETE_FAILED')
        report['complete_response']=final
        cam.finish()
        report['actual_robots_stationary']=True
        report['session_elapsed_ms'] = (clock()-(deadline-175_000_000_000))/1e6
        require(clock()<deadline,'MISSION_TIMEOUT')
        report['result']='PASS'
    except (Exception, KeyboardInterrupt) as exc:
        budget.abort(repr(exc))
        report['error']=repr(exc)
        print('ABORT:',report['error'],flush=True)
        if report['actions'] and 'sync' in report['actions'][-1]:
            print('LAST SYNC:',json.dumps(report['actions'][-1]['sync']),flush=True)
    finally:
        errors=[]
        for close in (transport.close,cam.close):
            try:
                close()
            except Exception as exc:
                errors.append(repr(exc))
        report.update(budget=budget.status(), final_synthetic_poses=poses, cleanup_errors=errors, cleanup_completed=not errors,
                      simulated_remote_attempts=transport.physical_attempts, completed_frames=cam.i)
        if errors or transport.fault is not None:
            report['result']='FAIL'
        out=folder/'summary.json'
        ipc.publish(out,report)
        print(json.dumps({k:v for k,v in report.items() if k not in ('rows','startup','sources','actions','initial_synthetic_poses','final_synthetic_poses')},indent=2))
        print('REPORT:',out,'\nSHA256:',c.digest(out),flush=True)
        print('PHYSICAL COMMANDS SENT: 0')
    return int(report['result']!='PASS')


if __name__=='__main__':
    raise SystemExit(main())

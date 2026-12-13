"""EXP64D bounded supervised experimental trial; camera-only preflight required.
Not autonomous authorization or a certified physical safety bound.
"""
import argparse
import copy
import json
import os
import signal
import subprocess
import time
from contextlib import ExitStack
from datetime import datetime
from pathlib import Path

import run_cooperative_two_pulse_trial_v422 as c
import validar_missao_prolongada_v422 as extended
import preflight_exp64d_v422 as p
from validar_missao_prolongada_v422 import IterativeCamera
from src.navigation.mission_budget_v422 import MissionBudget
from src.navigation.physical_feedback_v421 import verify_forward, verify_stationary

PRELIMINARY = 'exp64d_preflight_20261212_135458_637944/summary.json'
PRELIMINARY_SHA = 'ef828b7eb764b032997aec7ad4f2d111bac2c2abeb2c5d9649c9bec7a9d5bbe9'
LIMIT = 5
FRAME_BUDGET = 44
EXPECTED_COUNTS = {'0':5,'1':5}
RIDS = ('0', '1')
require = c.require
clock = c.clock


class TrialCamera(IterativeCamera):
    def start(self):
        env = os.environ.copy()
        env['PYTHONPATH'] = str(c.ROOT)+':'+str(c.ROOT/'scripts')
        env.pop('PYTHONHOME', None)
        env.pop('LD_LIBRARY_PATH', None)
        self.child = subprocess.Popen([
            '/usr/bin/python3', str(c.ROOT/'scripts/producer_m4_extended_v422.py'),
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
    planner = extended.FlatScenePlanner(sup,g.predict,motion,bodies,targets,observed,flat['summary']['mean_center_cm'])
    current = copy.deepcopy(planner.scenes['MEASURED'])
    current['coca_cola']['measured_center_cm'] = yolo['target_summary']['bottle']['mean_contact_xy_cm']
    planner.scenes['OBSERVED_CURRENT_M4'] = current
    scene_centers = {n:o['coca_cola']['measured_center_cm'] for n,o in planner.scenes.items()}
    require(len(scene_centers)==3 and all(set(o)=={'coca_cola'} for o in planner.scenes.values()),'INVALID_SCENE_SET')
    require(preliminary['result']=='PASS' and preliminary['cleanup_completed'] is True and preliminary['physical_commands_sent']==0 and preliminary['navigation_authorized'] is False and preliminary['predicted_counts']==EXPECTED_COUNTS and preliminary['script_sha256']==hashes['scripts/preflight_exp64d_v422.py'] and preliminary['simulation_sha256']==p.SIM_SHA and preliminary['physical_baseline_sha256']==extended.C_SHA and preliminary['flat_target_sha256']==extended.FLAT_SHA and preliminary['yolo_sha256']==p.YOLO_SHA and preliminary['scene_centers']==scene_centers and preliminary['goal_center_cm']==list(planner.center),'INVALID_PRELIMINARY')
    require(all(sources.get(k)==v for k,v in preliminary['sources'].items()),'PRELIMINARY_SOURCE_MISMATCH')
    historical = physical['rows'][-1]
    sha = c.digest(Path(__file__))
    pre = None
    if args.execute:
        require(args.preflight_report is not None and args.preflight_sha256 is not None,'REVIEWED_PREFLIGHT_REQUIRED')
        pre_path=args.preflight_report.resolve()
        require(pre_path.parent.parent==c.EVIDENCE.resolve() and pre_path.parent.name.startswith('exp64d_bounded_preflight_') and pre_path.name=='summary.json','INVALID_PREFLIGHT_PATH')
        pre=ipc.verified(pre_path,args.preflight_sha256)
        require(pre['result']=='PASS' and pre['mode']=='PREFLIGHT' and pre['script_sha256']==sha and pre['sources']==sources and pre['physical_move_attempts']=={'0':0,'1':0} and pre['cleanup_completed'] is True and pre['predicted_counts']==EXPECTED_COUNTS and pre['preliminary_sha256']==PRELIMINARY_SHA and pre['scene_centers']==scene_centers and pre['goal_center_cm']==list(planner.center) and pre['navigation_authorized'] is False,'PREFLIGHT_NOT_COMPATIBLE')
        print('REQUIRED: level contained arena, clear movement area, operator present, independent immediate motor power cutoff for BOTH robots; battery protection checked; Pi4 USB-C disconnected; no concurrent motor controllers; camera, markers and physical positions verified; cup physically absent, flat marker secured, Coca-Cola unchanged; no new obstacles; video ready.')
        print('EXPERIMENTAL ONLY: no certified stopping/uncertainty bounds; max five impulses per robot, no retry.')
        require(input('Type SUPERVISED EXP64D V422: ')=='SUPERVISED EXP64D V422','OPERATOR_AUTHORIZATION_DENIED')
    else:
        require(input('Both motor powers physically disabled; no motion server; cup removed, flat marker secured, Coca-Cola and camera geometry unchanged, arena clear. Type READY: ')=='READY','OPERATOR_CONFIRMATION_DENIED')
    mode='EXECUTE' if args.execute else 'PREFLIGHT'
    folder=c.EVIDENCE/('exp64d_bounded_'+mode.lower()+'_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    folder.mkdir(mode=0o700)
    budget=MissionBudget(LIMIT)
    report=dict(experiment='EXP64D_BOUNDED_PHYSICAL_ITERATIVE',mode=mode,result='FAIL',error=None,script_sha256=sha,sources=sources,
                baseline_sha256=extended.C_SHA,simulation_sha256=p.SIM_SHA,flat_target_sha256=extended.FLAT_SHA,yolo_sha256=p.YOLO_SHA,preliminary_sha256=PRELIMINARY_SHA,preflight_sha256=args.preflight_sha256 if args.execute else None,scene_centers=scene_centers,goal_center_cm=list(planner.center),rows=[],actions=[],physical_move_attempts=budget.attempts,completed_pulses=budget.completed,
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
                poses=copy.deepcopy(last['robots']); prediction=[]; blocked={}; counts=dict.fromkeys(RIDS,0)
                for cycle in range(1,LIMIT+1):
                    for rid in RIDS:
                        if rid in blocked: continue
                        if rid=='1' and planner.distance(rid,poses[rid])<=2:
                            blocked[rid]='ESTIMATED_GOAL_REGION'; continue
                        d=planner.decide(rid,poses)
                        if d['action']=='STOP': blocked[rid]=d['reason']; continue
                        require(set(d['evaluations'])==set(planner.scenes),'MISSING_SCENE')
                        poses[rid].update(d['predicted_pose']); planner.validate_scene(poses); counts[rid]+=1
                        prediction.append(dict(cycle=cycle,robot_id=rid,decision=d))
                        print('PREDICTED:',cycle,rid,'MARGIN:',d['conservative_margin_cm'],flush=True)
                require(counts==EXPECTED_COUNTS,'FIVE_CYCLE_PROGRESSION_NOT_DEMONSTRATED')
                final=read(clock()); verify_stationary(a,final); report['final_observation']=final
                report.update(predicted_counts=counts,predicted_blocked=blocked,predicted_actions=prediction,synthetic_prediction_only=True)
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
                        if rid=='1':
                            start=clock(); grant=transport.send('CHALLENGE'); received=clock()
                            require(grant['ttl_ms']==500 and isinstance(grant['nonce'],str) and grant['nonce'],'INVALID_GRANT')
                            before=read(received,health); verify_stationary(planning,before)
                            d=planner.decide(rid,before['robots'])
                            # No cancellation in V421: a rejection after CHALLENGE revokes this session, never dispatches.
                            require(d['action']=='FORWARD','CANDIDATE_REJECTED_AFTER_CHALLENGE:'+d['reason'])
                            require(planner.distance(rid,before['robots'][rid])>2,'GOAL_REGION_AFTER_CHALLENGE')
                        else:
                            before=planning
                        require(d['candidate_accepted'] is True and d['conservative_pass'] is True and d['physical_motion_authorized'] is False and d['navigation_authorized'] is False and set(d['evaluations'])==set(planner.scenes),'INVALID_DECISION')
                        rec=dict(cycle=cycle,robot_id=rid,before=before,decision=d,result='PENDING'); report['actions'].append(rec)
                        health(); require(adapter.status()['stopped'] is True,'THYMIO_STOP_NOT_CONFIRMED')
                        rec['timing']=c.validate_dispatch(before['sensor_timestamp_ns'],clock(),start,received) if rid=='1' else c.validate_dispatch(before['sensor_timestamp_ns'],clock())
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
        print(json.dumps({k:v for k,v in report.items() if k not in ('rows','startup','sources','actions','predicted_actions','initial_observation','final_observation')},indent=2))
        print('REPORT:',out,'\nSHA256:',c.digest(out),flush=True)
    return int(report['result']!='PASS')


def main():
    p=argparse.ArgumentParser(description=__doc__); m=p.add_mutually_exclusive_group(required=True)
    m.add_argument('--self-test',action='store_true'); m.add_argument('--preflight',action='store_true'); m.add_argument('--execute',action='store_true')
    p.add_argument('--preflight-report',type=Path); p.add_argument('--preflight-sha256')
    args=p.parse_args(); self_test()
    if args.self_test: return 0
    return run(args)

if __name__=='__main__': raise SystemExit(main())

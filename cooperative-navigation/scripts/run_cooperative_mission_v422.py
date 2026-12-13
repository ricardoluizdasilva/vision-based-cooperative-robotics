"""EXP64C bounded supervised iterative trial; default is offline/live preflight.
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
from validar_missao_iterativa_v422 import IterativeCamera, HASHES, BASE, BASE_SHA, OFFLINE, OFFLINE_SHA, M4, M4_SHA
from src.navigation.mission_budget_v422 import MissionBudget
from src.navigation.mission_planner_v422 import MissionPlannerV422
from src.navigation.physical_feedback_v421 import verify_forward, verify_stationary

B_REPORT = 'exp64b_iterative_simulated_20261212_125551_157502/summary.json'
B_SHA = 'f91fb9848f34e880a9520a09aa48fe7f8ab0083389b11f0c954f888edf8be89a'
B_SCRIPT_SHA = 'a0d541e35d58db4ebf1ca950b6e4c3eb922bdc0e13e8bea40c8f4400b9cc527f'
LIMIT = 2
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
            '/usr/bin/python3', str(c.ROOT/'scripts/producer_m4_iterative_v422.py'),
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
    # Isolated count and activation checks; no device connections.
    response = dict(simulated=False, software_stopped=True, disarmed=True, physical_move_attempts=2,
                    activation=dict(available=True,activation_valid=True,authorization_expired=False,
                                    pwm_first_on_ns=10,pwm_all_on_ns=20,authorization_deadline_ns=30,stop_completed_ns=40))
    require(physical_activation(response,2)==10/1e6,'SELF_TEST_ACTIVATION')
    for bad,n in [({**response,'simulated':True},2),(response,1),(response,3),({**response,'physical_move_attempts':True},1)]:
        try: physical_activation(bad,n)
        except RuntimeError: pass
        else: raise AssertionError('UNEXPECTED_ACTIVATION_ACCEPTANCE')
    print('EXP64C ACTIVATION CONTRACTS: 5/5 PASS')
    print('PHYSICAL COMMANDS SENT: 0')


def run(args):
    hashes = {**HASHES, 'scripts/validar_missao_iterativa_v422.py':B_SCRIPT_SHA}
    for name,sha in hashes.items(): require(c.digest(c.ROOT/name)==sha,'SOURCE_CHANGED:'+name)
    ipc,g,sup,targets,observed,bodies,motion,sources = c.prepare()
    sources.update(hashes)
    base = ipc.verified(c.EVIDENCE/BASE,BASE_SHA)
    offline = ipc.verified(c.EVIDENCE/OFFLINE,OFFLINE_SHA)
    m4 = ipc.verified(c.EVIDENCE/M4,M4_SHA)
    sim = ipc.verified(c.EVIDENCE/B_REPORT,B_SHA)
    require(base['result']=='PASS' and base['completed_pulses']=={'0':1,'1':1},'INVALID_BASELINE')
    require(offline['result']=='PASS' and m4['result']=='PASS' and sim['result']=='PASS' and sim['actual_robots_stationary'] is True and sim['physical_commands_sent']==0 and sim['budget']['completed']=={'0':2,'1':2},'INVALID_REGRESSION_BASELINE')
    historical = sim['rows'][-1]
    sha = c.digest(Path(__file__))
    pre = None
    if args.execute:
        require(args.preflight_report is not None and args.preflight_sha256 is not None,'REVIEWED_PREFLIGHT_REQUIRED')
        p=args.preflight_report.resolve()
        require(p.parent.parent==c.EVIDENCE.resolve() and p.parent.name.startswith('exp64c_preflight_') and p.name=='summary.json','INVALID_PREFLIGHT_PATH')
        pre=ipc.verified(p,args.preflight_sha256)
        require(pre['result']=='PASS' and pre['mode']=='PREFLIGHT' and pre['script_sha256']==sha and pre['sources']==sources and pre['physical_move_attempts']=={'0':0,'1':0} and pre['cleanup_completed'] is True,'PREFLIGHT_NOT_COMPATIBLE')
        print('REQUIRED: level contained arena, clear movement area, operator present, independent immediate motor power cutoff for BOTH robots; battery protection checked; Pi4 USB-C disconnected; no concurrent motor controllers; camera, markers, objects and physical positions verified; video ready.')
        print('EXPERIMENTAL ONLY: no certified stopping/uncertainty bounds; max two impulses per robot, no retry.')
        require(input('Type SUPERVISED EXP64C V422: ')=='SUPERVISED EXP64C V422','OPERATOR_AUTHORIZATION_DENIED')
    else:
        require(input('Both motor powers physically disabled; fixed scene and measured positions checked. Type READY: ')=='READY','OPERATOR_CONFIRMATION_DENIED')
    mode='EXECUTE' if args.execute else 'PREFLIGHT'
    folder=c.EVIDENCE/('exp64c_'+mode.lower()+'_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    folder.mkdir(mode=0o700)
    budget=MissionBudget(LIMIT)
    planner=MissionPlannerV422(sup,g.predict,motion,bodies,targets,observed)
    report=dict(experiment='EXP64C_BOUNDED_PHYSICAL_ITERATIVE',mode=mode,result='FAIL',error=None,script_sha256=sha,sources=sources,
                baseline_sha256=BASE_SHA,simulation_sha256=B_SHA,rows=[],actions=[],physical_move_attempts=budget.attempts,completed_pulses=budget.completed,
                navigation_authorized=False,mission_goal_verified=False,physical_stopping_bound_certified=False,continuous_corridor_validated=False,
                uncertainty_bound_certified=False,scene_assumed_unchanged_operator_checked=True,objects_live_redetected=False,cleanup_completed=False)
    cam=TrialCamera(ipc,folder,18,report)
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
                for cycle in (1,2):
                    for rid in RIDS:
                        if rid in blocked: continue
                        d=planner.decide(rid,poses)
                        if d['action']=='STOP': blocked[rid]=d['reason']; continue
                        poses[rid].update(d['predicted_pose']); planner.validate_scene(poses); counts[rid]+=1
                        prediction.append(dict(cycle=cycle,robot_id=rid,decision=d))
                        print('PREDICTED:',cycle,rid,'MARGIN:',d['conservative_margin_cm'],flush=True)
                require(all(counts[r]>0 for r in RIDS),'NO_INITIAL_COOPERATIVE_PROGRESSION')
                report.update(predicted_counts=counts,predicted_blocked=blocked,predicted_actions=prediction,synthetic_prediction_only=True)
                cam.finish()
            else:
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
                deadline=clock()+175_000_000_000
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
                for cycle in (1,2):
                    for rid in RIDS:
                        if not budget.available(rid): continue
                        both_stopped()
                        planning=read(clock(),health); verify_stationary(last,planning)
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
                        else:
                            before=planning
                        require(d['candidate_accepted'] is True and d['conservative_pass'] is True and d['physical_motion_authorized'] is False,'INVALID_DECISION')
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
                report.update(remote_final=remote,mission_state=state,target_progress_cm={r:planner.distance(r,report['initial_observation']['robots'][r])-planner.distance(r,final['robots'][r]) for r in RIDS})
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

"""EXP65E: live stationary camera + virtual motion + remote simulated GPIO only.
No physical actuator interface. U1.0 and dimensional extrapolation unvalidated.
"""
import argparse
import copy
import hashlib
import json
import math
import os
import subprocess
import time
import uuid
from datetime import datetime
from pathlib import Path
from planner_exp65e_simulated import build, verified

ROOT = Path(__file__).resolve().parents[1]
EVIDENCE = ROOT / 'evidencias/seguranca/v422'
BASE = 'exp64d2_continuation_12_percent_20261212_213827_159091/summary.json'
R2 = 'exp64d2_integrated_simulated_20261212_205634_277779/summary.json'
B = 'exp65b_offline_20261212_220145/summary.json'
C = 'exp65c_static_reference_20261212_222038_343830/corrected_reference_20261212_222525_767442.json'
D = 'exp65d_protocol_20261212_223434_398536/summary.json'
SHAS = {'base':'1e7b450b7d95f51791b762c0be2fc3bcf748a3e2eb3edf252fefeeeded22d8be', 'r2':'ca7e4bec496aec22625d83cf3a71c2f8d47c028b576a3c8237bb107638088ebd', 'b':'c6030ab37d907a4a0b3aa16a25f657b5340f0a7389e05cd4b7d31249e8e4730f', 'c':'9c76d707f77c03d78748d91612145e8fdd1643feda26072b10311a96810ce4f8', 'd':'6363cbbcd9f3e7a589b9c3eaceb0ec0fbff30941036c26d9c94e7577bef933a7'}
RIDS = ('0','1')

def require(ok, reason):
    if not ok: raise RuntimeError(reason)

def check_pose(a,b):
    for r in RIDS:
        for k in ('x_cm','y_cm','robot_heading_deg'):
            require(abs(a[r][k]-b[r][k])<1e-8, 'VIRTUAL_POSE_REGRESSION:'+r+':'+k)

def offline(repo, base, integrated, reference, mode):
    decide,reached,clearance,distance,estimate=build(repo,integrated)
    poses=copy.deepcopy(base['initial_poses']); counts=dict.fromkeys(RIDS,0); trace=[]
    for cycle in range(1,26):
        for r in RIDS:
            if reached(r,poses[r]): continue
            d=decide(r,poses); require(d is not None,'NO_DECISION')
            counts[r]+=1
            poses[r]=d['predicted_pose' if mode=='nominal' else 'amplified_pose']
            trace.append((r,d,copy.deepcopy(poses)))
        if all(reached(r,poses[r]) for r in RIDS): break
    require(all(reached(r,poses[r]) for r in RIDS),'OFFLINE_GOAL_NOT_REACHED')
    require(counts==reference['counts'] and len(trace)==len(reference['actions']),'COUNT_REGRESSION')
    for (r,d,p),a in zip(trace,reference['actions']):
        require(r==a['robot'] and d['action']==a['action'] and abs(d['margin_cm']-a['margin_cm'])<1e-8,'ACTION_REGRESSION')
        check_pose(p,a['poses'])
    print('OFFLINE REGRESSION:',mode,counts,'PASS',flush=True)
    return trace

def main():
    ap=argparse.ArgumentParser(); ap.add_argument('--mode',choices=('nominal','amplified'),default='nominal'); args=ap.parse_args()
    import run_cooperative_two_pulse_trial_v422 as c
    from validar_exp64d2_integrado_v422_r2 import TrialCamera, next_phase, PHASE_TOLERANCE_NS
    from validar_verify_integrado_v422 import SimulatedStream
    from src.navigation.physical_feedback_v421 import verify_stationary
    from src.execution.cooperative_mission_transport_v421 import CooperativeTransport
    clock=c.clock
    ipc,g,sup,targets,observed,bodies,motion,sources=c.prepare()
    for name,sha in SOURCE_HASHES.items():
        require(c.digest(ROOT/name)==sha,'SOURCE_CHANGED:'+name)
    base=verified(EVIDENCE/BASE,SHAS['base']); integrated=verified(EVIDENCE/R2,SHAS['r2']); b=verified(EVIDENCE/B,SHAS['b']); corrected=verified(EVIDENCE/C,SHAS['c']); protocol=verified(EVIDENCE/D,SHAS['d'])
    require(corrected['frames']==30 and corrected['geometry_pass_frames']==30 and all(corrected['robots'][r]['position_pass_frames']==30 for r in RIDS),'INVALID_STATIC_EVIDENCE')
    require(protocol['physical_commands_sent']==0 and protocol['remote_complete']['trial_completed'] is True,'INVALID_PROTOCOL_EVIDENCE')
    require(b['navigation_authorized'] is False and b['physical_commands_sent']==0,'INVALID_SIMULATION_EVIDENCE')
    reference=b['cases']['HYPOTHETICAL_U1.0_'+args.mode]
    trace=offline(ROOT,base,integrated,reference,args.mode)
    decide,reached,clearance,distance,estimate=build(ROOT,integrated)
    require(input('Both motor supplies OFF; no physical server; fixed scene unchanged. Type READY: ')=='READY','OPERATOR_CANCELLED')
    folder=EVIDENCE/('exp65e_integrated_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')); folder.mkdir(mode=0o700)
    report=dict(experiment='EXP65E_INTEGRATED_SIMULATED',result='FAIL',mode=args.mode,rows=[],actions=[],physical_commands_sent=0,navigation_authorized=False,mission_goal_verified=False,uncertainty_bound_certified=False,rotation_sweep_certified=False,dimensional_prediction_certified=False,live_marker_limits={'0':6,'1':8},virtual_keyestudio_dimensional_limit=12,source_hashes=SOURCE_HASHES,evidence_hashes=SHAS,actual_robots_stationary=False)
    class Camera(TrialCamera):
        def start(self):
            env=os.environ.copy(); env['PYTHONPATH']=str(ROOT)+':'+str(ROOT/'scripts'); env.pop('PYTHONHOME',None); env.pop('LD_LIBRARY_PATH',None)
            self.child=subprocess.Popen(['/usr/bin/python3',str(ROOT/'scripts/producer_exp65e_simulated.py'),'--folder',str(self.folder),'--frames',str(self.count)],cwd=ROOT,env=env)
            start=self.ipc.await_file(self.folder/'startup.json',self.child,30)
            require(start['session']==self.folder.name and start['navigation_authorized'] is False,'INVALID_STARTUP'); self.report['startup']=start
            print('M4 READY. Start simulated server on Pi4, then type CONNECT.',flush=True)
    cam=Camera(ipc,folder,160,report); transport=CooperativeTransport(port=18770)
    poses=copy.deepcopy(base['initial_poses']); counts=dict.fromkeys(RIDS,0); attempts=dict.fromkeys(RIDS,0); initial=None; deadline=None
    def health():
        transport.check_health(); require(deadline is not None and clock()<deadline,'MISSION_TIMEOUT')
    def wait_until(end):
        while clock()<end:
            health(); time.sleep(min(.002,max(0,(end-clock())/1e9)))
    def heartbeat():
        health(); h=transport.send('HEARTBEAT'); require(all(h.get(k) is True for k in ('healthy','disarmed','software_stopped')),'REMOTE_NOT_STOPPED')
    def read(cutoff):
        row=cam.read(cutoff,health)
        verify_stationary({'robots':base['initial_poses']},row)
        if initial is not None: verify_stationary(initial,row)
        for r,lim in [('0',1.),('1',5.)]:
            p=row['robots'][r]; require(math.dist((p['x_cm'],p['y_cm']),corrected['robots'][r]['physical_reference_cm'])<=lim,'CURRENT_POSITION_LIMIT:'+r)
        return row
    def pair(cutoff):
        a=read(cutoff); z=read(a['sensor_timestamp_ns']+c.PAIR_NS); verify_stationary(a,z); return a,z
    try:
        cam.start(); require(input()=='CONNECT','CONNECT_CANCELLED'); deadline=clock()+175_000_000_000
        transport.connect()
        with transport.lock: transport.stream=SimulatedStream(transport.stream)
        heartbeat(); require(transport.physical_attempts==0,'INITIAL_COUNTER')
        initial,last=pair(clock()); index=0
        for cycle in range(1,26):
            for r in RIDS:
                if reached(r,poses[r]): continue
                require(attempts[r]<25,'BUDGET_EXHAUSTED')
                heartbeat(); planning=read(clock()); d=decide(r,poses)
                expected_r,expected_d,expected_pose=trace[index]
                require(r==expected_r and d==expected_d,'LIVE_PLANNER_REGRESSION')
                rec=dict(cycle=cycle,robot_id=r,decision=d,result='PENDING',virtual_before=copy.deepcopy(poses)); report['actions'].append(rec)
                if r=='1':
                    reference_ns = planning['sensor_timestamp_ns']
                    now = clock()
                    require(0 <= now-reference_ns <= 500_000_000,
                            'INVALID_PHASE_REFERENCE')

                    period_ns = 100_014_000
                    lead_ns = 40_000_000

                    steps = max(
                        1,
                        (now + lead_ns - reference_ns)//period_ns + 1
                    )

                    sensor_expected = reference_ns + steps*period_ns
                    start_expected = sensor_expected-lead_ns

                    rec['phase_timing'] = {
                        'reference_ns': reference_ns,
                        'sensor_expected_ns': sensor_expected,
                        'challenge_expected_ns': start_expected,
                        'lead_ms': lead_ns/1e6,
                    }

                    wait_until(start_expected)
                    start = clock()

                    rec['phase_timing']['challenge_start_ns'] = start
                    rec['phase_timing']['schedule_error_ms'] = (
                        start-start_expected
                    )/1e6

                    require(
                        0 <= start-start_expected <= PHASE_TOLERANCE_NS,
                        'CHALLENGE_SCHEDULE_MISSED'
                    )

                    grant = transport.send('CHALLENGE')
                    received = clock()

                    rec['phase_timing']['challenge_received_ns'] = received
                    rec['phase_timing']['challenge_rtt_ms'] = (
                        received-start
                    )/1e6

                    require(grant['ttl_ms']==500,'INVALID_GRANT')

                    before = read(received)
                    sensor = before['sensor_timestamp_ns']

                    rec['phase_timing']['actual_sensor_ns'] = sensor
                    rec['phase_timing']['phase_error_ms'] = (
                        sensor-sensor_expected
                    )/1e6

                    require(
                        abs(sensor-sensor_expected) < PHASE_TOLERANCE_NS,
                        'EXPECTED_SENSOR_PHASE_MISSED'
                    )
                    verify_stationary(planning,before); require(decide(r,poses)==d,'POST_CHALLENGE_DECISION_CHANGED')
                    cmd=uuid.uuid4().hex; action_start=clock(); rec['dispatch_timing']=c.validate_dispatch(sensor,action_start,start,received)
                    attempts[r]+=1
                    response=transport.send('ACTION',nonce=grant['nonce'],command_id=cmd,action=d['action'],visual_session=before['session'],frame_id=before['frame_id'],perception_valid=True); stop=clock(); rec['remote_action_response']=response
                    n=attempts[r]; require(response['simulated'] is True and response['simulated_move_attempts']==n and response['command_id']==cmd and response['software_stopped'] is True and response['disarmed'] is True and transport.physical_attempts==n,'SIMULATED_ACTION_UNCONFIRMED')
                    a=response['activation']; require(a['available'] is True and a['activation_valid'] is True and a['authorization_expired'] is False and 0<a['pwm_first_on_ns']<=a['pwm_all_on_ns']<a['authorization_deadline_ns'] and a['stop_completed_ns']>=a['pwm_all_on_ns'],'INVALID_ACTIVATION_TRACE')
                    rec['activation_reserve_ms']=(a['authorization_deadline_ns']-a['pwm_all_on_ns'])/1e6
                    cutoff=stop+c.SETTLE_NS
                else:
                    before=planning; c.validate_dispatch(before['sensor_timestamp_ns'],clock()); attempts[r]+=1; wait_until(clock()+500_000_000); cutoff=clock()
                wait_until(cutoff); a,z=pair(cutoff); verify_stationary(before,a); rec['live_frames']=[before['frame_id'],a['frame_id'],z['frame_id']]
                new=copy.deepcopy(poses); new[r]=d['predicted_pose' if args.mode=='nominal' else 'amplified_pose']; check_pose(new,expected_pose)
                if r=='1':
                    t=clock(); c.validate_dispatch(z['sensor_timestamp_ns'],t)
                    v=transport.send('VERIFY',command_id=cmd,visual_session=z['session'],frame_id=z['frame_id'],visual_stop_verified=True); ack=clock()
                    require(v['completed_pulses']==n and 0<=ack-z['sensor_timestamp_ns']<=500_000_000 and 0<=ack-action_start<2_000_000_000,'VERIFY_WINDOW_FAILED')
                    rec['verify_timing']=dict(frame_age_at_ack_ms=(ack-z['sensor_timestamp_ns'])/1e6,action_to_ack_ms=(ack-action_start)/1e6)
                poses=new; counts[r]+=1; index+=1; rec.update(result='PASS',virtual_after=copy.deepcopy(poses),other_arrived=reached('1' if r=='0' else '0',poses['1' if r=='0' else '0']))
                print('CYCLE:',cycle,'ROBOT:',r,'ACTION:',d['action'],'COUNTS:',counts,'PASS',flush=True)
            if all(reached(r,poses[r]) for r in RIDS): break
        require(counts==attempts==reference['counts'] and index==len(trace) and all(reached(r,poses[r]) for r in RIDS),'VIRTUAL_MISSION_INCOMPLETE')
        _,last=pair(clock()); heartbeat(); final=transport.send('COMPLETE')
        require(final['simulated'] is True and final['trial_completed'] is True and final['completed_pulses']==counts['1'] and final['simulated_move_attempts']==counts['1'] and final['mission_goal_verified'] is False,'REMOTE_COMPLETE_FAILED')
        report['complete_response']=final; cam.finish(); report['actual_robots_stationary']=True; report['result']='PASS'
    except (Exception,KeyboardInterrupt) as exc:
        report['error']=repr(exc); print('ABORT:',repr(exc),flush=True)
    finally:
        errors=[]
        for close in (transport.close,cam.close):
            try: close()
            except Exception as exc: errors.append(repr(exc))
        if errors or transport.fault is not None: report['result']='FAIL'
        report.update(counts=counts,attempts=attempts,final_virtual_poses=poses,virtual_goal_states={r:reached(r,poses[r]) for r in RIDS},thymio_clearance_cm=clearance(poses['0']),keyestudio_distance_cm=distance('1',poses['1']),cleanup_errors=errors,cleanup_completed=not errors,completed_frames=cam.i,remote_fault=transport.fault)
        out=folder/'summary.json'; ipc.publish(out,report)
        print(json.dumps({k:v for k,v in report.items() if k not in ('rows','actions','startup','source_hashes')},indent=2)); print('REPORT:',out,'SHA256:',c.digest(out)); print('PHYSICAL COMMANDS SENT: 0; NAVIGATION AUTHORIZED: FALSE')
    return int(report['result']!='PASS')

SOURCE_HASHES = {'scripts/planner_exp65e_simulated.py': '5403d48de38c11aa8944700d6dccb00e1a676a4354dd3b84f8c79fd261130b0a', 'scripts/producer_exp65e_simulated.py': 'd468f2578f39b3f5ef68668889ff2a77eea577c57e148c94e6af8baf0f033767', 'scripts/validar_exp64d2_integrado_v422_r2.py': 'd72abb84b98f4957dcacfdb84f4f6c33381d9ca4e2978bfbf77e95b77aec3b79', 'scripts/run_cooperative_two_pulse_trial_v422.py': '9d5fe96c3137c1ae66ebcb4ee255aa00a39f35964cba8a345ba7917e428d5d55', 'scripts/validar_verify_integrado_v422.py': '6c223a45ab783c75180a2a869b078e09847198d5ac9026b003f3909e1bcfc8f8', 'scripts/run_cooperative_mission_exp64d_v422_r1.py': '783a6af15bd3dff987f56dadc499321ef4e7d54678b64d95f246419e72f17dbb', 'src/navigation/geometry_safety_v42105.py': '3c0dbcc215a4cd0a5d6c3eb21cc403f94ee519178ff55d63a5ece576afdc3f54', 'src/navigation/conservative_supervisor_v42105.py': '69c8caf81ad1793c0a664ff7a12cd046f92062f41a22fde08a257c1d4593ea02', 'src/navigation/conservative_supervisor_v422.py': '91974e04ceefa58ea86c4c64d3b2786a2d4aadc3cc720904786830f489a0b7e6', 'src/navigation/experimental_motion_model.py': '7a2fd81cffccef3b72c8503934d0ae95005a771b0533fc3fa3362713c46d9141', 'src/navigation/incremental_controller.py': '34a0098db3251e72c4ae161396dcf939a127d8a9fe4821448b7819514faf247e', 'config/robots/physical_geometry_v42105.json': 'd28dfbe558f3786ffc17f030830cc5b808d757e9847b4f3acb229fe2f47cb8bf', 'config/robots/motion_model_thymio_v409.json': '11e460c5dfc95b3a0d35b9facad9c6891acefe1c1d247c3cd7b436e9c78cb72c', 'config/robots/motion_model_keyestudio_v407.json': 'aa14c50d41824cbac1d2bb685e930f07fa370d2ac5d3718e516703a5e03fb42e'}
if __name__=='__main__': raise SystemExit(main())

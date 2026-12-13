"""EXP64D: live M4, synthetic robot motion, real TCP to simulated GPIO only.
No physical adapter, no physical mode, no automatic retry.
"""
import copy
import json
import os
import subprocess
import sys
import time
import uuid
from datetime import datetime
from pathlib import Path

import run_cooperative_two_pulse_trial_v422 as c
from validar_verify_integrado_v422 import SimulatedStream
from src.execution.cooperative_mission_transport_v421 import CooperativeTransport
from src.navigation.mission_budget_v422 import MissionBudget
from src.navigation.mission_planner_v422 import MissionPlannerV422
from src.navigation.physical_feedback_v421 import verify_forward, verify_stationary

HASHES = {
    'scripts/run_cooperative_two_pulse_trial_v422.py': '9d5fe96c3137c1ae66ebcb4ee255aa00a39f35964cba8a345ba7917e428d5d55',
    'scripts/validar_verify_integrado_v422.py': '6c223a45ab783c75180a2a869b078e09847198d5ac9026b003f3909e1bcfc8f8',
    'scripts/producer_m4_iterative_v422.py': 'd963ddfe0418b232bf5c6e2e0a746759ec59ff7face3c87e9a15d9a6785a6216',
    'src/navigation/mission_budget_v422.py': '3b3d0d0aa6f147f4ce6c98f797d2547c56d6713e9fc65abc76a6b028e1292217',
    'src/navigation/mission_planner_v422.py': '9d3fb369358e04c58a7bf46f010ee83ecff7ce48468466a7194461e2bc95e5e9',
}
BASE = 'exp63dc_execute_20261212_123845_388481/summary.json'
BASE_SHA = 'b9e94b59a9afac55a13daf6b269db1c0502e835be03889323cb67b6df2b00c7a'
OFFLINE = 'exp64a_planner_20261212_124927_670739.json'
OFFLINE_SHA = '87aa863786ea0bf4823c975c48b0ac29d1c2c6721b14da49a1ea0dd565d4d2dd'
M4 = 'exp64a_m4_iterative_20261212_125139_265399/summary.json'
M4_SHA = '4b9ab2f27f18d72d89bfd8daf9f868f0226eb25beb2ee13ece2e7d1a93ce0590'
require = c.require
clock = c.clock


class IterativeCamera(c.CameraSession):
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
        require(start['session'] == self.folder.name and start['navigation_authorized'] is False, 'INVALID_STARTUP')
        self.report['startup'] = start
        print('M4 READY. Start SIMULATED server on Pi4 port 18770, then type CONNECT.', flush=True)

    def finish(self):
        require(0 < self.i < self.count, 'INVALID_EARLY_FINISH_COUNT')
        self.ipc.publish(self.folder/'finish.json', dict(session=self.folder.name, completed_frames=self.i, diagnostic_only=True))
        ack = self.ipc.await_file(self.folder/'finished.json', self.child, 5)
        require(ack['session'] == self.folder.name and ack['completed_frames'] == self.i and ack['navigation_authorized'] is False, 'INVALID_FINISH_RESPONSE')
        require(self.child.wait(timeout=5) == 0, 'PRODUCER_FAILED')


LIMIT = 5
C_REPORT = 'exp64c_execute_20261212_130417_652895/summary.json'
C_SHA = '0ac1f28e158621fcbff2a962937e4fbaf9a68a09c90d7ddcd2bb63a117798641'
FLAT_REPORT = 'exp64d_flat_target_20261212_132616_811679/chromatic_recovery_20261212_132934_461707/summary.json'
FLAT_SHA = 'd592ea357b227f348f8535dc610cee289b31d0b2c3094e039b480ed7f1872b6c'

class FlatScenePlanner(MissionPlannerV422):
    # Only for the new scene with the cup physically removed.
    def __init__(self, supervisor, predict, motion, bodies, targets, observed, center):
        import math
        super().__init__(supervisor, predict, motion, bodies,
                         {'coca_cola': copy.deepcopy(targets['coca_cola'])},
                         {'coca_cola': copy.deepcopy(observed['coca_cola'])})
        require(len(center)==2 and all(math.isfinite(x) for x in center), 'INVALID_GOAL')
        self.center = tuple(center)

    def distance(self, rid, pose):
        import math
        if rid == '1':
            return math.dist((pose['x_cm'],pose['y_cm']), self.center)
        return super().distance(rid,pose)


def main():
    HASHES['scripts/producer_m4_extended_v422.py'] = '42d967d0a15853893ce41da059d3fe81211cf525e5e4c7a4009cde268f5648cd'
    for name, sha in HASHES.items():
        require(c.digest(c.ROOT/name) == sha, 'SOURCE_CHANGED:'+name)
    ipc, g, sup, targets, observed, bodies, motion, sources = c.prepare()
    base = ipc.verified(c.EVIDENCE/BASE, BASE_SHA)
    offline = ipc.verified(c.EVIDENCE/OFFLINE, OFFLINE_SHA)
    m4 = ipc.verified(c.EVIDENCE/M4, M4_SHA)
    require(base['result']=='PASS' and base['completed_pulses']=={'0':1,'1':1}, 'INVALID_BASELINE')
    require(offline['result']=='PASS' and offline['results']['2']['completed']=={'0':2,'1':2}, 'INVALID_OFFLINE_REPORT')
    require(m4['result']=='PASS' and m4['completed_frames']==12 and m4['producer_sha256']==HASHES['scripts/producer_m4_iterative_v422.py'], 'INVALID_M4_REPORT')
    physical = ipc.verified(c.EVIDENCE/C_REPORT,C_SHA)
    flat = ipc.verified(c.EVIDENCE/FLAT_REPORT,FLAT_SHA)
    require(physical['result']=='PASS' and physical['cleanup_completed'] is True and physical['completed_pulses']=={'0':2,'1':2}, 'INVALID_PHYSICAL_BASELINE')
    require(flat['summary']['unique_detections']==5 and flat['navigation_authorized'] is False, 'INVALID_FLAT_BASELINE')
    planner = FlatScenePlanner(sup,g.predict,motion,bodies,targets,observed,flat['summary']['mean_center_cm'])
    # Model progression starts at the approved historical physical endpoint.
    # Real camera positions remain separate and must stay stationary.
    initial = copy.deepcopy(physical['rows'][-1]['robots'])
    poses = copy.deepcopy(initial)
    require(input('Both motor powers physically disabled; no physical server; cup removed, flat marker fixed, Coca-Cola and arena unchanged, scene clear and reviewed. Type READY: ')=='READY', 'OPERATOR_CONFIRMATION_REQUIRED')
    folder = c.EVIDENCE/('exp64d_extended_simulated_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    folder.mkdir(mode=0o700)
    budget = MissionBudget(LIMIT)
    report = dict(experiment='EXP64D_EXTENDED_SIMULATED', result='FAIL', error=None,
                  physical_commands_sent=0, navigation_authorized=False, mission_goal_verified=False,
                  live_camera=True, synthetic_motion=True, physical_telemetry_exercised=False,
                  script_sha256=c.digest(Path(__file__)), sources={**sources, **HASHES},
                  baseline_sha256=BASE_SHA, offline_sha256=OFFLINE_SHA, m4_sha256=M4_SHA,
                  rows=[], actions=[], initial_synthetic_poses=initial, actual_robots_stationary=False, physical_baseline_sha256=C_SHA, flat_target_sha256=FLAT_SHA, flat_marker_live_redetected=False, goal_center_cm=list(planner.center))
    cam = IterativeCamera(ipc, folder, 44, report)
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
        verify_stationary(physical['rows'][-1],real_initial)
        verify_stationary(physical['rows'][-1],last)
        budget.start()
        for cycle in range(1,LIMIT+1):
            for rid in ('0','1'):
                health()
                if not budget.available(rid):
                    continue
                heartbeat()
                decision = planner.decide(rid, poses)
                if decision['action']=='STOP':
                    budget.block(rid, decision['reason'])
                    print('STOP:',rid,decision['reason'],flush=True)
                    continue
                require(decision['candidate_accepted'] is True and decision['conservative_pass'] is True and decision['physical_motion_authorized'] is False, 'INVALID_DECISION')
                rec = dict(cycle=cycle, robot_id=rid, decision=decision, result='PENDING', synthetic_before=copy.deepcopy(poses))
                report['actions'].append(rec)
                if rid=='1':
                    start=clock(); grant=transport.send('CHALLENGE'); received=clock()
                    require(grant['ttl_ms']==500 and isinstance(grant['nonce'],str) and grant['nonce'], 'INVALID_GRANT')
                    before=read(received)
                    verify_stationary(last,before)
                    rec['dispatch_timing']=c.validate_dispatch(before['sensor_timestamp_ns'],clock(),start,received)
                    budget.claim(rid)
                    cmd=uuid.uuid4().hex
                    action_start=clock()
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
                    before=read(clock())
                    verify_stationary(last,before)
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
        require(state=='PARTIAL_PROGRESS' and budget.completed=={'0':LIMIT,'1':LIMIT}, 'EXPECTED_TEN_PULSE_REGRESSION_NOT_COMPLETED')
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
    finally:
        errors=[]
        for close in (transport.close,cam.close):
            try:
                close()
            except Exception as exc:
                errors.append(repr(exc))
        report.update(budget=budget.status(), final_synthetic_poses=poses, cleanup_errors=errors, cleanup_completed=not errors,
                      simulated_remote_attempts=transport.physical_attempts, completed_frames=cam.i)
        if errors:
            report['result']='FAIL'
        out=folder/'summary.json'
        ipc.publish(out,report)
        print(json.dumps({k:v for k,v in report.items() if k not in ('rows','startup','sources','actions','initial_synthetic_poses','final_synthetic_poses')},indent=2))
        print('REPORT:',out,'\nSHA256:',c.digest(out),flush=True)
        print('PHYSICAL COMMANDS SENT: 0')
    return int(report['result']!='PASS')


if __name__=='__main__':
    sys.exit(main())

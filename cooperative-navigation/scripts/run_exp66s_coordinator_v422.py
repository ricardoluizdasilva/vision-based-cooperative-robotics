"""EXP66S: persistent Aseba confirmation with existing approach geometry.

Preserves all S0 constraints except the explicit Thymio-to-can term. The
EXP66N 2/1 cm model is an experimental hypothesis, not a certified bound.
The Keyestudio is held stopped: its waypoint is not a verified object model.
No physical mission authorization, no rotation, no unattended operation.
"""
import argparse
import copy
import hashlib
import json
import math
import time
from contextlib import ExitStack
from datetime import datetime
from pathlib import Path

import run_exp66l_r3_coordinator_v422 as r3
import run_exp66o_coordinator_v422 as o
import mission_scheduler_exp66o_v422 as scheduler
import thymio_persistent_exp66s as persistent
import run_exp66p_r2_coordinator_v422 as p2

RIDS = ('0', '1')
ROOT, EVIDENCE = r3.ROOT, r3.EVIDENCE
R3_SHA = '997ff08f128af9e5454c8cc9481e5258060669c189e287e1765fdfe5232b553e'
O_SHA = '9db04b95620f641a6b009c3a0093be5fd264b9514022b444699643473bc2f7fe'
TARGET = '0:OBJECT:coca_cola'
GOAL = (8., 12.)
PROFILE = {'conservative': 5., 'final': 2.}
P1_SHA = 'e8290f927d35b3a5e595c7c340bba07f3c46acce2bae616a096e44978f0aaa02'
FAILED_SHA = 'acd69a5c9cf9e57b17385ed1520243c23420697c7279854b1ca338a094691eda'
FAILED_PARENT_SHA = 'ed36fcc2eb093de4ebd2fd5d991207297166acbafb2f3e22152d2bc5fd10f864'
R1_SHA = 'e83225e09d7781e99d83b4fb01ca7fb6319c79541040c5f6a0e9e8988945aa22'
ACK_FAILED_SHA = '312cb50ebf991404b3d27260868ad11aeb919f039e486a834be222546ed1cae5'
ACK_PARENT_SHA = '7cc4c2695eab39a6559388b6359903d43c54290ec5cc11aebb2c81448ced2e5c'


def proximity_goal(clearance):
    return type(clearance) in (float,int) and math.isfinite(clearance) and GOAL[0]<=clearance<=GOAL[1]


def key_hold(row, reference):
    p=row['robots']['1'];q=reference['robots']['1']
    # Additional conservative stationarity screen for the operator-observed goal.
    require(math.hypot(p['x_cm']-q['x_cm'],p['y_cm']-q['y_cm'])<=.5
            and abs(angle(p['robot_heading_deg']-q['robot_heading_deg']))<=3.,'KEYESTUDIO_GOAL_OBSERVATION_STALE')


def recover_prefix(report):
    require(report.get('revision')=='P1' and report.get('script_sha256')==P1_SHA
            and report.get('mode')=='EXECUTE' and report.get('result')=='FAIL'
            and report.get('error')=="TimeoutError('Evento 101 nao recebido.')"
            and report.get('navigation_authorized') is False
            and report.get('mission_goal_verified') is False,'UNEXPECTED_RECOVERY_REPORT')
    require(report['completed_pulses']=={'0':3,'1':0} and report['physical_move_attempts']=={'0':4,'1':0}
            and report['physical_commands_sent']==4,'UNEXPECTED_RECOVERY_COUNTERS')
    require(report['previous_segment']['sha256']==FAILED_PARENT_SHA
            and report['previous_verified_pulses']=={'0':0,'1':5},'UNEXPECTED_RECOVERY_PARENT')
    actions=report['actions']
    require(len(actions)==4 and all(a['robot_id']=='0' and a['action']=='FORWARD' for a in actions)
            and [a['result'] for a in actions]==['PASS','PASS','PASS','PENDING'],'UNEXPECTED_RECOVERY_ACTIONS')
    for a in actions[:3]:
        movement=a['execution']['movement']
        require(movement['ack_received'] is True and movement['done_received'] is True,'PREFIX_NOT_VERIFIED')
        validate_row(a['after2'])
    validate_row(actions[3]['before'])
    return actions[2]['after2']



def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def angle(a):
    return (a+180.)%360.-180.


def target_margin(clearance, robot_u, angular):
    # Measured-center hypothesis: 1 cm target uncertainty, original 2 cm
    # extra clearance and 3 cm additional margin. Motion sweep evaluated below.
    return clearance-robot_u-1.-angular-2.-3.


def validate_row(row):
    require(all(row.get(k) is True for k in ('feedback_checks_pass','experimental_geometry_pass','inside_arena')),
            'INVALID_FEEDBACK')
    require(row.get('navigation_authorized') is False and row.get('localization_valid') is False
            and row.get('physical_commands_sent') == 0, 'NON_SHADOW_INPUT')
    require(set(row['robots'])==set(RIDS), 'INVALID_ROBOT_SET')
    for rid in RIDS:
        p=row['robots'][rid]
        require(p.get('inside_arena') is True and all(type(p.get(k)) in (float,int) and math.isfinite(p[k])
                for k in ('x_cm','y_cm','robot_heading_deg','marker_size_max_error_percent')), 'INVALID_POSE:'+rid)
        require(0<=p['marker_size_max_error_percent']<=r3.LIVE_LIMITS[rid], 'DIMENSION_LIMIT:'+rid)


class Approach:
    def __init__(self, model, profile):
        from src.navigation import conservative_supervisor_v422 as s0
        self.s0=s0; self.model=model; self.profile=profile; self.u=PROFILE[profile]
        require(set(model.scenes)=={'MEASURED','OBSERVED_HISTORICAL','OBSERVED_CURRENT_M4'},'SCENE_SET_CHANGED')
        require(tuple(model.scenes['MEASURED']['coca_cola']['measured_center_cm'])==(29.,84.5)
                and model.scenes['MEASURED']['coca_cola']['nominal_radius_cm']==2.75, 'TARGET_CHANGED')
        self.radius=model.bodies['0'].bounding_radius
        self.angular=2*self.radius*math.sin(math.radians(s0.HEADING_UNCERTAINTY_DEG['0'])/2)
        self.minimum=s0.MINIMUM_RESIDUAL_CM

    def constraints(self, poses):
        values={}
        for name,scene in self.model.scenes.items():
            q=self.s0.evaluate_static(poses,self.model.bodies,scene)
            require(q['physical_motion_authorized'] is False and q['navigation_authorized'] is False,'UNEXPECTED_AUTHORIZATION')
            expected={f'{r}:BOUNDARY' for r in RIDS}|{f'{r}:ROBOT_SEPARATION' for r in RIDS}|{f'{r}:OBJECT:{name}' for r in RIDS for name in scene}
            require(set(q['constraints_cm'])==expected and TARGET in expected,'CONSTRAINT_SET_CHANGED')
            for k,v in q['constraints_cm'].items():
                require(math.isfinite(v),'NONFINITE_CONSTRAINT')
                if k!=TARGET: values[name+':'+k]=v
        values['MEASURED_TARGET_SPECIFIC']=target_margin(self.model.clearance(poses['0']),self.u,self.angular)
        return values

    def static(self,row):
        validate_row(row)
        q=self.constraints(row['robots'])
        require(min(q.values())>=self.minimum,'STATIC_REJECTED:'+min(q,key=q.get))
        return q

    def select(self,row,rid,attempts=0):
        from src.navigation.incremental_controller import Action
        from run_exp66j_offline import SCALES
        require(rid in RIDS and type(attempts) is int and attempts>=0,'INVALID_REQUEST')
        static=self.static(row)
        d=dict(robot_id=rid,proposed_action=None,reason=None,physical_motion_authorized=False,
               navigation_authorized=False,estimated_goal=False,hypothesis_only=True,
               static_margin_cm=min(static.values()),profile=self.profile)
        if rid=='1':
            return 'BLOCKED',dict(d,reason='HOLD_KEYESTUDIO_TARGET_NOT_MODELLED')
        poses=row['robots']; p=poses['0']; clearance=self.model.clearance(p); e=self.model.error('0',p)
        d.update(clearance_cm=clearance,heading_error_deg=e)
        if proximity_goal(clearance):
            return 'GOAL',dict(d,estimated_goal=True,reason='THYMIO_GOAL_ESTIMATED_NOT_CERTIFIED')
        # Goal alignment is not required for the MVP. Moving alignment remains enforced.
        if clearance<=GOAL[1]:
            return 'BLOCKED',dict(d,reason='APPROACH_STOP_CLEARANCE_BELOW_GOAL')
        if abs(e)>12:
            return 'BLOCKED',dict(d,reason='THYMIO_ALIGNMENT_REQUIRES_SEPARATE_VALIDATION')
        ends=[self.model.endpoint('0',p,Action.FORWARD,s) for s in (1.,SCALES['0'])]
        margins=[]
        for end in ends:
            dx=end['x_cm']-p['x_cm'];dy=end['y_cm']-p['y_cm'];dr=angle(end['robot_heading_deg']-p['robot_heading_deg'])
            dist=math.hypot(dx,dy);h=math.radians(p['robot_heading_deg'])
            longitudinal=dx*math.cos(h)+dy*math.sin(h);lateral=-dx*math.sin(h)+dy*math.cos(h)
            if not (.3<=longitudinal<=2.5 and dist<=2.5 and abs(lateral)<=.75 and abs(dr)<=5 and dy>0
                    and 80<=p['robot_heading_deg']<=100 and 80<=end['robot_heading_deg']<=100):
                return 'BLOCKED',dict(d,reason='FORWARD_ENVELOPE')
            if self.model.distance('0',p)-self.model.distance('0',end)<.2 or self.model.clearance(end)<GOAL[0]:
                return 'BLOCKED',dict(d,reason='NO_PROGRESS_OR_GOAL_FLOOR')
            n=self.s0.SUBDIVISIONS
            allowance=(dist+self.radius*abs(math.radians(dr)))/n
            if self.model.clearance(end)-allowance<10.:
                return 'BLOCKED',dict(d,reason='SUPERVISED_10CM_PLANNED_CLEARANCE_FLOOR')
            for i in range(n+1):
                q=copy.deepcopy(poses)
                q['0'].update(x_cm=p['x_cm']+dx*i/n,y_cm=p['y_cm']+dy*i/n,
                              robot_heading_deg=(p['robot_heading_deg']+dr*i/n)%360)
                margins.append(min(self.constraints(q).values())-allowance)
        if min(margins)<self.minimum:
            return 'BLOCKED',dict(d,reason='TARGET_OR_OTHER_MARGIN',minimum_margin_cm=min(margins))
        return 'ACTION',dict(d,reason='EXPERIMENTAL_TARGET_SPECIFIC_FORWARD',proposed_action='FORWARD',
            predicted_pose=ends[0],amplified_pose=ends[1],minimum_margin_cm=min(margins))


def project(plan,row,maximum=30):
    q=copy.deepcopy(row); trace=[]
    for i in range(maximum+1):
        kind,d=plan.select(q,'0',i)
        if kind!='ACTION' or i==maximum:
            return dict(status=kind if i<maximum else 'BUDGET',reason=d['reason'],trace=trace,
                        final_clearance_cm=plan.model.clearance(q['robots']['0']),
                        final_heading_error_deg=plan.model.error('0',q['robots']['0']))
        q['robots']['0'].update(d['predicted_pose'])
        trace.append(dict(step=i+1,action='FORWARD',clearance_cm=plan.model.clearance(q['robots']['0']),
                          minimum_margin_cm=d['minimum_margin_cm']))


def verify_sources():
    require(digest(r3.__file__)==R3_SHA and digest(o.__file__)==O_SHA,'R3_OR_O_SOURCE_CHANGED')
    o.verify_sources()
    require(digest(p2.__file__)==P2_SHA and digest(persistent.__file__)==CONTROLLER_SHA,'S1_SOURCE_MISMATCH')
    require(digest(ROOT/'scripts/run_exp66s_bench_v422.py')==BENCH_SHA,'BENCH_SCRIPT_CHANGED')
    require(digest(ROOT/'scripts/run_exp66p_coordinator_v422.py')==P1_SHA,'P1_SOURCE_CHANGED')
    require(digest(ROOT/'scripts/run_exp66p_r1_coordinator_v422.py')==R1_SHA,'R1_SOURCE_CHANGED')


def recover_ack(report, parent):
    require(report.get('revision')=='P2' and report.get('script_sha256')==R1_SHA
            and report.get('mode')=='EXECUTE' and report.get('result')=='FAIL'
            and report.get('navigation_authorized') is False
            and report.get('mission_goal_verified') is False,'ACK_RECOVERY_REPORT_INVALID')
    error=report.get('error','')
    require(error.startswith('RuntimeError(') and 'Evento inesperado' in error
            and "'event_id': 101" in error and "'args': [1]" in error,'ACK_FAILURE_NOT_MATCHED')
    require(report['previous_segment']['sha256']==ACK_PARENT_SHA
            and report['mission_id']==parent['mission_id']
            and report['previous_verified_pulses']==parent['previous_verified_pulses']=={'0':4,'1':5}
            and report['unverified_attempts']==parent['unverified_attempts']=={'0':1,'1':0},'ACK_RECOVERY_HISTORY_INVALID')
    require(report['physical_move_attempts']=={'0':1,'1':0}
            and report['completed_pulses']=={'0':0,'1':0}
            and report['physical_commands_sent']==1,'ACK_RECOVERY_COUNTERS_INVALID')
    a=report['actions'];require(len(a)==1 and a[0]['robot_id']=='0' and a[0]['action']=='FORWARD'
            and a[0]['result']=='UNVERIFIED' and a[0]['error']==error,'ACK_RECOVERY_ACTION_INVALID')
    validate_row(a[0]['before'])
    return a[0]['before']


def event_evidence(capture, start_index):
    # Observational only: never inserts an ACK/DONE into the control queue.
    raw=list(capture.events)[start_index:]
    return json.loads(json.dumps(raw,default=str))


P2_SHA = '16dcc90f0e3ebf308195705fa69b5e9b503882d644bb49f251850d155ce1415c'
LAST_FAILURE = '9c1a2ade86b3a889c3f683b81580ab2bf2e27174e69a222cdc3708ccc0b834a4'
CONTROLLER_SHA = 'c315f85d52a2a32279b9f13a365f966654de78c14786487dae246b34796fabaa'
BENCH_SHA = '57d650b0b83e634d60c98dda193eacca4f6ba5ffddb82ce2510e4967f84ecf4b'


def continuation(path,sha,sources=None):
    report=r3.read_verified(path,sha)
    if sources is not None: require(report['sources']==sources,'PREVIOUS_SOURCE_MISMATCH')
    if sha==LAST_FAILURE:
        require(report['script_sha256']==P2_SHA and report['revision']=='P3' and report['mode']=='EXECUTE' and report['result']=='FAIL','UNEXPECTED_FAILED_REPORT')
        require(report['previous_segment']['sha256']==ACK_FAILED_SHA and report['physical_move_attempts']=={'0':1,'1':0} and report['completed_pulses']=={'0':0,'1':0},'FAILURE_COUNTER_MISMATCH')
        require(report['previous_verified_pulses']=={'0':4,'1':5} and report['unverified_attempts']=={'0':2,'1':0},'HISTORY_MISMATCH')
        require(len(report['actions'])==1 and report['actions'][0]['result']=='UNVERIFIED','ACTION_MISMATCH')
        require([(e['event_id'],e['args']) for e in report['actions'][0]['aseba_events']]==[(101,[1])],'EVENT_MISMATCH')
        parent=Path(report['previous_segment']['path']);parent=parent if parent.is_absolute() else ROOT/parent
        hist,_=p2.continuation(parent,ACK_FAILED_SHA,sources)
        require(hist['mission_id']==report['mission_id'] and hist['previous_verified_pulses']==report['previous_verified_pulses'],'PARENT_MISMATCH')
        row=report['actions'][0]['before'];validate_row(row)
        return dict(mission_id=report['mission_id'],previous_segment={'path':str(path),'sha256':sha},previous_verified_pulses={'0':4,'1':5},unverified_attempts={'0':3,'1':0},recovery_required=True),row
    require(report.get('revision')=='S1' and report.get('script_sha256')==digest(__file__) and report.get('controller_sha256')==CONTROLLER_SHA and report.get('mode')=='EXECUTE' and report.get('result') in ('SEGMENT_VERIFIED','PARTIAL_SAFE_STOP') and report.get('cleanup_completed') is True and report.get('error') is None,'PREVIOUS_S_SEGMENT_INVALID')
    require(report['navigation_authorized'] is False and report['mission_goal_verified'] is False,'UNEXPECTED_AUTHORIZATION')
    counts=report['completed_pulses'];require(counts==report['physical_move_attempts'] and counts['1']==0 and counts['0'] in (0,1),'COUNTERS_INVALID')
    require(len(report['actions'])==counts['0'] and all(a['result']=='PASS' and a['robot_id']=='0' and a['execution']['movement']['ack_persisted'] is True and a['execution']['movement']['done_persisted'] is True for a in report['actions']),'PREVIOUS_ACTION_INVALID')
    require(report['remote_final']['trial_completed'] is True and report['remote_final']['completed_pulses']==0,'PREVIOUS_REMOTE_INVALID')
    totals=report['cumulative_verified_pulses'];require(all(totals[r]==report['previous_verified_pulses'][r]+counts[r] for r in RIDS) and report['unverified_attempts']=={'0':3,'1':0},'CUMULATIVE_MISMATCH')
    validate_row(report['final_observation'])
    return dict(mission_id=report['mission_id'],previous_segment={'path':str(path),'sha256':sha},previous_verified_pulses=totals,unverified_attempts=report['unverified_attempts'],recovery_required=False),report['final_observation']


def validate_bench(path,sha):
    require(path is not None and sha is not None,'BENCH_REPORT_REQUIRED')
    path=path.resolve();require(path.parent.parent==EVIDENCE.resolve() and path.parent.name.startswith('exp66s_bench_') and path.name=='summary.json','BENCH_PATH_INVALID')
    r=r3.read_verified(path,sha)
    require(r['experiment']=='EXP66S_SUSPENDED_BENCH' and r['result']=='PASS' and r['error'] is None and r['cleanup_completed'] is True and r['arena_motion'] is False and r['navigation_authorized'] is False and r['attempts']==3,'BENCH_NOT_PASSED')
    require(r['controller_sha256']==CONTROLLER_SHA and r['script_sha256']==BENCH_SHA and len(r['proofs'])==3,'BENCH_SOURCE_MISMATCH')
    require(r['legacy_sources']==persistent.legacy_fingerprints() and isinstance(r['device_uuid'],str) and bool(r['device_uuid']),'BENCH_LEGACY_SOURCE_MISMATCH')
    seqs=[x['sequence'] for x in r['proofs']];require(seqs==list(range(seqs[0],seqs[0]+3)) and all(x['ack_persisted'] is True and x['done_persisted'] is True and x['confirmation_method']=='PERSISTENT_FIRMWARE_STATE' for x in r['proofs']),'BENCH_PROOF_INVALID')
    r['report_sha256']=sha
    return r


def folder(label):
    p=EVIDENCE/('exp64_exp66s_'+label+'_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'));p.mkdir(mode=0o700);return p


def report_base(p,mode,profile,cont):
    return dict(experiment='EXP66P_TARGET_SPECIFIC_SUPERVISED',revision='S1',controller_sha256=CONTROLLER_SHA,mode=mode,profile=profile,
                sources=p['sources'],script_sha256=digest(__file__),rows=[],actions=[],blocks=[],mission_history=[],
                result='FAIL',error=None,cleanup_completed=False,navigation_authorized=False,mission_goal_verified=False,
                continuous_bounds_certified=False,physical_stopping_bound_certified=False,physical_commands_sent=0,
                **cont)


def publish(p,f,r):
    path=f/'summary.json';p['ipc'].publish(path,r)
    print('RESULT:',r['result'],'ERROR:',r['error'],flush=True)
    print('MISSION ID:',r['mission_id'],'REPORT:',path,'SHA256:',digest(path),flush=True)
    return int(r['result']=='FAIL')


def preflight(p,plan,cont,key_gap):
    from src.navigation.physical_feedback_exp65f_v422 import verify_post_stop_stability
    require(proximity_goal(key_gap),'KEYESTUDIO_OPERATOR_GAP_OUTSIDE_MVP')
    if cont['recovery_required']:
        print('Previous Aseba confirmation failure: prior session remains failed. Power off, confirm both robots stopped; no replay of pending command.')
    require(input('Both motors OFF; fixed scene unchanged; Keyestudio gap checked; type READY: ')=='READY','CANCELLED')
    f=folder('preflight');report=report_base(p,'PREFLIGHT',plan.profile,cont);c=p['c']
    cam=r3.camera_class(p)(p['ipc'],f,4,report)
    try:
        with ExitStack() as stack:
            stack.callback(cam.close);cam.start();previous=None
            for i in range(4):
                row=cam.read(c.clock());plan.static(row)
                if previous is not None: verify_post_stop_stability(previous,row)
                previous=row
            report['current_poses']=r3.live_poses(row);report['projection']=project(plan,row)
            report['keyestudio_operator_gap_cm']=key_gap
            report['keyestudio_reference']=copy.deepcopy(row)
            report['keyestudio_goal_basis']='OPERATOR_REPORTED_PROXIMITY_NOT_CAMERA_CERTIFIED'
            report['current_thymio_gap_cm']=plan.model.clearance(row['robots']['0'])
            print('P3 CURRENT THYMIO GAP CM:',round(report['current_thymio_gap_cm'],3),'KEYESTUDIO OPERATOR GAP CM:',key_gap,flush=True)
            print('P3 VERIFIED HISTORY:',cont['previous_verified_pulses'],'UNVERIFIED ATTEMPTS:',cont['unverified_attempts'],flush=True)
            print('P CURRENT POSES:',json.dumps(report['current_poses']),flush=True)
            print('P PROJECTED:',json.dumps(report['projection'],indent=2),flush=True)
            cam.finish()
        report['cleanup_completed']=True;report['result']='PASS' if report['projection']['trace'] or report['projection']['status']=='GOAL' else 'BLOCKED'
    except BaseException as exc:report['error']=repr(exc)
    return publish(p,f,report)


def execute(p,plan,cont,pre,pre_sha,maximum,measured_gap,bench):
    from run_exp66k_coordinator_v422 import Budget
    from src.navigation.physical_feedback_exp65f_v422 import verify_action_pair, verify_post_stop_stability
    from src.execution.cooperative_mission_transport_v421 import CooperativeTransport
    from src.execution.thymio_cooperative_telemetry_v421 import CooperativeTelemetryCapture
    from scripts.run_cooperative_physical_trial_v421 import thymio_stopped
    c=p['c'];g=p['g'];ipc=p['ipc']
    require(maximum==1 and plan.profile=='final','S1_ONE_FINAL_PULSE_ONLY')
    require(measured_gap is not None and math.isfinite(measured_gap) and measured_gap>=12.5,'PHYSICAL_GAP_MUST_ALLOW_2_5CM_ENVELOPE_AND_10CM_FLOOR')
    require(pre['revision']=='S1' and pre.get('controller_sha256')==CONTROLLER_SHA and pre['mode']=='PREFLIGHT' and pre['result']=='PASS' and pre['cleanup_completed'] is True
            and pre['error'] is None and pre['sources']==p['sources'] and pre['script_sha256']==digest(__file__)
            and pre['profile']==plan.profile and pre['mission_id']==cont['mission_id'] and pre['previous_segment']==cont['previous_segment']
            and pre['navigation_authorized'] is False,'PREFLIGHT_INVALID')
    require(pre.get('recovery_required')==cont['recovery_required'] and proximity_goal(pre.get('keyestudio_operator_gap_cm')),'RECOVERY_OR_GOAL_EVIDENCE_MISMATCH')
    if cont['recovery_required']:
        require(maximum==1,'RECOVERY_FIRST_SEGMENT_ONE_PULSE_ONLY')
        require(input('Old session closed; both motors stopped; Thymio power cycled; no replay. Type RECOVER: ')=='RECOVER','RECOVERY_CANCELLED')
    if plan.profile=='final':
        require(maximum==1,'FINAL_PROFILE_ONE_PULSE_ONLY')
        require(measured_gap is not None and math.isfinite(measured_gap) and measured_gap>=10.,'INDEPENDENT_INITIAL_GAP_REQUIRED')
    print('EXPERIMENTAL SUPERVISED THYMIO FORWARD ONLY. Keyestudio held at operator-observed MVP gap; no angular requirement for goal.')
    print('Require: contained level arena, no persons/animals in movement area, operator outside arena, immediate independent motor cutoffs, video, battery protection, no competing motor controllers, fixed target confirmed at (29,84.5) cm with radius 2.75 cm, actual unobstructed corridor with >=10 cm gap to every rigid obstacle and other robot, including target at intended stop. No contact. Cut power immediately if unsafe. Keep Keyestudio stationary with independent motor cutoff accessible; disable its motor supply if separate from Pi4 power.')
    print('2/1 and 5/1 are experimental bounds, not certified. Do not execute if the actual corridor/target cannot be independently checked.')
    phrase='SUPERVISED EXP66S '+str(maximum)
    require(input('Type '+phrase+': ')==phrase,'OPERATOR_CANCELLED')
    f=folder('execute');report=report_base(p,'EXECUTE',plan.profile,cont);budget=Budget(maximum)
    report.update(maximum_pulses=maximum,physical_move_attempts=budget.attempts,completed_pulses=budget.completed,
                  measured_initial_gap_cm=measured_gap,preflight_sha256=pre_sha,keyestudio_operator_gap_cm=pre['keyestudio_operator_gap_cm'],keyestudio_goal_basis=pre['keyestudio_goal_basis'])
    cam=r3.camera_class(p)(ipc,f,44,report)
    try:
        with ExitStack() as stack:
            stack.callback(cam.close);cam.start()
            transport=CooperativeTransport(port=r3.PORT);adapter=persistent.make_adapter(bench);capture=CooperativeTelemetryCapture()
            stack.callback(transport.close);stack.callback(capture.close);capture.install();stack.callback(adapter.close)
            status=adapter.connect();capture.bind_controller(adapter.controller)
            require(adapter.controller.firmware_source_sha==bench['firmware_source_sha'],'FIRMWARE_CHANGED_AFTER_BENCH')
            report['bench_report_sha256']=bench['report_sha256']
            report['firmware_source_sha']=adapter.controller.firmware_source_sha
            report['firmware_candidate_sha']=adapter.controller.firmware_candidate_sha
            require(status['stopped'] is True and status['executor_loaded'] is True,'THYMIO_INITIAL_STATE_INVALID')
            thymio_stopped(adapter,capture)
            require(input('Start EXP66L server with same maximum; type CONNECT EXP66S: ')=='CONNECT EXP66S','CONNECT_CANCELLED')
            deadline=c.clock()+175_000_000_000;transport.connect()
            with transport.lock:transport.stream=c.PhysicalStream(transport.stream)
            def health():transport.check_health();require(c.clock()<deadline,'MISSION_TIMEOUT')
            def stopped():
                health();res=transport.send('HEARTBEAT')
                require(res.get('experiment')==r3.EXPERIMENT and res.get('maximum_pulses')==maximum,'WRONG_REMOTE_SERVER')
                require(all(res.get(k) is True for k in ('healthy','disarmed','software_stopped')),'REMOTE_NOT_STOPPED')
                require(transport.physical_attempts==0,'UNEXPECTED_KEYESTUDIO_MOTION')
                return thymio_stopped(adapter,capture)
            def read(cutoff):
                row=cam.read(cutoff,health);plan.static(row);key_hold(row,pre['keyestudio_reference']);return row
            def pair(cutoff):
                a=read(cutoff);b=read(a['sensor_timestamp_ns']+c.PAIR_NS);verify_post_stop_stability(a,b);return a,b
            stopped();a,b=pair(c.clock());previous=b
            report['initial_observation']=b;report['initial_poses']=r3.live_poses(b)
            gap=plan.model.clearance(b['robots']['0'])
            reference=pre['current_poses']['0'];observed=b['robots']['0']
            require(math.hypot(reference['x_cm']-observed['x_cm'],reference['y_cm']-observed['y_cm'])<=.3 and abs(angle(reference['robot_heading_deg']-observed['robot_heading_deg']))<=2.,'THYMIO_REPOSITIONED_AFTER_PREFLIGHT')
            if plan.profile=='final':require(abs(gap-measured_gap)<=2.,'INDEPENDENT_GAP_DISAGREEMENT_GT_2CM')
            print('P INITIAL CLEARANCE:',round(gap,3),flush=True)
            def next_row():
                nonlocal previous
                row=read(c.clock());verify_post_stop_stability(previous,row);previous=row;return row
            def choose(row,rid,attempts):
                if rid=='1':
                    key_hold(row,pre['keyestudio_reference'])
                    return 'GOAL',dict(reason='OPERATOR_REPORTED_MVP_PROXIMITY',proposed_action=None)
                return plan.select(row,rid,attempts)
            def dispatch(row,rid,d,budget):
                nonlocal previous
                require(rid=='0','KEYESTUDIO_DISPATCH_FORBIDDEN')
                stopped();before=read(c.clock());verify_post_stop_stability(row,before)
                start=c.clock();kind,d=plan.select(before,rid,budget.attempts[rid]);planning_ms=(c.clock()-start)/1e6
                if kind!='ACTION':
                    report['blocks'].append({'robot_id':rid,'reason':'FRESH:'+d['reason']});return 'TERMINAL_STOP'
                require(d['proposed_action']=='FORWARD' and d['minimum_margin_cm']>=plan.minimum,'INVALID_CANDIDATE')
                sensor=before['sensor_timestamp_ns'];now=c.clock();remaining=sensor+r3.TTL-now
                if not 50_000_000<=remaining<=r3.TTL:
                    report['blocks'].append({'robot_id':rid,'reason':'INSUFFICIENT_DISPATCH_RESERVE'});return 'TERMINAL_STOP'
                require(adapter.status()['stopped'] is True,'THYMIO_STOP_NOT_CONFIRMED')
                health();remaining=sensor+r3.TTL-c.clock()
                if remaining<50_000_000:
                    report['blocks'].append({'robot_id':rid,'reason':'INSUFFICIENT_DISPATCH_RESERVE'});return 'TERMINAL_STOP'
                left,right,duration=g.ACTIONS['0']['FORWARD'];require((left,right,duration)==(100,100,500),'MOTOR_PROFILE_CHANGED')
                rec=dict(robot_id='0',action='FORWARD',before=before,decision=d,result='PENDING',planner_ms=planning_ms,
                         reserve_ms=remaining/1e6);report['actions'].append(rec)
                budget.claim('0','FORWARD');report['physical_commands_sent']+=1
                event_start=len(capture.events)
                try:
                    movement=adapter.controller.impulso(left,right,duration/1000,deadline=time.monotonic()+remaining/1e9)
                except BaseException as exc:
                    rec['error']=repr(exc);rec['result']='UNVERIFIED'
                    rec['aseba_events']=event_evidence(capture,event_start)
                    print('R2 RAW ASEBA EVENTS:',json.dumps(rec['aseba_events']),flush=True)
                    raise
                rec['aseba_events']=event_evidence(capture,event_start)
                print('R2 RAW ASEBA EVENTS:',json.dumps(rec['aseba_events']),flush=True)
                require(movement['ack_persisted'] is True and movement['done_persisted'] is True and movement['confirmation_method']=='PERSISTENT_FIRMWARE_STATE','THYMIO_EXECUTION_UNCONFIRMED')
                stop_ns=thymio_stopped(adapter,capture)
                rec['execution']=dict(movement=movement,stop_ns=stop_ns)
                a,b=pair(max(stop_ns,stopped()));rec.update(after1=a,after2=b,motion_metrics=verify_action_pair(before,a,b,'0','FORWARD'))
                for after in (a,b):require(plan.model.distance('0',before['robots']['0'])-plan.model.distance('0',after['robots']['0'])>=.2,'INSUFFICIENT_PROGRESS')
                stopped();budget.confirm('0','FORWARD');rec['result']='PASS';previous=b
                print('P VERIFIED:',budget.completed,'CLEARANCE CM:',round(plan.model.clearance(b['robots']['0']),3),'RESERVE MS:',round(remaining/1e6,3),flush=True)
            state=scheduler.schedule_mission(budget,next_row,choose,dispatch,report['blocks'],report['mission_history'])
            stopped();remote=transport.send('COMPLETE');report['remote_final']=remote
            require(remote['trial_completed'] is True and remote['completed_pulses']==remote['physical_move_attempts']==0,'REMOTE_COMPLETE_FAILED')
            report['final_observation']=previous;report['estimated_goals']=dict(budget.goals)
            report['segment_state']=state;report['mission_status']=('MVP_PROXIMITY_PENDING_FINAL_PHYSICAL_CHECK' if all(budget.goals.values()) else scheduler.mission_status(state))
            report['thymio_goal_basis']='CAMERA_MODEL_ONLY';report['keyestudio_goal_basis']='OPERATOR_REPORTED_PROXIMITY_NOT_CAMERA_CERTIFIED'
            report['cumulative_verified_pulses']={r:cont['previous_verified_pulses'][r]+budget.completed[r] for r in RIDS}
            report['final_clearance_cm']=plan.model.clearance(previous['robots']['0']);cam.finish()
        report['cleanup_completed']=True;report['result']='SEGMENT_VERIFIED' if state=='SEGMENT_COMPLETED' else 'PARTIAL_SAFE_STOP'
        print('P FINAL CLEARANCE CM:',round(report['final_clearance_cm'],3),'GOALS ESTIMATED:',budget.goals,'CUMULATIVE:',report['cumulative_verified_pulses'],flush=True)
    except BaseException as exc:
        budget.abort();report['error']=repr(exc);print('CUT BOTH MOTOR POWERS; VERIFY STOP; NO AUTOMATIC RETRY',flush=True)
    return publish(p,f,report)


def main():
    ap=argparse.ArgumentParser(description=__doc__);mode=ap.add_mutually_exclusive_group(required=True)
    for m in ('check','preflight','execute'):mode.add_argument('--'+m,action='store_true')
    ap.add_argument('--profile',choices=PROFILE,default='conservative');ap.add_argument('--max-pulses',type=int,choices=range(1,6),default=5)
    ap.add_argument('--continue-report',type=Path,required=True);ap.add_argument('--continue-sha256',required=True)
    ap.add_argument('--keyestudio-gap',type=float,default=10.0,help='Operator-observed physical gap; reconfirm at preflight')
    ap.add_argument('--preflight-report',type=Path);ap.add_argument('--preflight-sha256');ap.add_argument('--measured-gap',type=float)
    ap.add_argument('--bench-report',type=Path);ap.add_argument('--bench-sha256')
    a=ap.parse_args();verify_sources();persistent.self_test();scheduler.self_test()
    planner,base,_=r3.prepare_offline();plan=Approach(planner.model,a.profile)
    if a.check:
        _,row=continuation(a.continue_report,a.continue_sha256)
        print('P3 HISTORICAL VERIFIED PREFIX ONLY; NOT CURRENT POSE');print('P RECORDED REPLAY ONLY:',json.dumps({profile:project(Approach(planner.model,profile),row) for profile in PROFILE},indent=2))
        print('PHYSICAL COMMANDS SENT: 0');return 0
    p=r3.prepare_live(planner,base);cont,_=continuation(a.continue_report,a.continue_sha256,p['sources'])
    if a.preflight:return preflight(p,plan,cont,a.keyestudio_gap)
    require(a.preflight_report is not None and a.preflight_sha256 is not None,'PREFLIGHT_REQUIRED')
    pre_path=a.preflight_report.resolve()
    require(pre_path.name=='summary.json' and pre_path.parent.parent==EVIDENCE.resolve() and pre_path.parent.name.startswith('exp64_exp66s_preflight_'),'INVALID_PREFLIGHT_PATH')
    pre=r3.read_verified(pre_path,a.preflight_sha256)
    bench=validate_bench(a.bench_report,a.bench_sha256)
    return execute(p,plan,cont,pre,a.preflight_sha256,a.max_pulses,a.measured_gap,bench)

if __name__=='__main__':raise SystemExit(main())

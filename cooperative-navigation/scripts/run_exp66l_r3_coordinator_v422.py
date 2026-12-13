"""EXP66L-R3: fresh-pose supervised navigation using the original S0.

Historical metric checks are calibration evidence, not current robot poses.
The 6/12 profile is experimental; independent absolute accuracy is not inferred
from marker size or stationarity. Physical testing is restricted to a clear,
contained corridor with an operator and independent power cutoffs. One verified
R3 pulse is required before requesting multi-pulse segments.

No change to the original goals or clearance policy. Only the Keyestudio right rotation with EXP66H endpoint evidence is enabled;
all other rotations remain blocked. Experimental, not continuous certification.
A blocked robot can stay stopped while the other makes admissible progress.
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
PORT = 18772
MIN_RESERVE_NS = 50_000_000
EXPERIMENT = 'EXP66L_SUPERVISED_SEGMENT'
ALLOWED = {'0': ('FORWARD',), '1': ('FORWARD', 'TURN_RIGHT')}
LIVE_LIMITS = {'0': 6.0, '1': 12.0}
SOURCE = {
    'scripts/run_exp66l_r2_coordinator_v422.py': '0654b108cd91b88ae34156def408e00b8aeb9f34b8f865177c4b00b83e452f35',
    'scripts/producer_m4_exp66l_r2_v422.py': '1ea928482c45996eeffabe46b8f15be7403cdd4a3855d910b746fdbad688444a',
    'scripts/planner_exp66l_r2_v422.py': '603f0b850471f2769b2847ca83723714529911f8b816249c4a7e0d9a29cde4c2',
    'scripts/run_exp66l_r1_coordinator_v422.py': 'a50df165e899d772585a33770f63bd4dc37757733ebc166b6568f63c85eb6495',
    'scripts/planner_exp66k_v422.py': 'c4f6b31f818987a90ee8cc242b14ca57ddcb713e6885999a55c114cfe7502c07',
    'scripts/run_exp66j_offline.py': '4a77a34f5e6d23c7aeae56bd3159685f5ccadf79227d1712a6d12cde518554a9',
    'scripts/rotation_envelope_exp66_r3_v422.py': '90162a4358eb12462ce1e06e9e0776887071a85987f6c5cade135b8424bb821a',
    'scripts/planner_exp66_hysteresis_v422.py': '3496e8665164a1d6cc087d54b1183ab6ff9420feb0994e23b3d9ca682c09e8f9',
    'src/navigation/conservative_supervisor_v422.py': '91974e04ceefa58ea86c4c64d3b2786a2d4aadc3cc720904786830f489a0b7e6',
    'scripts/run_exp66k_coordinator_v422.py': '46b6ec329612a23a9f20868e311547e868dc5b36eba260cdb2e37f2ca2cd0155',
    'scripts/run_exp66h_coordinator_v422.py': 'fe02657f4bd74155b93af272e627964062067de0514502abcfd34a07d982e5f6',
}


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def read_verified(path, sha):
    raw = Path(path).read_bytes()
    require(hashlib.sha256(raw).hexdigest() == sha, 'HASH_MISMATCH:' + str(path))
    return json.loads(raw)


def prepare_offline():
    for name, sha in SOURCE.items():
        require(digest(ROOT / name) == sha, 'SOURCE_CHANGED:' + name)
    from run_exp66j_offline import BASE, BASE_SHA, INTEGRATED, INTEGRATED_SHA
    from planner_exp66l_r2_v422 import CandidatePlanner
    base = read_verified(EVIDENCE / BASE, BASE_SHA)
    integrated = read_verified(EVIDENCE / INTEGRATED, INTEGRATED_SHA)
    require(base['result'] == 'PASS_ENDPOINTS_ONLY' and base['cleanup_completed'] is True
            and base['navigation_authorized'] is False
            and base['selected_robot'] == '1' and base['reviewed_action'] == 'TURN_RIGHT'
            and base['completed_pulses'] == {'0':0,'1':1}, 'INVALID_BASELINE')
    require(integrated['result'] == 'PASS' and integrated['navigation_authorized'] is False
            and integrated['physical_commands_sent'] == 0, 'INVALID_INTEGRATED_BASELINE')
    # Keep all three scene hypotheses; do not activate the corrected-center hypothesis.
    planner = CandidatePlanner(ROOT, integrated, False)
    # Use the measured 2.75 cm radius rather than understating it as 2.6 cm.
    for scene in planner.model.scenes.values():
        scene['coca_cola']['nominal_radius_cm'] = max(2.75, scene['coca_cola']['nominal_radius_cm'])
    return planner, base, integrated


def diagnosis(planner, row):
    from src.navigation import conservative_supervisor_v422 as s0
    from src.navigation.geometry_safety_v42105 import analyze_pose
    from src.navigation.conservative_supervisor_v42105 import ADDITIONAL_MARGIN_CM, MINIMUM_RESIDUAL_CM
    model = planner.model
    q = analyze_pose('0', row['robots'], model.bodies, model.scenes['MEASURED'],
                     position_uncertainty=s0.POSITION_UNCERTAINTY_CM,
                     heading_uncertainty_deg=s0.HEADING_UNCERTAINTY_DEG['0'],
                     extra_clearance=2., maximum_step=2.5, arena_width=100., arena_length=130.)
    minimum = q['objects']['coca_cola']['required_clearance_cm'] + ADDITIONAL_MARGIN_CM + MINIMUM_RESIDUAL_CM
    return {'thymio_clearance_cm': model.clearance(row['robots']['0']),
            'thymio_required_minimum_static_cm': minimum,
            'thymio_goal_interval_cm': [8, 12], 'thymio_goal_compatible': minimum <= 12,
            'keyestudio_distance_cm': model.distance('1', row['robots']['1']),
            'original_scene_centers': {n: v['coca_cola']['measured_center_cm'] for n,v in model.scenes.items()},
            'navigation_authorized': False, 'physical_commands_sent': 0}


def select(planner, row, rid, attempts, decisions):
    d = planner.evaluate(row, rid, attempts)
    decisions.append({'robot_id': rid, 'frame_id': row['frame_id'], 'decision': d})
    require(d['action'] == 'STOP' and d['physical_motion_authorized'] is False
            and d['navigation_authorized'] is False and d['hypothesis_only'] is False,
            'UNEXPECTED_CANDIDATE_AUTHORIZATION')
    if d['estimated_goal']:
        return 'GOAL', d
    if not (d['candidate_accepted'] is True and d['safety_accepted'] is True):
        return 'BLOCKED', d
    if d['proposed_action'] not in ALLOWED[rid]:
        return 'BLOCKED', {**d, 'reason': 'ROTATION_REQUIRES_LOCALIZED_VALIDATION:' + d['proposed_action']}
    return 'ACTION', d


def request(p, row, rid, decision, now):
    """Independent binding of a candidate to a fresh frame, not a bypass of S0.

    This is a supervised experimental pulse; it is not a general
    navigation authorization. Existing hardware deadline and nonce gates remain.
    """
    g = p['g']
    sensor = row['sensor_timestamp_ns']
    require(type(sensor) is int and type(now) is int and 0 <= now-sensor <= TTL-50_000_000,
            'STALE_FRAME_OR_DISPATCH_RESERVE')
    action = decision['proposed_action']
    require(decision['robot_id'] == rid and action in ALLOWED[rid]
            and decision['candidate_accepted'] is True and decision['safety_accepted'] is True
            and decision['physical_motion_authorized'] is False and decision['navigation_authorized'] is False
            and decision['hypothesis_only'] is False, 'CANDIDATE_REJECTED')
    candidate = decision['candidate']
    require(candidate['robot_id'] == rid and candidate['action'] == action
            and candidate['candidate_accepted'] is True and candidate['physical_motion_authorized'] is False
            and candidate['navigation_authorized'] is False and math.isfinite(candidate['margin_cm'])
            and candidate['margin_cm'] >= .5, 'INVALID_MOTION_CANDIDATE')
    # Recheck both end states against every original scene and the current frame.
    from src.navigation import conservative_supervisor_v422 as s0
    model = p['planner'].model
    for scene in model.scenes.values():
        stat = s0.evaluate_static(row['robots'], model.bodies, scene)
        require(stat['conservative_pass'] is True and stat['physical_motion_authorized'] is False, 'STATIC_REJECTED')
        if action == 'FORWARD':
            for key in ('predicted_pose', 'amplified_pose'):
                check = s0.evaluate_candidate(rid, row['robots'], {**candidate, 'predicted_pose': candidate[key]}, model.bodies, scene)
                require(check['conservative_pass'] is True and check['physical_motion_authorized'] is False,
                        'FORWARD_RECHECK_FAILED')
    if action == 'TURN_RIGHT':
        from rotation_envelope_exp66_r3_v422 import evaluate_rotation
        rot=evaluate_rotation(rid,row['robots'],candidate,model.bodies,model.scenes)
        require(rot['conservative_pass'] is True and rot['physical_motion_authorized'] is False
                and rot['minimum_margin_cm'] >= .5,'ROTATION_R3_RECHECK_FAILED')
    # Recalculate reserve AFTER the geometric computations. For offline replay
    # the caller provides a synthetic clock; live caller replaces it below.
    if p.get('live'):
        now = p['c'].clock()
    remaining = sensor + TTL - now
    require(50_000_000 <= remaining <= TTL, 'STALE_AFTER_RECHECK')
    left, right, duration = g.ACTIONS[rid][action]
    return g.bind(dict(robot_id=rid, action=action, left=left, right=right,
                       duration_ms=duration, remaining_ns=remaining, remaining_ms=remaining/1e6,
                       execution_enabled=False, physical_motion_authorized=False), rid, action)


def frame_fingerprint(planner, row, rid, decision):
    """Bind exactly one decision to its full observation and original geometry."""
    model=planner.model
    bodies={r:{k:getattr(body,k) for k in ('front','rear','left','right')}
            for r,body in model.bodies.items()}
    payload=dict(row=row,robot_id=rid,decision=decision,scenes=model.scenes,
                 original=model.original,footprints=bodies)
    return hashlib.sha256(json.dumps(payload,sort_keys=True,separators=(',',':'),
                                      allow_nan=False).encode()).hexdigest()


def fresh_selection(p, row, rid, attempts, decisions):
    """Compute all S0/R3 checks once on the current (post-challenge) frame.
    No reuse of a decision from a previous frame. Certificate is local only.
    """
    start=p['c'].clock()
    kind,d=select(p['planner'],row,rid,attempts,decisions)
    proof=frame_fingerprint(p['planner'],row,rid,d) if kind=='ACTION' else None
    return kind,d,proof,(p['c'].clock()-start)/1e6


def bound_fresh_request(p,row,rid,d,proof):
    """Bind a just-computed, accepted candidate to an unmodified exact frame.

    CandidatePlanner/OfflinePlanner already checks every original scene and
    both nominal/amplified endpoints (or R3). Do not execute that identical
    swept geometry a second time inside the same authorization window.
    Validate the returned fields and independently reproduce endpoints here.
    """
    from src.navigation.incremental_controller import Action
    from run_exp66j_offline import SCALES
    model=p['planner'].model
    require(proof is not None and proof==frame_fingerprint(p['planner'],row,rid,d),
            'FRESH_FRAME_BINDING_MISMATCH')
    sensor=row['sensor_timestamp_ns']
    action=d['proposed_action']; candidate=d['candidate']; offline=d['offline']
    require(d['robot_id']==rid and d['action']=='STOP' and action in ALLOWED[rid]
            and d['candidate_accepted'] is True and d['safety_accepted'] is True
            and d['physical_motion_authorized'] is False and d['navigation_authorized'] is False
            and d['hypothesis_only'] is False,'CANDIDATE_REJECTED')
    require(candidate['robot_id']==rid and candidate['action']==action
            and candidate['candidate_accepted'] is True
            and candidate['physical_motion_authorized'] is False
            and candidate['navigation_authorized'] is False
            and math.isfinite(candidate['margin_cm']) and candidate['margin_cm']>=.5
            and offline['action']==action and offline['margin_cm']==candidate['margin_cm'],
            'INVALID_MOTION_CANDIDATE')
    require(set(model.scenes)=={'MEASURED','OBSERVED_HISTORICAL','OBSERVED_CURRENT_M4'}
            and set(d['static_supervisor'])==set(model.scenes),'INVALID_SCENE_SET')
    for result in d['static_supervisor'].values():
        require(result['conservative_pass'] is True and result['physical_motion_authorized'] is False
                and result['navigation_authorized'] is False,'STATIC_REJECTED')
    for key,scale in (('predicted_pose',1.),('amplified_pose',SCALES[rid])):
        predicted=model.endpoint(rid,row['robots'][rid],Action(action),scale)
        require(candidate[key]==offline[key]==predicted,'ENDPOINT_BINDING_MISMATCH')
    if action=='TURN_RIGHT':
        rot=d['rotation_evaluation']
        require(rot['conservative_pass'] is True and rot['physical_motion_authorized'] is False
                and rot['minimum_margin_cm']>=.5 and set(rot['scenes'])==set(model.scenes),
                'ROTATION_R3_RECHECK_FAILED')
    left,right,duration=p['g'].ACTIONS[rid][action]
    now=p['c'].clock();remaining=sensor+TTL-now
    require(type(sensor) is int and 0<=now-sensor and MIN_RESERVE_NS<=remaining<=TTL,
            'STALE_AFTER_RECHECK')
    return p['g'].bind(dict(robot_id=rid,action=action,left=left,right=right,
                           duration_ms=duration,remaining_ns=remaining,remaining_ms=remaining/1e6,
                           execution_enabled=False,physical_motion_authorized=False),rid,action)


def prepare_live(planner, base):
    import run_exp66h_coordinator_v422 as h
    p = h.prepare()
    p.update(planner=planner, last_base=base, live=True, historical_calibration=calibration_evidence())
    p['sources'] = {**p['sources'], **SOURCE}
    return p


def camera_class(p):
    import os
    import subprocess
    g, c = p['g'], p['c']
    class Camera(g.camera_class(c)):
        def __init__(self, ipc, folder, count, report):
            super().__init__(ipc, folder, count, report)
            self.gate = ipc.ShadowFeedback(ipc.evaluate_size, LIVE_LIMITS.copy())
        def start(self):
            env = os.environ.copy()
            env['PYTHONPATH'] = str(ROOT)+':'+str(ROOT/'scripts')
            env.pop('PYTHONHOME',None); env.pop('LD_LIBRARY_PATH',None)
            self.child = subprocess.Popen(['/usr/bin/python3',str(ROOT/'scripts/producer_m4_exp66l_r2_v422.py'),'--folder',str(self.folder),'--frames',str(self.count)],cwd=ROOT,env=env)
            start=self.ipc.await_file(self.folder/'startup.json',self.child,30)
            require(start['session']==self.folder.name and start['navigation_authorized'] is False and start['live_marker_limits']==LIVE_LIMITS,'INVALID_R2_STARTUP')
            self.report['startup']=start
            print('M4 CAMERA READY; R2 LIMITS:',LIVE_LIMITS,flush=True)
    return Camera


def static_r2(model,row):
    from src.navigation import conservative_supervisor_v422 as s0
    require(row['feedback_checks_pass'] is True and row['experimental_geometry_pass'] is True and row['inside_arena'] is True,'INVALID_FEEDBACK')
    require(row['navigation_authorized'] is False and row['localization_valid'] is False,'INVALID_SHADOW_STATE')
    for rid in RIDS:
        err=row['robots'][rid]['marker_size_max_error_percent']
        require(type(err) in (float,int) and math.isfinite(err) and 0<=err<=LIVE_LIMITS[rid],'LIVE_DIMENSIONAL_BLOCK:'+rid)
    for name,targets in model.scenes.items():
        q=s0.evaluate_static(row['robots'],model.bodies,targets)
        require(q['conservative_pass'] is True and q['physical_motion_authorized'] is False,'STATIC_REJECTED:'+name)


def size_contract_tests():
    from validar_feedback_m4_session_v422 import ShadowFeedback
    from validar_politica_marcadores_v422 import evaluate_size
    def row(e0,e1):
        return {'session':'R2_TEST','frame_id':1,'sensor_timestamp_ns':1_000_000_000,'localization_valid':False,'navigation_authorized':False,'physical_commands_sent':0,'experimental_geometry_pass':True,'inside_arena':True,'geometry_quality':{'SESSION_RECOVERED':{'pass':True,'rms_px':1.0,'maximum_px':2.0}},'robots':{rid:{'x_cm':24 if rid=='0' else 72,'y_cm':30,'robot_heading_deg':90,'inside_arena':True,'model':'M4_DIRECT_RAW_HEIGHT','position_reference':'marker_center','marker_size_max_error_percent':e} for rid,e in [('0',e0),('1',e1)]}}
    tests=[(6,12,True),(5.18,8.124109469231811,True),(6.0001,8,False),(5,12.0001,False),(5,-1,False),(5,float('nan'),False),(5,True,False)]
    for e0,e1,expected in tests:
        g=ShadowFeedback(evaluate_size,LIVE_LIMITS.copy())
        try: g.read(row(e0,e1),1_200_000_000); ok=True
        except RuntimeError: ok=False
        require(ok==expected,'R2_DIMENSION_CONTRACT_FAILED')
    for mutate in (lambda r:r.update(navigation_authorized=True),lambda r:r['geometry_quality']['SESSION_RECOVERED'].update(maximum_px=6.01),lambda r:r.update(sensor_timestamp_ns=1),lambda r:r['robots']['1'].update(x_cm=101)):
        r=row(5,9);mutate(r)
        try: ShadowFeedback(evaluate_size,LIVE_LIMITS.copy()).read(r,1_200_000_000)
        except RuntimeError: pass
        else: raise RuntimeError('R2_OTHER_GATE_REGRESSION')
    print('R2 DIMENSION AND OTHER GATES: 11/11 PASS; LIMITS:',LIVE_LIMITS,flush=True)


def position_errors(row, measured):
    return {rid:math.dist(measured[rid],(row['robots'][rid]['x_cm'],row['robots'][rid]['y_cm'])) for rid in RIDS}


def live_poses(row):
    """Only the supplied current observation, never a stored robot pose."""
    return {rid: {k: row['robots'][rid][k] for k in
                  ('x_cm','y_cm','robot_heading_deg','marker_size_max_error_percent')}
            for rid in RIDS}


def calibration_evidence():
    # This file is already a dependency of the historical IPC preparation.
    # It demonstrates sampled independent metric checks under the old 6/8 profile.
    # It does NOT validate the 12% profile or the current robot position.
    sha='3d13f2c96a9f28e76121862c7563b04421a9e38c06f325395f23acc79204247f'
    path=EVIDENCE/'corridor_m4_candidate_6_8_20261212_001553_019166.json'
    old=read_verified(path,sha)
    require(old['all_sampled_points_pass'] is True and old['navigation_authorized'] is False,
            'HISTORICAL_CALIBRATION_EVIDENCE_INVALID')
    errors={r:[] for r in RIDS}
    for station in old.get('stations',[]):
        for entry in station.get('rows',[]):
            for rid in RIDS:
                value=entry['position_errors_cm'][rid]
                require(type(value) in (float,int) and math.isfinite(value) and 0<=value<=2,
                        'HISTORICAL_POSITION_ERROR_INVALID')
                errors[rid].append(value)
    require(all(errors.values()),'HISTORICAL_POSITION_SAMPLES_MISSING')
    return dict(path=str(path),sha256=sha,profile={'0':6.0,'1':8.0},
                samples={r:len(errors[r]) for r in RIDS},
                max_sampled_position_error_cm={r:max(errors[r]) for r in RIDS},
                current_pose_independently_measured=False,profile_12_certified=False)


def verified_initial_trial(report, sources, script_sha):
    """Accept only a completed and visually verified physical R3 single pulse.

    This is integration evidence, not a certificate of absolute accuracy or
    continuous safety. It permits a subsequent bounded supervised segment.
    """
    try:
        actions=report['actions']; counts=report['completed_pulses']; remote=report['remote_final']
        attempted=report['physical_move_attempts']
        if not (report['experiment']==EXPERIMENT and report['mode']=='EXECUTE'
                and report['revision']=='R3' and report['maximum_pulses']==1
                and report['result'] in ('SEGMENT_VERIFIED','PARTIAL_SAFE_STOP')
                and report['cleanup_completed'] is True and report['error'] is None
                and report['sources']==sources and report['script_sha256']==script_sha
                and report['live_marker_limits']==LIVE_LIMITS
                and report['navigation_authorized'] is False
                and report['mission_goal_verified'] is False
                and counts==attempted=={'0':0,'1':1}
                and len(actions)==1 and actions[0]['robot_id']=='1'
                and actions[0]['action'] in ALLOWED['1'] and actions[0]['result']=='PASS'
                and actions[0]['verify_response']['completed_pulses']==1
                and actions[0]['execution']['response']['simulated'] is False
                and actions[0]['execution']['response']['software_stopped'] is True
                and actions[0]['execution']['response']['disarmed'] is True
                and remote['trial_completed'] is True and remote['completed_pulses']==1
                and remote['physical_move_attempts']==1):
            return False
        a=actions[0]
        if not (a['before']['frame_id']<a['after1']['frame_id']<a['after2']['frame_id']
                and a['before']['session']==a['after1']['session']==a['after2']['session']
                and a['after2']['sensor_timestamp_ns']>a['after1']['sensor_timestamp_ns']>a['before']['sensor_timestamp_ns']):
            return False
        for row in (a['before'],a['after1'],a['after2']):
            if row['feedback_checks_pass'] is not True or row['experimental_geometry_pass'] is not True:
                return False
            for rid in RIDS:
                err=row['robots'][rid]['marker_size_max_error_percent']
                if type(err) not in (int,float) or not math.isfinite(err) or not 0<=err<=LIVE_LIMITS[rid]:
                    return False
        return True
    except (KeyError,TypeError,IndexError,ValueError):
        return False


def find_initial_trial(p):
    sha=digest(__file__)
    for path in sorted(EVIDENCE.glob('exp64_exp66l_r3_execute_*/summary.json'),reverse=True):
        try:
            raw=path.read_bytes(); report=json.loads(raw)
        except (OSError,ValueError):
            continue
        if verified_initial_trial(report,p['sources'],sha):
            return {'path':str(path),'sha256':hashlib.sha256(raw).hexdigest()}
    return None


def r3_contract_tests():
    # Synthetic data only. Current observation must be preserved, and evidence
    # of unverified/failed/old-profile actuation must not unlock a longer segment.
    row={'robots':{rid:dict(x_cm=21 if rid=='0' else 72,y_cm=50,robot_heading_deg=90,
                            marker_size_max_error_percent=5 if rid=='0' else 9)
                   for rid in RIDS},'session':'R3_TEST','frame_id':1,'sensor_timestamp_ns':1,
         'feedback_checks_pass':True,'experimental_geometry_pass':True}
    current=copy.deepcopy(row);current['robots']['1']['y_cm']=65
    require(live_poses(current)['1']['y_cm']==65 and live_poses(row)['1']['y_cm']==50,'R3_STALE_POSE')
    def frame(i):
        return {**copy.deepcopy(current),'frame_id':i,'sensor_timestamp_ns':i}
    test=dict(experiment=EXPERIMENT,revision='R3',mode='EXECUTE',maximum_pulses=1,
              result='PARTIAL_SAFE_STOP',cleanup_completed=True,error=None,sources={'a':'b'},
              script_sha256='test',live_marker_limits=LIVE_LIMITS, navigation_authorized=False,
              mission_goal_verified=False,completed_pulses={'0':0,'1':1},physical_move_attempts={'0':0,'1':1},
              actions=[dict(robot_id='1',action='FORWARD',result='PASS',before=frame(1),after1=frame(2),after2=frame(3),
                            verify_response={'completed_pulses':1},execution={'response':{'simulated':False,'software_stopped':True,'disarmed':True}})],
              remote_final=dict(trial_completed=True,completed_pulses=1,physical_move_attempts=1))
    require(verified_initial_trial(test,{'a':'b'},'test'),'R3_VALID_TRIAL_REJECTED')
    for mutate in (lambda r:r.update(result='FAIL'),lambda r:r.update(cleanup_completed=False),
                   lambda r:r.update(script_sha256='old'),lambda r:r.update(completed_pulses={'0':0,'1':0}),
                   lambda r:r['actions'][0].update(result='PENDING'),
                   lambda r:r['actions'][0]['execution']['response'].update(simulated=True),
                   lambda r:r['actions'][0]['after2']['robots']['1'].update(marker_size_max_error_percent=12.01),
                   lambda r:r['actions'][0]['after2'].update(frame_id=1),
                   lambda r:r['remote_final'].update(completed_pulses=0),
                   lambda r:r.update(live_marker_limits={'0':6,'1':8})):
        item=copy.deepcopy(test);mutate(item)
        require(not verified_initial_trial(item,{'a':'b'},'test'),'R3_INVALID_TRIAL_ACCEPTED')
    print('R3 CURRENT POSE AND INITIAL TRIAL CONTRACTS: 12/12 PASS',flush=True)


def report_folder(label):
    folder = EVIDENCE / ('exp64_exp66l_r3_' + label + '_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    folder.mkdir(mode=0o700)
    return folder


def publish(p, folder, report):
    path = folder / 'summary.json'
    p['ipc'].publish(path, report)
    print('RESULT:', report['result'], 'ERROR:', report.get('error'), flush=True)
    if 'completed_pulses' in report:
        print('VERIFIED PULSES:', report['completed_pulses'], 'STATE:', report.get('segment_state'), flush=True)
    print('REPORT:', path, 'SHA256:', digest(path), flush=True)
    return int(report['result'] == 'FAIL')


def preflight(p):
    from src.navigation.physical_feedback_exp65f_v422 import verify_post_stop_stability
    g, c, ipc, planner = p['g'], p['c'], p['ipc'], p['planner']
    require(input('Motor supplies OFF, no server, fixed measured scene, clear arena. Type READY: ') == 'READY', 'OPERATOR_CANCELLED')
    measured = p.get('measured')
    folder = report_folder('preflight')
    report = dict(experiment=EXPERIMENT, mode='PREFLIGHT', result='FAIL', error=None, rows=[], decisions=[],
                  requests=[], sources=p['sources'], script_sha256=digest(__file__), physical_commands_sent=0,
                  live_marker_limits=LIVE_LIMITS, revision='R3', operator_measured_xy_cm=measured, independent_position_pass=False,
                  historical_calibration=p['historical_calibration'], pose_source='CURRENT_M4_CAMERA',
                  navigation_authorized=False, cleanup_completed=False, goal_verified=False)
    cam = camera_class(p)(ipc, folder, 4, report)
    try:
        with ExitStack() as stack:
            stack.callback(cam.close); cam.start()
            a = cam.read(c.clock()); b = cam.read(a['sensor_timestamp_ns'] + c.PAIR_NS)
            static_r2(planner.model, a); static_r2(planner.model, b); verify_post_stop_stability(a,b)
            for rid in RIDS:
                row = cam.read(c.clock()); static_r2(planner.model,row); verify_post_stop_stability(b,row); b=row
                kind,d,proof,plan_ms = fresh_selection(p,row,rid,0,report['decisions'])
                print('ROBOT:',rid,kind,d['reason'],flush=True)
                if kind == 'ACTION':
                    req = bound_fresh_request(p,row,rid,d,proof); report['requests'].append(req)
                    print('R1 PLANNER MS:',round(plan_ms,3),'FRAME RESERVE MS:',round(req['remaining_ms'],3),flush=True)
                    print('CANDIDATE:',req['action'],'PASS; RESERVE MS:',req['remaining_ms'],flush=True)
            if measured is not None:
                errors=[position_errors(row,measured) for row in report['rows']]
                report['position_errors_cm']=errors
                report['independent_position_pass']=all(e<=2.0 for q in errors for e in q.values())
                require(report['independent_position_pass'],'INDEPENDENT_POSITION_ERROR_GT_2CM')
            print('R2 DIMENSION MAX:',{r:max(q['robots'][r]['marker_size_max_error_percent'] for q in report['rows']) for r in RIDS},flush=True)
            report['current_poses']=live_poses(b)
            print('R3 CURRENT POSES:',json.dumps(report['current_poses']),flush=True)
            print('HISTORICAL CALIBRATION (6/8, sampled):',p['historical_calibration']['max_sampled_position_error_cm'],flush=True)
            print('INDEPENDENT CURRENT POSITION CHECK:',report['independent_position_pass'],'(optional metric audit; not inferred from camera)',flush=True)
            if measured is not None: print('POSITION ERRORS CM:',report['position_errors_cm'],flush=True)
            report['diagnosis'] = diagnosis(planner,b)
            print(json.dumps(report['diagnosis'],indent=2),flush=True)
            cam.finish()
        report['cleanup_completed']=True; report['result']='PASS' if report['requests'] else 'BLOCKED'
    except BaseException as exc:
        report['error']=repr(exc)
    return publish(p,folder,report)


def reviewed(p, path, sha):
    path = path.resolve()
    require(path.name=='summary.json' and path.parent.parent==EVIDENCE.resolve()
            and path.parent.name.startswith('exp64_exp66l_r3_preflight_'),'INVALID_PREFLIGHT_PATH')
    pre=read_verified(path,sha)
    require(pre['experiment']==EXPERIMENT and pre['mode']=='PREFLIGHT' and pre['result']=='PASS'
            and pre['cleanup_completed'] is True and pre['error'] is None
            and pre['physical_commands_sent']==0 and pre['navigation_authorized'] is False
            and pre['sources']==p['sources'] and pre['script_sha256']==digest(__file__)
            and len(pre['rows'])==4 and pre['requests'] and pre['live_marker_limits']==LIVE_LIMITS
            and pre['revision']=='R3' and pre['pose_source']=='CURRENT_M4_CAMERA'
            and pre['historical_calibration']==p['historical_calibration']
            and pre['current_poses']==live_poses(pre['rows'][-1]),'INVALID_R3_PREFLIGHT')
    return pre


def execute(p, pre, pre_sha, maximum):
    from run_exp66h_coordinator_v422 import schedule_segment
    from run_exp66k_coordinator_v422 import Budget
    from src.navigation.physical_feedback_exp65f_v422 import verify_action_pair, verify_post_stop_stability
    from src.execution.cooperative_mission_transport_v421 import CooperativeTransport
    from src.execution.thymio_physical import ThymioPhysicalAdapter
    from src.execution.thymio_cooperative_telemetry_v421 import CooperativeTelemetryCapture
    from scripts.run_cooperative_physical_trial_v421 import thymio_stopped
    g,c,ipc,old,planner = p['g'],p['c'],p['ipc'],p['old'],p['planner']
    initial_trial=find_initial_trial(p) if maximum>1 else None
    require(maximum==1 or initial_trial is not None,'R3_VERIFIED_INITIAL_PULSE_REQUIRED_FOR_MULTI_PULSE')
    print('R3 experimental marker limits 6/12; fresh camera poses, no claimed independent current position measurement. Historical sampled checks used only as calibration evidence. Experimental supervised forward and Keyestudio right rotation only. No autonomous authorization. No automatic retry.')
    print('Required: physically contained level arena; no persons or animals in movement area; independent immediate motor power cutoffs; operator present outside movement area; video recording; battery protection; Pi4 USB-C disconnected; no concurrent motor controllers; fixed camera/markers/objects. Entire planned corridor must have independently measured unobstructed clearance of at least 10 cm from the entire moving body to rigid obstacles, other robot and arena edge, including the right rotation envelope; Keyestudio goal is an empty waypoint, not an unmodelled obstacle.')
    phrase='SUPERVISED EXP66L '+str(maximum)
    require(input('Type '+phrase+': ')==phrase,'OPERATOR_CANCELLED')
    folder=report_folder('execute'); budget=Budget(maximum)
    report=dict(experiment=EXPERIMENT,mode='EXECUTE',result='FAIL',error=None,rows=[],decisions=[],actions=[],blocks=[],
                sources=p['sources'],script_sha256=digest(__file__),preflight_sha256=pre_sha,
                revision='R3',maximum_pulses=maximum,initial_trial_evidence=initial_trial,
                historical_calibration=p['historical_calibration'],independent_current_position_certified=False,
                physical_move_attempts=budget.attempts,completed_pulses=budget.completed,live_marker_limits=LIVE_LIMITS,
                navigation_authorized=False,mission_goal_verified=False,rotation_sweep_certified=False,
                uncertainty_bound_certified=False,physical_stopping_bound_certified=False,
                continuous_corridor_validated=False,cleanup_completed=False)
    cam=camera_class(p)(ipc,folder,44,report)
    terminal_stop=False
    try:
        with ExitStack() as stack:
            stack.callback(cam.close);cam.start()
            transport=CooperativeTransport(port=PORT);adapter=ThymioPhysicalAdapter();capture=CooperativeTelemetryCapture()
            def close_transport():
                if terminal_stop:
                    try:
                        if transport.stream is not None: transport.stream.close()
                    finally:
                        if transport.connection is not None: transport.connection.close()
                else: transport.close()
            stack.callback(close_transport);stack.callback(capture.close);capture.install();stack.callback(adapter.close)
            status=adapter.connect();capture.bind_controller(adapter.controller)
            require(status['stopped'] is True and status['executor_loaded'] is True,'THYMIO_INITIAL_STATE_INVALID')
            thymio_stopped(adapter,capture)
            require(input('Start EXP66L server with same maximum; type CONNECT EXP66L: ')=='CONNECT EXP66L','CONNECT_CANCELLED')
            deadline=c.clock()+175_000_000_000;transport.connect()
            with transport.lock:transport.stream=c.PhysicalStream(transport.stream)
            def health():transport.check_health();require(c.clock()<deadline,'MISSION_TIMEOUT')
            def both_stopped():
                health();res=transport.send('HEARTBEAT')
                require(res.get('experiment')==EXPERIMENT and res.get('maximum_pulses')==maximum,'WRONG_REMOTE_SERVER')
                require(all(res.get(k) is True for k in ('healthy','disarmed','software_stopped')),'REMOTE_NOT_STOPPED')
                t=thymio_stopped(adapter,capture);health();return t
            def read(cutoff):
                row=cam.read(cutoff,health);static_r2(planner.model,row);return row
            def pair(cutoff):
                a=read(cutoff);b=read(a['sensor_timestamp_ns']+c.PAIR_NS);verify_post_stop_stability(a,b);return a,b
            # Do not use prior robot positions as an execution reference.
            # Both current observations must pass static safety and stationarity;
            # all subsequent decisions are freshly computed on the new frames.
            both_stopped(); a,b=pair(c.clock())
            report['initial_observation']=b
            report['initial_poses']=live_poses(b)
            print('R3 EXECUTION CURRENT POSES:',json.dumps(report['initial_poses']),flush=True)
            previous=b
            def next_row():
                nonlocal previous
                row=read(c.clock());verify_post_stop_stability(previous,row);previous=row;return row
            def choose(row,rid,attempts):
                return select(planner,row,rid,attempts,report['decisions'])
            def stop_without_action(reason):
                nonlocal terminal_stop
                require(budget.pending is None and budget.attempts==budget.completed,'UNVERIFIED_ACTION')
                report['blocks'].append({'reason':reason})
                transport.shutdown.set()
                if transport.thread is not None:
                    transport.thread.join(timeout=1);require(not transport.thread.is_alive(),'HEARTBEAT_SHUTDOWN_TIMEOUT')
                require(transport.fault is None,'TRANSPORT_FAULT')
                ack=transport.send('STOP');require(ack['revoked'] is True,'STOP_UNCONFIRMED')
                require(ack['completed_pulses']==budget.completed['1']==ack['physical_move_attempts'],'REMOTE_STOP_COUNTER_MISMATCH')
                terminal_stop=True;report['remote_stop']=ack
            def dispatch(row,rid,d,budget):
                nonlocal previous
                rec=dict(robot_id=rid,action=d['proposed_action'],planning=row,planning_decision=d,result='PENDING');report['actions'].append(rec)
                if rid=='1':
                    expected,scheduled=old.phase(row['sensor_timestamp_ns'],c.clock())
                    while c.clock()<scheduled:health();time.sleep(min(max(0,(scheduled-c.clock())/1e9),.002))
                    health();start=c.clock();require(0<=start-scheduled<=old.PHASE_TOL,'CHALLENGE_SCHEDULE_MISSED')
                    grant=transport.send('CHALLENGE');received=c.clock()
                    require(grant['ttl_ms']==500 and isinstance(grant['nonce'],str) and grant['nonce'],'INVALID_GRANT')
                    before=read(received);sensor=before['sensor_timestamp_ns']
                    require(sensor>received and abs(sensor-expected)<old.PHASE_TOL,'EXPECTED_SENSOR_PHASE_MISSED')
                    verify_post_stop_stability(row,before)
                    kind,d,proof,plan_ms=fresh_selection(p,before,rid,budget.attempts[rid],report['decisions'])
                else:
                    before=read(row['sensor_timestamp_ns']);sensor=before['sensor_timestamp_ns']
                    verify_post_stop_stability(row,before);kind,d,proof,plan_ms=fresh_selection(p,before,rid,budget.attempts[rid],report['decisions'])
                rec.update(before=before,decision=d,planner_ms=plan_ms)
                if kind!='ACTION':
                    rec['result']='NOT_EXECUTED';stop_without_action('FRESH_DECISION_REJECTED:'+d['reason']);return 'TERMINAL_STOP'
                health();require(adapter.status()['stopped'] is True,'THYMIO_STOP_NOT_CONFIRMED')
                req=bound_fresh_request(p,before,rid,d,proof);rec['execution_request']=req
                action=req['action'];rec['action']=action
                if rid=='0':
                    remaining=sensor+TTL-c.clock();require(remaining>=50_000_000,'INSUFFICIENT_DISPATCH_RESERVE');budget.claim(rid,action)
                    movement=adapter.controller.impulso(req['left'],req['right'],req['duration_ms']/1000,deadline=time.monotonic()+remaining/1e9)
                    require(movement['ack_received'] is True and movement['done_received'] is True,'THYMIO_EXECUTION_UNCONFIRMED')
                    done=capture.find_done(movement['sequence']);stop_ns=thymio_stopped(adapter,capture);health()
                    rec['execution']=dict(movement=movement,done_event=done,stop_ns=stop_ns);cutoff=max(stop_ns,both_stopped())
                else:
                    now=c.clock()
                    rec['timing_before_dispatch']=dict(frame_age_ms=(now-sensor)/1e6,
                        challenge_age_ms=(now-start)/1e6,remaining_ms=(start+TTL-now)/1e6,
                        challenge_rtt_ms=(received-start)/1e6,planner_ms=plan_ms)
                    print('R1 DISPATCH TIMING:',rec['timing_before_dispatch'],flush=True)
                    if start+TTL-now<c.MIN_DISPATCH_RESERVE:
                        rec['result']='NOT_EXECUTED';stop_without_action('INSUFFICIENT_AUTHORIZATION_RESERVE');return 'TERMINAL_STOP'
                    rec['dispatch_timing']=c.validate_dispatch(sensor,c.clock(),start,received);budget.claim(rid,action)
                    action_start=c.clock();command_id=uuid.uuid4().hex
                    result=transport.send('ACTION',nonce=grant['nonce'],command_id=command_id,action=action,visual_session=before['session'],frame_id=before['frame_id'],perception_valid=True)
                    stop_ns=c.clock();rec['execution']=dict(command_id=command_id,response=result,stop_ns=stop_ns)
                    require(result['simulated'] is False and result['software_stopped'] is True and result['disarmed'] is True and result['command_id']==command_id,'KEYESTUDIO_EXECUTION_UNCONFIRMED')
                    require(transport.physical_attempts==budget.attempts[rid]==result['physical_move_attempts'],'REMOTE_ATTEMPT_MISMATCH')
                    rec['activation_reserve_ms']=c.activation_reserve({**result,'physical_move_attempts':1})
                    cutoff=stop_ns+c.SETTLE_NS
                    while c.clock()<cutoff:health();time.sleep(.01)
                a,b=pair(cutoff);rec.update(after1=a,after2=b,motion_metrics=verify_action_pair(before,a,b,rid,action))
                if action=='FORWARD':
                    for after in (a,b):
                        require(planner.model.distance(rid,before['robots'][rid])-planner.model.distance(rid,after['robots'][rid])>=.2,'INSUFFICIENT_PROGRESS')
                if rid=='1':
                    health();c.validate_dispatch(b['sensor_timestamp_ns'],c.clock())
                    v=transport.send('VERIFY',command_id=command_id,visual_session=b['session'],frame_id=b['frame_id'],visual_stop_verified=True)
                    ack=c.clock();rec['verify_response']=v
                    require(v['completed_pulses']==budget.attempts[rid] and 0<=ack-b['sensor_timestamp_ns']<=TTL and 0<=ack-action_start<2_000_000_000,'VERIFY_WINDOW_OR_COUNTER_INVALID')
                both_stopped();budget.confirm(rid,action);rec['result']='PASS';previous=b
                print('VERIFIED:',rid,action,budget.completed,flush=True)
            state=schedule_segment(budget,next_row,choose,dispatch,report['blocks']);report['segment_state']=state
            if not terminal_stop:
                both_stopped();final=transport.send('COMPLETE');report['remote_final']=final
                require(final['trial_completed'] is True and final['completed_pulses']==budget.completed['1']==final['physical_move_attempts'] and final['mission_goal_verified'] is False,'REMOTE_COMPLETE_FAILED')
            report['final_observation']=previous;report['diagnosis']=diagnosis(planner,previous)
            report['estimated_goals']=dict(budget.goals)
            cam.finish()
        report['cleanup_completed']=True
        report['result']='SEGMENT_VERIFIED' if state=='SEGMENT_COMPLETED' else 'PARTIAL_SAFE_STOP'
        if maximum==1 and verified_initial_trial(report,p['sources'],digest(__file__)):
            print('R3 INITIAL VERIFIED PULSE: PASS; NEXT SEGMENT MAXIMUM: 5 (SUPERVISED)',flush=True)
    except BaseException as exc:
        budget.abort();report['error']=repr(exc);print('CUT BOTH MOTOR POWERS; VERIFY STOP; NO AUTOMATIC RETRY',flush=True)
    return publish(p,folder,report)


def check(planner, base):
    row=copy.deepcopy(base['rows'][-1]);print(json.dumps(diagnosis(planner,row),indent=2))
    import run_exp66g_coordinator_candidate_v422 as g
    for rid in RIDS:
        kind,d=select(planner,row,rid,0,[])
        print('ROBOT',rid,kind,d['reason'],'REJECTIONS:',d['offline'].get('rejected'),flush=True)
        if kind=='ACTION':
            req=request({'g':g,'planner':planner,'live':False},row,rid,d,row['sensor_timestamp_ns']+350_000_000)
            print('SYNTHETIC REQUEST:',req,flush=True)
    # Model-only replay of the remaining Keyestudio path; this does not certify
    # the future real dimensional measurements or the continuous rotation bound.
    trace=[]
    from types import SimpleNamespace
    for i in range(25):
        now=row['sensor_timestamp_ns']+350_000_000
        p={'g':g,'planner':planner,'c':SimpleNamespace(clock=lambda: now),'live':False}
        kind,d,proof,_=fresh_selection(p,row,'1',i,[])
        if kind!='ACTION':break
        old_req=request(p,row,'1',d,now)
        new_req=bound_fresh_request(p,row,'1',d,proof)
        require(old_req==new_req,'R1_REQUEST_REGRESSION')
        modified=copy.deepcopy(row);modified['frame_id']+=1
        try:bound_fresh_request(p,modified,'1',d,proof)
        except RuntimeError as err:require(str(err)=='FRESH_FRAME_BINDING_MISMATCH','WRONG_REJECTION')
        else:raise RuntimeError('STALE_PROOF_ACCEPTED')
        row['robots']['1'].update(d['candidate']['predicted_pose']);row['frame_id']+=1
        trace.append(d['proposed_action'])
    print('KEYESTUDIO REPLAY:',kind,'PULSES:',len(trace),'ACTIONS:',trace,
          'DISTANCE CM:',round(planner.model.distance('1',row['robots']['1']),3),flush=True)
    print('R1 REQUEST EQUIVALENCE AND CHANGED FRAME REJECTION: PASS')
    print('CHECK COMPLETE; NO CAMERA, NETWORK OR MOTOR ACCESS')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    mode=parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--self-test',action='store_true');mode.add_argument('--check',action='store_true');mode.add_argument('--preflight',action='store_true');mode.add_argument('--execute',action='store_true')
    parser.add_argument('--max-pulses',type=int,choices=range(1,6),default=1)
    parser.add_argument('--preflight-report',type=Path);parser.add_argument('--preflight-sha256')
    parser.add_argument('--measured-xy',type=float,nargs=4,metavar=('T_X','T_Y','K_X','K_Y'))
    args=parser.parse_args()
    size_contract_tests(); r3_contract_tests()
    if args.self_test:return 0
    planner,base,_=prepare_offline()
    if args.check:check(planner,base);return 0
    p=prepare_live(planner,base)
    if args.preflight:
        if args.measured_xy is not None:
            x0,y0,x1,y1=args.measured_xy
            require(all(math.isfinite(v) for v in args.measured_xy) and 0<=x0<=100 and 0<=x1<=100 and 0<=y0<=130 and 0<=y1<=130,'INVALID_MEASURED_COORDINATES')
            p['measured']={'0':[x0,y0],'1':[x1,y1]}
        return preflight(p)
    require(args.preflight_report is not None and args.preflight_sha256 is not None,'PREFLIGHT_REQUIRED')
    return execute(p,reviewed(p,args.preflight_report,args.preflight_sha256),args.preflight_sha256,args.max_pulses)


if __name__=='__main__':raise SystemExit(main())

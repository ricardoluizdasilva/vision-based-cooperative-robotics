"""V422 supervised two-pulse experimental coordinator. Default: no actuation.

Camera acquisition is on demand, in system Python. The decision process is in
conda thymio. A passed preflight is required but is not physical authorization.
The geometric supervisor remains simulation-only; the operator authorizes only
this contained, low-speed experiment. No autonomous mission or automatic retry.
"""
import argparse
import copy
import hashlib
import json
import math
import os
import signal
import socket
import subprocess
import sys
import time
from contextlib import ExitStack
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
EVIDENCE = ROOT / 'evidencias/seguranca/v422'
TTL = 500_000_000
MIN_DISPATCH_RESERVE = 50_000_000
PAIR_NS = 100_000_000
SETTLE_NS = 500_000_000
RIDS = ('0', '1')
NOMINAL = {'0': (24, 27), '1': (72, 39)}
BASELINE = 'exp63d_authorization_20261212_015323_373069/summary.json'
BASELINE_SHA = '3b7dccb5efb85f1c399fe159a9120cf376f0805446dafd0a38c179a600ab392f'
EXPECTED = {
    'scripts/validar_autorizacao_integrada_v422.py': 'a9117de9effc56bd3cc05a14a1d57187953f14f9b1043ffd300ec2388c724275',
    'scripts/validar_ipc_m4_v422.py': '15377997af860bf714a847b6025a7f2098235275d0adee957bc82a116634d7f2',
    'scripts/validar_sequencia_live_v422.py': '31b30a89bf838d35e2dfad992c7b7653ea0411c332824bbac0888d747582a8ca',
    'scripts/run_cooperative_physical_trial_v421.py': '9236a41eb92418009bbac1d364207d738b93534ffc7b1968b4d97ca67dd30735',
    'scripts/run_cooperative_two_pulse_trial_v42105.py': '7022c31bdfa26cafbdf23544c93af9389d615074d91761b2572c87137b399587',
    'src/execution/thymio_physical.py': '70e658051032d575da954fc2d1dffdd66467844df6ceef21d8254cdc086d8fd4',
    'src/execution/thymio_cooperative_telemetry_v421.py': '4c55360dcdf64b3e2bc372fce1e72033ec5033485b971b591fdcbea235b02110',
    'src/navigation/physical_feedback_v421.py': '0d6d80b98ccb95594abb522d0ea7da01a0f476c5ebb05d755efbf06e5d6173d6',
    'src/execution/cooperative_mission_transport_v421.py': 'afa645c5444ca311f248b2b2c7c09baa02ed46bfae1197457f53accf7c798845',
    'src/navigation/conservative_supervisor_v422.py': '91974e04ceefa58ea86c4c64d3b2786a2d4aadc3cc720904786830f489a0b7e6',
}


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def clock():
    return time.clock_gettime_ns(time.CLOCK_BOOTTIME)


def validate_dispatch(sensor, now, challenge_start=None, received=None):
    require(type(sensor) is int and type(now) is int and 0 <= now-sensor <= TTL,
            'STALE_OR_FUTURE_DISPATCH')
    if challenge_start is None:
        require(received is None, 'INCOMPLETE_CHALLENGE')
        return {'dispatch_age_ms': (now-sensor)/1e6}
    require(type(challenge_start) is int and type(received) is int
            and 0 <= challenge_start <= received < sensor <= now,
            'CHALLENGE_CAPTURE_ORDER_INVALID')
    remaining = challenge_start + TTL - now
    require(remaining >= MIN_DISPATCH_RESERVE, 'INSUFFICIENT_AUTHORIZATION_RESERVE')
    return {'dispatch_age_ms': (now-sensor)/1e6,
            'challenge_rtt_ms': (received-challenge_start)/1e6,
            'challenge_to_capture_ms': (sensor-received)/1e6,
            'conservative_remaining_ms': remaining/1e6}


class PulseBudget:
    def __init__(self):
        self.attempts = {'0': 0, '1': 0}
        self.completed = {'0': 0, '1': 0}
        self.fault = False

    def claim(self, rid):
        require(not self.fault and rid in RIDS, 'PULSE_BUDGET_FAULT')
        require(self.attempts[rid] == 0, 'NO_RETRY')
        require(rid == '0' or self.completed['0'] == 1, 'ROBOT_ORDER_INVALID')
        self.attempts[rid] = 1

    def confirm(self, rid):
        require(not self.fault and self.attempts[rid] == 1 and self.completed[rid] == 0,
                'INVALID_COMPLETION')
        self.completed[rid] = 1

    def abort(self):
        self.fault = True


def activation_reserve(response):
    require(response['simulated'] is False and response['software_stopped'] is True
            and response['disarmed'] is True and response['physical_move_attempts'] == 1,
            'PHYSICAL_RESPONSE_INVALID')
    a = response['activation']
    require(a['available'] is True and a['activation_valid'] is True
            and a['authorization_expired'] is False, 'ACTIVATION_INVALID')
    first, all_on, deadline, stopped = (a[k] for k in (
        'pwm_first_on_ns', 'pwm_all_on_ns', 'authorization_deadline_ns', 'stop_completed_ns'))
    require(all(type(v) is int for v in (first, all_on, deadline, stopped))
            and 0 < first <= all_on < deadline and stopped >= all_on, 'ACTIVATION_TRACE_INVALID')
    return (deadline-all_on)/1e6


def initial_check(row):
    for rid, xy in NOMINAL.items():
        p = row['robots'][rid]
        require(math.dist(xy, (p['x_cm'], p['y_cm'])) <= 2
                and 85 <= p['robot_heading_deg'] <= 95, 'INITIAL_REGION_INVALID:'+rid)


def self_test():
    """Standard-library contract tests, not hardware or integrated regression."""
    tests = 0

    def accept(fn):
        nonlocal tests
        fn()
        tests += 1

    def reject(fn, reason):
        nonlocal tests
        try:
            fn()
        except RuntimeError as exc:
            require(str(exc) == reason, 'WRONG_TEST_FAILURE:'+str(exc))
        else:
            raise AssertionError('UNEXPECTED_ACCEPTANCE:'+reason)
        tests += 1

    accept(lambda: validate_dispatch(1_000_000_000, 1_500_000_000))
    reject(lambda: validate_dispatch(1_000_000_000, 1_500_000_001), 'STALE_OR_FUTURE_DISPATCH')
    reject(lambda: validate_dispatch(1_000_000_000, 999_999_999), 'STALE_OR_FUTURE_DISPATCH')
    accept(lambda: validate_dispatch(1_060_000_000, 1_450_000_000, 1_000_000_000, 1_010_000_000))
    reject(lambda: validate_dispatch(1_010_000_000, 1_400_000_000, 1_000_000_000, 1_010_000_000), 'CHALLENGE_CAPTURE_ORDER_INVALID')
    reject(lambda: validate_dispatch(1_060_000_000, 1_450_000_001, 1_000_000_000, 1_010_000_000), 'INSUFFICIENT_AUTHORIZATION_RESERVE')
    b = PulseBudget()
    reject(lambda: b.claim('1'), 'ROBOT_ORDER_INVALID')
    accept(lambda: b.claim('0'))
    reject(lambda: b.claim('0'), 'NO_RETRY')
    reject(lambda: b.claim('1'), 'ROBOT_ORDER_INVALID')
    accept(lambda: b.confirm('0'))
    accept(lambda: b.claim('1'))
    reject(lambda: b.claim('1'), 'NO_RETRY')
    b.abort()
    reject(lambda: b.confirm('1'), 'INVALID_COMPLETION')
    reject(lambda: b.claim('1'), 'PULSE_BUDGET_FAULT')
    response = {'simulated':False, 'software_stopped':True, 'disarmed':True, 'physical_move_attempts':1,
                'activation': {'available':True, 'activation_valid':True, 'authorization_expired':False,
                               'pwm_first_on_ns':10, 'pwm_all_on_ns':20, 'authorization_deadline_ns':30, 'stop_completed_ns':40}}
    accept(lambda: activation_reserve(response))
    reject(lambda: activation_reserve({**response, 'simulated':True}), 'PHYSICAL_RESPONSE_INVALID')
    reject(lambda: activation_reserve({**response, 'physical_move_attempts':2}), 'PHYSICAL_RESPONSE_INVALID')
    bad = copy.deepcopy(response); bad['activation']['pwm_all_on_ns'] = 30
    reject(lambda: activation_reserve(bad), 'ACTIVATION_TRACE_INVALID')
    print(f'V422 COORDINATOR CONTRACT TESTS: {tests}/{tests} PASS', flush=True)
    print('PHYSICAL COMMANDS SENT: 0', flush=True)



def producer(folder, count):
    import validar_ipc_m4_v422 as ipc
    require(count in (3, 8), 'INVALID_FRAME_BUDGET')
    import numpy as np
    from picamera2 import Picamera2
    from observar_m4_v422 import detector, record_markers, estimate_frame, SIZE, CROP
    from recuperar_calibracao_v422 import recover
    from src.navigation.localization_v422 import FrozenLocalization

    loc = FrozenLocalization.load(ROOT)
    geo = json.loads((ROOT / 'config/geometry_v422_100x130.json').read_text())
    world = np.array([geo['aruco']['fixed_markers'][str(i)][:2] for i in (10, 11, 12, 13)], dtype=np.float32)
    camera = np.array([50, -45, 105], dtype=float)
    det = detector()
    gate = ipc.ShadowFeedback(ipc.evaluate_size, ipc.LIMITS)
    cam = Picamera2()
    started = False
    last = -1

    def capture(cutoff):
        nonlocal last
        deadline = time.monotonic() + 1.2
        skipped = 0
        while time.monotonic() < deadline:
            req = cam.capture_request()
            try:
                md = req.get_metadata()
                ts = int(md['SensorTimestamp'])
                require(ts > last and ts <= ipc.clock(), 'INVALID_RAW_TIMESTAMP')
                last = ts
                if ts <= cutoff:
                    skipped += 1
                    continue
                image = req.make_array('main').copy()
            finally:
                req.release()
            r = record_markers(image, md, det)
            require(r['scaler_crop'] == CROP and 0 <= ipc.clock()-ts <= TTL, 'INVALID_CAPTURE')
            r['sensor_timestamp_ns'] = ts
            return r, skipped
        raise RuntimeError('CAPTURE_AFTER_CUTOFF_TIMEOUT')

    try:
        cam.configure(cam.create_video_configuration(main={'size': SIZE, 'format': 'RGB888'}, controls={'FrameRate': 10.0}, queue=False))
        cam.start()
        started = True
        time.sleep(5)
        fit = [capture(-1)[0] for _ in range(5)]
        H, ref, quality = recover(fit, world)
        require(all(q['pass'] for q in quality), 'RECOVERY_FIT_UNSTABLE')
        ipc.publish(folder/'startup.json', {'session': folder.name, 'fit': fit, 'fit_quality': quality, 'homography': H.tolist(), 'reference_px': ref.tolist(), 'navigation_authorized': False})
        for i in range(1, count+1):
            path = folder / f'request_{i:03}.json'
            deadline = time.monotonic() + 90
            while not path.exists():
                require(time.monotonic() < deadline, 'REQUEST_TIMEOUT')
                time.sleep(.002)
            request = json.loads(path.read_text())
            require(request['session'] == folder.name and request['frame_id'] == i and request['diagnostic_only'] is True, 'REQUEST_BINDING')
            cutoff = request['cutoff_ns']
            require(type(cutoff) is int and 0 <= cutoff <= ipc.clock(), 'INVALID_CUTOFF')
            r, skipped = capture(cutoff)
            row = estimate_frame(r, loc, H, ref, camera)
            row.update(session=folder.name, frame_id=i, sensor_timestamp_ns=r['sensor_timestamp_ns'], localization_valid=False, navigation_authorized=False, physical_commands_sent=0)
            gate.read(row, ipc.clock(), cutoff_ns=cutoff)
            ipc.publish(folder/f'frame_{i:03}.json', {'record': r, 'row': row, 'published_ns': ipc.clock(), 'raw_frames_skipped': skipped})
    finally:
        try:
            if started:
                cam.stop()
        finally:
            cam.close()



def prepare():
    import validar_ipc_m4_v422 as ipc
    import simular_exp61g_v422 as g
    from src.navigation import conservative_supervisor_v422 as sup
    require(socket.gethostname() == 'madrlspiaiwk' and sys.version_info[:2] == (3,10), 'INVALID_HOST_OR_PYTHON')
    sources = {**ipc.SOURCES, **EXPECTED}
    for name, sha in sources.items():
        require(digest(ROOT/name) == sha, 'SOURCE_CHANGED:'+name)
    baseline = ipc.verified(EVIDENCE/BASELINE, BASELINE_SHA)
    require(baseline['result'] == 'PASS' and baseline['physical_commands_sent'] == 0
            and baseline['simulated_action_attempts'] == 1 and baseline['verify_is_simulated'] is True
            and baseline['conservative_remaining_ms'] >= 50 and baseline['remote_activation_reserve_ms'] > 0
            and baseline['actual_robots_stationary'] is True, 'INVALID_AUTHORIZATION_BASELINE')
    require(ipc.LIMITS == {'0':6., '1':8.} and sup.ADDITIONAL_MARGIN_CM == 3
            and sup.POSITION_UNCERTAINTY_CM == 5, 'INVALID_POLICY')
    policy = ipc.verified(ipc.POLICY, ipc.POLICY_SHA)
    require(policy['navigation_authorized'] is False and
            {r:policy['robots'][r]['maximum_size_error_percent'] for r in RIDS} == {'0':5,'1':8}, 'POLICY_CHANGED')
    m = ipc.verified(ipc.FOLDER/'measured_scene_simulation_20261211_232517_191052.json', '1a94bf48227d1b83bb3df2d1956701f3b69ced5d3746123a2961e712d57708a2')
    s = ipc.verified(ipc.FOLDER/'reviewed_scene_20261211_231013_800144.json', 'a2734db0684bb0523bb8ac7edb78007d526fe1f564b8b015b9332e0195dd8a90')
    targets = m['physical_target_centers']
    require(targets['coca_cola']['measured_center_cm'] == [29,84.5]
            and targets['cup']['measured_center_cm'] == [74.5,83.5], 'TARGETS_CHANGED')
    observed = copy.deepcopy(targets)
    for label, name in [('bottle','coca_cola'),('cup','cup')]:
        observed[name]['measured_center_cm'] = s['target_summary'][label]['mean_contact_xy_cm']
    cfg = g.load(g.CONFIG)
    require(cfg['arena'] == {'width_cm':100., 'length_cm':130.}
            and cfg['position_reference'] == 'aruco_marker_center', 'ARENA_CHANGED')
    bodies = {r:g.Footprint(*(cfg['robots'][r][k] for k in ('front_cm','rear_cm','left_cm','right_cm'))) for r in RIDS}
    t, k = (g.load(g.MOTION[r])['actions']['FORWARD'] for r in RIDS)
    require((t['left_motor_target'],t['right_motor_target'],t['duration_ms']) == (100,100,500), 'THYMIO_MODEL_CHANGED')
    require((k['left_duty'],k['right_duty'],k['duration_ms']) == (30,30,100), 'KEYESTUDIO_MODEL_CHANGED')
    motion = {r:g.ExperimentalMotionModel(str(ROOT/g.MOTION[r])) for r in RIDS}
    for name in (g.CONFIG, *g.MOTION.values(), 'src/navigation/geometry_safety_v42105.py',
                 'src/navigation/conservative_supervisor_v42105.py', 'src/navigation/experimental_motion_model.py',
                 'src/navigation/incremental_controller.py'):
        sources[name] = digest(ROOT/name)
    ipc.self_test()
    return ipc, g, sup, targets, observed, bodies, motion, sources


class CameraSession:
    def __init__(self, ipc, folder, count, report):
        self.ipc, self.folder, self.count, self.report = ipc, folder, count, report
        self.child = None
        self.i = 0
        self.gate = ipc.ShadowFeedback(ipc.evaluate_size, ipc.LIMITS)

    def start(self):
        env = os.environ.copy()
        env['PYTHONPATH'] = str(ROOT)+':'+str(ROOT/'scripts')
        env.pop('PYTHONHOME',None); env.pop('LD_LIBRARY_PATH',None)
        self.child = subprocess.Popen(['/usr/bin/python3',str(Path(__file__).resolve()),
                                       '--producer',str(self.folder),'--frames',str(self.count)],cwd=ROOT,env=env)
        start = self.ipc.await_file(self.folder/'startup.json',self.child,30)
        require(start['session'] == self.folder.name and start['navigation_authorized'] is False,'INVALID_STARTUP')
        self.report['startup'] = start
        print('M4 CAMERA READY',flush=True)

    def read(self, cutoff, health=None):
        if health is not None: health()
        self.i += 1
        require(self.i <= self.count,'FRAME_BUDGET_EXHAUSTED')
        self.ipc.publish(self.folder/f'request_{self.i:03}.json',{'session':self.folder.name,'frame_id':self.i,
                         'cutoff_ns':cutoff,'diagnostic_only':True})
        packet = self.ipc.await_file(self.folder/f'frame_{self.i:03}.json',self.child,1.2)
        now = clock(); raw = packet['row']
        require(raw['session'] == self.folder.name and raw['frame_id'] == self.i
                and raw['sensor_timestamp_ns'] <= packet['published_ns'] <= now,'INVALID_PACKET')
        print('FRAME:',self.i,'| AGE MS:',round((now-raw['sensor_timestamp_ns'])/1e6,3),flush=True)
        row = self.gate.read(raw,now,cutoff_ns=cutoff)
        self.report['rows'].append(row)
        if health is not None: health()
        return row

    def finish(self):
        require(self.i == self.count,'INCOMPLETE_CAMERA_SEQUENCE')
        require(self.child.wait(timeout=5) == 0,'PRODUCER_FAILED')

    def close(self):
        if self.child is not None and self.child.poll() is None:
            self.child.terminate()
            try: self.child.wait(timeout=5)
            except subprocess.TimeoutExpired: self.child.kill(); self.child.wait()


class PhysicalStream:
    """Reject simulation envelopes before parsing the physical protocol."""
    def __init__(self, stream): self.stream = stream
    def readline(self, n):
        try:
            raw = self.stream.readline(n)
        except OSError as exc:
            raise RuntimeError("REMOTE_TRANSPORT_FAILURE") from exc

        require(bool(raw), "REMOTE_CONNECTION_CLOSED")

        require(
            len(raw) <= 4096 and raw.endswith(b"\n"),
            "INVALID_OR_INCOMPLETE_REMOTE_RESPONSE",
        )

        try:
            data = json.loads(raw)
        except (ValueError, UnicodeError) as exc:
            raise RuntimeError("INVALID_REMOTE_JSON") from exc

        require(
            isinstance(data, dict),
            "INVALID_REMOTE_RESPONSE_TYPE",
        )
        require('simulated' not in data and 'simulated_move_attempts' not in data
                and 'physical_commands_sent' not in data, 'NOT_PHYSICAL_SERVER_ENVELOPE')
        return raw
    def close(self): self.stream.close()


def run(args):
    from src.navigation.physical_feedback_v421 import verify_stationary, verify_forward
    ipc,g,sup,targets,observed,bodies,motion,sources = prepare()
    script_sha = digest(Path(__file__))
    if args.execute:
        require(args.preflight_report is not None and args.preflight_sha256 is not None, 'REVIEWED_PREFLIGHT_REQUIRED')
        p = args.preflight_report.resolve()
        require(p.parent.parent == EVIDENCE.resolve() and p.parent.name.startswith('exp63dc_preflight_')
                and p.name == 'summary.json','INVALID_PREFLIGHT_PATH')
        pre = ipc.verified(p,args.preflight_sha256)
        require(pre['result'] == 'PASS' and pre['mode'] == 'PREFLIGHT' and pre['script_sha256'] == script_sha
                and pre['sources'] == sources and pre['physical_move_attempts'] == {'0':0,'1':0}
                and pre['navigation_authorized'] is False,'PREFLIGHT_NOT_COMPATIBLE')
        print('REQUIRED: level physically contained arena; no persons or other obstacles in movement area;')
        print('independent immediate physical motor power cutoff for BOTH robots; operator present;')
        print('battery protection verified; Pi4 USB-C power disconnected; no concurrent motor controllers;')
        print('camera, fixed markers, marker mounting, objects and measured positions checked; video ready.')
        print('EXPERIMENTAL ONLY: uncertainties and mechanical stopping bounds NOT certified.')
        require(input('Type SUPERVISED TWO PULSE V422: ') == 'SUPERVISED TWO PULSE V422','OPERATOR_AUTHORIZATION_DENIED')
    else:
        require(input('Motor power physically disabled; arena E unchanged; camera, markers and objects checked. Type READY: ') == 'READY','OPERATOR_CONFIRMATION_DENIED')
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    mode = 'EXECUTE' if args.execute else 'PREFLIGHT'
    folder = EVIDENCE / ('exp63dc_'+mode.lower()+'_'+stamp)
    folder.mkdir(mode=0o700)
    budget = PulseBudget()
    report = {'experiment':'EXP63D_C_V422_TWO_PULSE','mode':mode,'result':'FAIL','error':None,
              'script_sha256':script_sha,'sources':sources,'authorization_baseline_sha256':BASELINE_SHA,
              'physical_move_attempts':budget.attempts,'completed_pulses':budget.completed,
              'actions':[],'rows':[],'navigation_authorized':False,'physical_stopping_bound_certified':False,
              'continuous_corridor_validated':False,'uncertainty_bound_certified':False,
              'scene_assumed_unchanged_operator_checked':True,'objects_live_redetected':False,
              'cleanup_completed':False}
    cam = CameraSession(ipc,folder,8 if args.execute else 3,report)

    def static(row):
        for name,objects in [('MEASURED',targets),('OBSERVED_HISTORICAL',observed)]:
            q=sup.evaluate_static(row['robots'],bodies,objects)
            require(q['conservative_pass'] is True and q['physical_motion_authorized'] is False,'STATIC_REJECTED:'+name)

    def candidate(row,rid):
        static(row)
        predicted=g.predict(motion[rid],row['robots'][rid])
        d={'robot_id':rid,'action':'FORWARD','candidate_accepted':True,'predicted_pose':predicted,'physical_motion_authorized':False}
        evaluations={}
        for name,objects in [('MEASURED',targets),('OBSERVED_HISTORICAL',observed)]:
            q=sup.evaluate_candidate(rid,row['robots'],copy.deepcopy(d),bodies,objects)
            require(q['candidate_accepted'] is True and q['conservative_pass'] is True
                    and q['physical_motion_authorized'] is False and q['navigation_authorized'] is False,'CANDIDATE_REJECTED:'+rid+':'+name)
            evaluations[name]=q
        return evaluations

    def pair(cutoff,health=None):
        a=cam.read(cutoff,health); b=cam.read(a['sensor_timestamp_ns']+PAIR_NS,health)
        verify_stationary(a,b); static(a); static(b)
        return a,b

    def postcheck(before,after1,after2,rid):
        metrics1=verify_forward(before,after1,rid)
        metrics2=verify_forward(before,after2,rid)
        verify_stationary(after1,after2)
        require(all(a['robots'][rid]['y_cm']-before['robots'][rid]['y_cm'] >= .2 for a in (after1,after2)),'INSUFFICIENT_OBSERVED_PROGRESS')
        static(after1); static(after2)
        return metrics1,metrics2

    def interrupted(signum, frame):
        raise KeyboardInterrupt('SIGNAL:'+str(signum))

    old_handlers={s:signal.signal(s,interrupted) for s in (signal.SIGTERM,signal.SIGHUP)}
    try:
        with ExitStack() as stack:
            stack.callback(cam.close); cam.start()
            if not args.execute:
                _,initial=pair(clock()); initial_check(initial)
                before=cam.read(clock()); verify_stationary(initial,before); initial_check(before)
                report['preflight_decisions']={r:candidate(before,r) for r in RIDS}
                # Additional offline check: predicted Thymio state before the Keyestudio.
                synthetic=copy.deepcopy(before)
                synthetic['robots']['0'].update(g.predict(motion['0'],before['robots']['0']))
                report['predicted_second_candidate']=candidate(synthetic,'1')
                report['synthetic_second_candidate_only']=True
                report['preflight_dispatch_timing']=validate_dispatch(before['sensor_timestamp_ns'],clock())
                for rid in RIDS:
                    pose=before['robots'][rid]
                    print('INITIAL:',rid,'| XY:',round(pose['x_cm'],3),round(pose['y_cm'],3),
                          '| HEADING:',round(pose['robot_heading_deg'],3),
                          '| SIZE ERROR:',round(pose['marker_size_max_error_percent'],3),flush=True)
                    for name,q in report['preflight_decisions'][rid].items():
                        print('CANDIDATE:',rid,name,'| MARGIN CM:',round(q['conservative_margin_cm'],3),flush=True)
                for name,q in report['predicted_second_candidate'].items():
                    print('SYNTHETIC SECOND CANDIDATE:',name,'| MARGIN CM:',round(q['conservative_margin_cm'],3),flush=True)
                cam.finish()
                print('V422 PREFLIGHT: PASS | NO ACTUATOR OR TCP CONNECTION',flush=True)
            else:
                from src.execution.cooperative_mission_transport_v421 import CooperativeTransport
                from src.execution.thymio_physical import ThymioPhysicalAdapter
                from src.execution.thymio_cooperative_telemetry_v421 import CooperativeTelemetryCapture
                from scripts.run_cooperative_physical_trial_v421 import execute_thymio, execute_keyestudio, thymio_stopped
                transport=CooperativeTransport(port=18772)
                adapter=ThymioPhysicalAdapter(); capture=CooperativeTelemetryCapture()
                stack.callback(transport.close)
                stack.callback(capture.close); capture.install()
                stack.callback(adapter.close)
                initial_status=adapter.connect(); capture.bind_controller(adapter.controller)
                require(initial_status['stopped'] is True and initial_status['executor_loaded'] is True,'THYMIO_INITIAL_STATE_INVALID')
                thymio_stopped(adapter,capture)
                print('THYMIO STOPPED. Start only the physical server on Pi4, then type CONNECT PHYSICAL.',flush=True)
                require(input() == 'CONNECT PHYSICAL','CONNECT_CANCELLED')
                transport.connect()
                with transport.lock: transport.stream=PhysicalStream(transport.stream)
                def health(): transport.check_health()
                def both_stopped():
                    health()
                    p=transport.send('HEARTBEAT')
                    require(all(p.get(k) is True for k in ('healthy','disarmed','software_stopped')),'REMOTE_NOT_STOPPED')
                    return thymio_stopped(adapter,capture)
                both_stopped()
                _,initial=pair(clock(),health); initial_check(initial)
                both_stopped()
                before=cam.read(clock(),health); verify_stationary(initial,before); initial_check(before)
                record={'robot_id':'0','before':before,'decisions':candidate(before,'0'),'result':'PENDING'}
                report['actions'].append(record)
                require(adapter.status()['stopped'] is True,'THYMIO_STOP_NOT_CONFIRMED')
                health(); record['timing']=validate_dispatch(before['sensor_timestamp_ns'],clock())
                budget.claim('0')
                execution=execute_thymio(adapter,capture,transport,before)
                record['execution']=execution
                cutoff=max(execution['stop_ns'],both_stopped())
                a,b=pair(cutoff,health)
                record['after1'],record['after2']=a,b
                record['motion_metrics']=postcheck(before,a,b,'0')
                both_stopped(); budget.confirm('0'); record['result']='PASS'
                print('THYMIO: VERIFIED PHYSICAL DISPLACEMENT',record['motion_metrics'],flush=True)
                # CHALLENGE must precede the physical observation. The Pi4 enforces
                # its own activation deadline; no comparison of host clocks.
                both_stopped(); challenge_start=clock(); grant=transport.send('CHALLENGE'); received=clock()
                require(grant['ttl_ms']==500 and isinstance(grant['nonce'],str) and grant['nonce'],'INVALID_GRANT')
                before=cam.read(received,health); verify_stationary(b,before)
                record={'robot_id':'1','before':before,'decisions':candidate(before,'1'),'result':'PENDING',
                        'challenge_start_ns':challenge_start,'challenge_received_ns':received}
                report['actions'].append(record)
                health(); require(adapter.status()['stopped'] is True,'THYMIO_STOP_NOT_CONFIRMED')
                record['timing']=validate_dispatch(before['sensor_timestamp_ns'],clock(),challenge_start,received)
                budget.claim('1')
                execution=execute_keyestudio(transport,grant,before)
                record['execution']=execution
                require(transport.physical_attempts==1,'REMOTE_ATTEMPT_MISMATCH')
                record['remote_activation_reserve_ms']=activation_reserve(execution['response'])
                cutoff=execution['stop_ns']+SETTLE_NS
                while clock()<cutoff: health(); time.sleep(.01)
                a,b=pair(cutoff,health)
                record['after1'],record['after2']=a,b
                record['motion_metrics']=postcheck(before,a,b,'1')
                # VERIFY only after two real post-stop frames confirm displacement and stationarity.
                # Preserve the full Thymio telemetry confirmation
                # before CHALLENGE and before COMPLETE.
                # Avoid blocking telemetry inside the VERIFY window.

                health()

                verify_start_ns = clock()

                record['verify_timing'] = {
                    'frame_id': b['frame_id'],
                    'sensor_timestamp_ns': b['sensor_timestamp_ns'],
                    'verify_start_ns': verify_start_ns,
                    'frame_age_ms': (
                        verify_start_ns-b['sensor_timestamp_ns']
                    )/1e6,
                    'stop_to_verify_ms': (
                        verify_start_ns-execution['stop_ns']
                    )/1e6,
                }

                validate_dispatch(
                    b['sensor_timestamp_ns'],
                    verify_start_ns,
                )

                v=transport.send('VERIFY',command_id=execution['command_id'],visual_session=b['session'],
                                 frame_id=b['frame_id'],visual_stop_verified=True)
                require(v['completed_pulses']==1,'REMOTE_VERIFICATION_MISMATCH')
                record['verify_timing']['verify_ack_ns'] = clock()
                record['verify_timing']['verify_rtt_ms'] = (
                    record['verify_timing']['verify_ack_ns']
                    - verify_start_ns
                )/1e6

                record['verify_response']=v; budget.confirm('1'); record['result']='PASS'
                require(budget.completed=={'0':1,'1':1},'INCOMPLETE_TRIAL')
                both_stopped(); final=transport.send('COMPLETE')
                require(final['trial_completed'] is True and final['completed_pulses']==1
                        and final['physical_move_attempts']==1 and final['mission_goal_verified'] is False,'REMOTE_COMPLETE_FAILED')
                report['remote_final']=final
                cam.finish()
        report['cleanup_completed']=True; report['result']='PASS'
    except BaseException as exc:
        budget.abort(); report['error']=repr(exc)
        print('ABORT:',report['error'],flush=True)
        if args.execute: print('CUT BOTH MOTOR POWERS; VERIFY STOP; NO AUTOMATIC RETRY',flush=True)
    finally:
        for sig,handler in old_handlers.items(): signal.signal(sig,handler)
        out=folder/'summary.json'; ipc.publish(out,report)
        print(json.dumps({k:v for k,v in report.items() if k not in ('rows','startup','sources','actions','preflight_decisions','predicted_second_candidate')},indent=2))
        print('REPORT:',out,'\nSHA256:',digest(out),flush=True)
    return int(report['result'] != 'PASS')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    modes=p.add_mutually_exclusive_group()
    modes.add_argument('--self-test',action='store_true')
    modes.add_argument('--preflight',action='store_true')
    modes.add_argument('--execute',action='store_true')
    modes.add_argument('--producer',type=Path)
    p.add_argument('--frames',type=int,choices=(3,8))
    p.add_argument('--preflight-report',type=Path)
    p.add_argument('--preflight-sha256')
    a=p.parse_args()
    if a.producer is not None:
        require(a.producer.resolve().parent==EVIDENCE.resolve() and a.producer.name.startswith('exp63dc_')
                and a.frames in (3,8),'INVALID_CAMERA_DIRECTORY')
        producer(a.producer,a.frames); return 0
    self_test()
    if a.self_test: return 0
    return run(a)


if __name__=='__main__':
    raise SystemExit(main())

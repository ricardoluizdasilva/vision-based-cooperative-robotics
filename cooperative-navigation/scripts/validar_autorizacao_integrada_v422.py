"""EXP63D: live M4 + real TCP + simulated Keyestudio only (port 18770)."""
import argparse
import copy
import json
import math
import os
import socket
import subprocess
import sys
import time
import uuid
from datetime import datetime
from pathlib import Path

import validar_ipc_m4_v422 as ipc

ROOT = ipc.ROOT
TTL = 500_000_000
RESERVE = 30_000_000
# Additional experimental client-side allowance, not a certified network bound.
COMM_BUDGET = 20_000_000


def require(ok, reason):
    ipc.require(ok, reason)


def producer(folder):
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
        for i in range(1, 6):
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


def run():
    import simular_exp61g_v422 as g
    from src.navigation import conservative_supervisor_v422 as sup
    from src.navigation.physical_feedback_v421 import verify_stationary, verify_forward
    from src.execution.cooperative_mission_transport_v421 import CooperativeTransport

    require(socket.gethostname() == 'madrlspiaiwk' and sys.version_info[:2] == (3, 10), 'INVALID_HOST_OR_PYTHON')
    for name, sha in {**ipc.SOURCES, 'scripts/validar_ipc_m4_v422.py': '15377997af860bf714a847b6025a7f2098235275d0adee957bc82a116634d7f2', 'src/execution/cooperative_mission_transport_v421.py': 'afa645c5444ca311f248b2b2c7c09baa02ed46bfae1197457f53accf7c798845'}.items():
        require(ipc.digest(ROOT/name) == sha, 'SOURCE_CHANGED:'+name)
    baseline = ipc.verified(ipc.EVIDENCE/'exp63a_ipc_exp63db_20261212_012052_826297/exp63db_summary.json', '698336c6d7b8c48abdba01b341982cbebc6429e6ba9b3f677fcbbafa2d352cdd')
    require(baseline['result'] == 'PASS' and baseline['physical_commands_sent'] == 0, 'INVALID_BASELINE')
    require(ipc.LIMITS == {'0': 6., '1': 8.} and sup.ADDITIONAL_MARGIN_CM == 3 and sup.POSITION_UNCERTAINTY_CM == 5, 'INVALID_POLICY')
    m = ipc.verified(ipc.FOLDER/'measured_scene_simulation_20261211_232517_191052.json', '1a94bf48227d1b83bb3df2d1956701f3b69ced5d3746123a2961e712d57708a2')
    s = ipc.verified(ipc.FOLDER/'reviewed_scene_20261211_231013_800144.json', 'a2734db0684bb0523bb8ac7edb78007d526fe1f564b8b015b9332e0195dd8a90')
    targets = m['physical_target_centers']
    observed = copy.deepcopy(targets)
    for label, name in [('bottle', 'coca_cola'), ('cup', 'cup')]:
        observed[name]['measured_center_cm'] = s['target_summary'][label]['mean_contact_xy_cm']
    cfg = g.load(g.CONFIG)
    bodies = {r: g.Footprint(*(cfg['robots'][r][k] for k in ('front_cm', 'rear_cm', 'left_cm', 'right_cm'))) for r in ipc.RIDS}
    motion = g.ExperimentalMotionModel(str(ROOT/g.MOTION['1']))
    ipc.self_test()
    require(input('Motor power physically disabled; arena E unchanged; SIMULATED server only. Type READY: ') == 'READY', 'OPERATOR_CONFIRMATION')
    folder = ipc.EVIDENCE / ('exp63d_authorization_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    folder.mkdir(mode=0o700)
    report = {'experiment': 'EXP63D_LIVE_REMOTE_SIMULATED_AUTHORIZATION', 'result': 'FAIL', 'error': None, 'rows': [], 'physical_commands_sent': 0, 'navigation_authorized': False, 'simulated_action_attempts': 0, 'physical_stopping_bound_certified': False, 'script_sha256': ipc.digest(Path(__file__)), 'verify_is_simulated': True}
    child = None
    transport = CooperativeTransport(port=18770)
    gate = ipc.ShadowFeedback(ipc.evaluate_size, ipc.LIMITS)
    i = 0

    class SimulatedStream:
        # Validate every subsequent envelope before legacy transport parses it.
        def __init__(self, stream):
            self.stream = stream
        def readline(self, n):
            raw = self.stream.readline(n)
            data = json.loads(raw)
            require(data.get('simulated') is True and type(data.get('physical_commands_sent')) is int and data['physical_commands_sent'] == 0 and data.get('simulated_move_attempts') == data.get('physical_move_attempts'), 'NOT_SIMULATED_SERVER')
            return raw
        def close(self):
            self.stream.close()

    def read(cutoff):
        nonlocal i
        i += 1
        ipc.publish(folder/f'request_{i:03}.json', {'session': folder.name, 'frame_id': i, 'cutoff_ns': cutoff, 'diagnostic_only': True})
        packet = ipc.await_file(folder/f'frame_{i:03}.json', child, 1.2)
        now = ipc.clock()
        raw = packet['row']
        require(raw['session'] == folder.name and raw['frame_id'] == i and raw['sensor_timestamp_ns'] <= packet['published_ns'] <= now, 'INVALID_PACKET')
        row = gate.read(raw, now, cutoff_ns=cutoff)
        report['rows'].append(row)
        print('FRAME:', i, '| AGE MS:', round(row['sensor_age_ms'], 3), '| RAW SKIPPED:', packet['raw_frames_skipped'], flush=True)
        return row

    def static(row):
        for objects in (targets, observed):
            require(sup.evaluate_static(row['robots'], bodies, objects)['conservative_pass'] is True, 'STATIC_REJECTED')

    def heartbeat():
        payload = transport.send('HEARTBEAT')
        require(all(payload.get(k) is True for k in ('healthy', 'disarmed', 'software_stopped')), 'REMOTE_NOT_STOPPED')

    try:
        env = os.environ.copy()
        env['PYTHONPATH'] = str(ROOT)+':'+str(ROOT/'scripts')
        env.pop('PYTHONHOME', None)
        env.pop('LD_LIBRARY_PATH', None)
        child = subprocess.Popen(['/usr/bin/python3', str(Path(__file__).resolve()), '--producer', str(folder)], cwd=ROOT, env=env)
        start = ipc.await_file(folder/'startup.json', child, 30)
        require(start['session'] == folder.name and start['navigation_authorized'] is False, 'INVALID_STARTUP')
        print('CAMERA READY. Start SIMULATED server on Pi4 now, then type CONNECT here.', flush=True)
        require(input() == 'CONNECT', 'CONNECT_CANCELLED')
        transport.connect()
        with transport.lock:
            transport.stream = SimulatedStream(transport.stream)
        heartbeat()
        first = read(ipc.clock())
        initial = read(first['sensor_timestamp_ns']+100_000_000)
        verify_stationary(first, initial)
        static(initial)
        for rid, xy in {'0': (24,27), '1': (72,39)}.items():
            p = initial['robots'][rid]
            require(math.dist(xy, (p['x_cm'], p['y_cm'])) <= 2 and 85 <= p['robot_heading_deg'] <= 95, 'INITIAL_REGION_INVALID:'+rid)
        heartbeat()
        # Timestamp BEFORE sending: conservative lower bound on issue time.
        challenge_start = ipc.clock()
        grant = transport.send('CHALLENGE')
        received = ipc.clock()
        require(grant['ttl_ms'] == 500 and isinstance(grant['nonce'], str) and grant['nonce'], 'INVALID_GRANT')
        report.update(challenge_start_ns=challenge_start, challenge_received_ns=received, challenge_rtt_ms=(received-challenge_start)/1e6)
        before = read(received)
        verify_stationary(initial, before)
        static(before)
        predicted = g.predict(motion, before['robots']['1'])
        decision = {'robot_id':'1','action':'FORWARD','candidate_accepted':True,'predicted_pose':predicted,'physical_motion_authorized':False}
        evaluations = [sup.evaluate_candidate('1',before['robots'],copy.deepcopy(decision),bodies,objects) for objects in (targets,observed)]
        require(all(x['candidate_accepted'] is True and x['conservative_pass'] is True and x['physical_motion_authorized'] is False for x in evaluations), 'CANDIDATE_REJECTED')
        transport.check_health()
        dispatch = ipc.clock()
        remaining = challenge_start + TTL - dispatch
        report.update(decisions=evaluations, dispatch_age_ms=(dispatch-before['sensor_timestamp_ns'])/1e6, conservative_remaining_ms=remaining/1e6, challenge_to_capture_ms=(before['sensor_timestamp_ns']-received)/1e6)
        print('AUTHORIZATION RESERVE MS:', round(remaining/1e6,3), flush=True)
        require(0 <= dispatch-before['sensor_timestamp_ns'] <= TTL and remaining >= RESERVE+COMM_BUDGET, 'INSUFFICIENT_AUTHORIZATION_RESERVE')
        command_id = uuid.uuid4().hex
        report['simulated_action_attempts'] = 1
        result = transport.send('ACTION', nonce=grant['nonce'], command_id=command_id, action='FORWARD', visual_session=before['session'], frame_id=before['frame_id'], perception_valid=True)
        stopped = ipc.clock()
        report['action_response'] = result
        require(result['simulated'] is True and result['command_id'] == command_id and result['simulated_move_attempts'] == 1 and result['software_stopped'] is True and result['disarmed'] is True, 'SIMULATED_ACTION_UNCONFIRMED')
        a = result['activation']
        require(a['activation_valid'] is True and a['authorization_expired'] is False and a['pwm_first_on_ns'] <= a['pwm_all_on_ns'] < a['authorization_deadline_ns'] and a['stop_completed_ns'] >= a['pwm_all_on_ns'], 'INVALID_ACTIVATION_TRACE')
        report['remote_activation_reserve_ms'] = (a['authorization_deadline_ns']-a['pwm_all_on_ns'])/1e6
        # Wait for settling with independent heartbeat active; no pending camera request.
        cutoff = stopped + 500_000_000
        while ipc.clock() < cutoff:
            transport.check_health()
            time.sleep(.01)
        after1 = read(cutoff)
        after2 = read(after1['sensor_timestamp_ns']+100_000_000)
        verify_stationary(before, after1)
        verify_stationary(after1, after2)
        static(after2)
        synthetic = copy.deepcopy(before)
        synthetic['robots']['1'].update(predicted)
        report['synthetic_motion_metrics'] = verify_forward(before, synthetic, '1')
        report['actual_robots_stationary'] = True
        heartbeat()
        # SIMULATED protocol test only; never evidence of real movement or physical stop.
        result = transport.send('VERIFY', command_id=command_id, visual_session=after2['session'], frame_id=after2['frame_id'], visual_stop_verified=True)
        require(result['completed_pulses'] == 1, 'VERIFY_FAILED')
        report['verify_response'] = result
        final = transport.send('COMPLETE')
        require(final['simulated'] is True and final['trial_completed'] is True and final['completed_pulses'] == 1 and final['simulated_move_attempts'] == 1, 'COMPLETE_FAILED')
        report['complete_response'] = final
        require(child.wait(timeout=5) == 0, 'PRODUCER_FAILED')
        report['result'] = 'PASS'
    except (Exception, KeyboardInterrupt) as exc:
        report['error'] = repr(exc)
        print('ABORT:', report['error'], flush=True)
    finally:
        try:
            transport.close()
        except Exception as exc:
            report['cleanup_error'] = repr(exc)
            report['result'] = 'FAIL'
        if child is not None and child.poll() is None:
            child.terminate()
            try:
                child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                child.kill(); child.wait()
        out = folder/'summary.json'
        ipc.publish(out, report)
        print(json.dumps({k:v for k,v in report.items() if k not in ('rows','decisions')}, indent=2))
        print('REPORT:', out, '\nSHA256:', ipc.digest(out))
    return int(report['result'] != 'PASS')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--producer', type=Path)
    args = parser.parse_args()
    if args.producer:
        require(args.producer.resolve().parent == ipc.EVIDENCE.resolve() and args.producer.name.startswith('exp63d_authorization_'), 'INVALID_DIRECTORY')
        producer(args.producer)
    else:
        raise SystemExit(run())

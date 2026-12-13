"""V422 manually positioned corridor checkpoints, motors disabled. No actuation."""
import json
import math
import time
from pathlib import Path
from datetime import datetime

from validar_politica_marcadores_v422 import evaluate_size, verified, POLICY, POLICY_SHA, digest
from validar_feedback_m4_session_v422 import ShadowFeedback, tests, require

ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / 'evidencias/seguranca/v422/feedback_m4_session_20261211_235716_080265.json'
RIDS = ('0', '1')
CHECKPOINTS = [
    ('A_INITIAL', {'0': (24, 27), '1': (72, 39)}),
    ('B_THYMIO_MID', {'0': (25, 40), '1': (72, 39)}),
    ('C_THYMIO_END', {'0': (26, 50), '1': (72, 39)}),
    ('D_KEYESTUDIO_END', {'0': (26, 50), '1': (72, 43)}),
    ('E_RETURN', {'0': (24, 27), '1': (72, 39)}),
]


def measured_coordinates(text, nominal):
    values = [float(x.replace(',', '.')) for x in text.split()]
    require(len(values) == 4 and all(math.isfinite(x) for x in values), 'INVALID_MEASUREMENTS')
    result = {rid: values[2*i:2*i+2] for i, rid in enumerate(RIDS)}
    require(all(math.dist(result[rid], nominal[rid]) <= 2 for rid in RIDS), 'MEASURED_POINT_OUTSIDE_CHECKPOINT')
    return result


def main():
    import numpy as np
    from picamera2 import Picamera2
    from observar_m4_v422 import detector, record_markers, estimate_frame, boottime_ns, SIZE, CROP
    from recuperar_calibracao_v422 import fixed, recover
    from src.navigation.localization_v422 import FrozenLocalization, matrix, drift
    from src.navigation.geometry_safety_v42105 import Footprint
    from src.navigation import conservative_supervisor_v422 as sup
    from src.navigation.physical_feedback_v421 import verify_stationary
    require(digest(ROOT/'scripts/validar_feedback_m4_session_v422.py') == 'ae1c5abc870a622c1a5c1e8062eac12e46ced32fc22ef90bd56e1f2b51c6b346', 'FEEDBACK_SCRIPT_CHANGED')
    require(digest(ROOT/'src/navigation/conservative_supervisor_v422.py') == '91974e04ceefa58ea86c4c64d3b2786a2d4aadc3cc720904786830f489a0b7e6', 'SUPERVISOR_CHANGED')
    baseline = verified(BASE, 'de0768529ff0120857764a8b3ff4f238f9ff6e825f3e4d528cf622dc82012d94')
    require(baseline['summary']['initial_setup_pass'] is True and baseline['navigation_authorized'] is False, 'INVALID_BASELINE')
    for path, sha in baseline['sources'].items():
        require(digest(ROOT/path) == sha, 'SOURCE_CHANGED:'+path)
    policy = verified(POLICY, POLICY_SHA)
    limits = {rid: policy['robots'][rid]['maximum_size_error_percent'] for rid in RIDS}
    require(limits == {'0':5.0,'1':8.0} and sup.ADDITIONAL_MARGIN_CM == 3 and sup.POSITION_UNCERTAINTY_CM == 5, 'LIMIT_CHANGED')
    tests(evaluate_size, limits)
    loc = FrozenLocalization.load(ROOT)
    geo = json.loads((ROOT/'config/geometry_v422_100x130.json').read_text())
    world = np.array([geo['aruco']['fixed_markers'][str(i)][:2] for i in (10,11,12,13)], dtype=np.float32)
    cfg = json.loads((ROOT/'config/robots/physical_geometry_v42105.json').read_text())
    bodies = {rid:Footprint(*(cfg['robots'][rid][k] for k in ('front_cm','rear_cm','left_cm','right_cm'))) for rid in RIDS}
    from copy import deepcopy
    mpath = next(ROOT/p for p in baseline['sources'] if p.endswith('measured_scene_simulation_20261211_232517_191052.json'))
    spath = next(ROOT/p for p in baseline['sources'] if p.endswith('reviewed_scene_20261211_231013_800144.json'))
    targets = json.loads(mpath.read_text())['physical_target_centers']
    scene = json.loads(spath.read_text())
    observed = deepcopy(targets)
    for label, name in [('bottle','coca_cola'),('cup','cup')]:
        observed[name]['measured_center_cm'] = scene['target_summary'][label]['mean_contact_xy_cm']
    camera = np.array(baseline['camera_xyz_cm'], dtype=float)
    require(camera.tolist() == [50,-45,105], 'CAMERA_MISMATCH')
    old_ref = np.array(baseline['candidate_reference_px'], dtype=float)
    require(input('Motor power disabled; fixed markers, camera, objects checked; no changes during this test. Type READY: ') == 'READY', 'OPERATOR_CONFIRMATION_REQUIRED')
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    out = ROOT/'evidencias/seguranca/v422'/f'corridor_m4_{stamp}.json'
    cam = None; started = False; last_ts = -1; frame = 0
    fit = []; fit_quality = []; stations = []; error = None; H = None; ref = None
    gate = ShadowFeedback(evaluate_size, limits)
    det = detector()
    def capture():
        nonlocal last_ts
        req = cam.capture_request()
        try:
            md = req.get_metadata(); image = req.make_array('main').copy()
        finally:
            req.release()
        r = record_markers(image, md, det)
        ts = int(md['SensorTimestamp'])
        require(r['scaler_crop'] == CROP and ts > last_ts, 'INVALID_CAPTURE')
        age = (boottime_ns()-ts)/1e6
        require(0 <= age <= 500, 'INVALID_CAPTURE_AGE')
        last_ts = ts
        r.update(sensor_timestamp_ns=ts, capture_age_ms=age)
        return r
    try:
        cam=Picamera2();cam.configure(cam.create_video_configuration(main={'size':SIZE,'format':'RGB888'},controls={'FrameRate':10.0},queue=False));cam.start();started=True;time.sleep(5)
        for _ in range(5):
            fit.append(capture());time.sleep(.12)
        H,ref,fit_quality=recover(fit,world)
        require(all(q['pass'] for q in fit_quality),'RECOVERY_FIT_UNSTABLE')
        print('STARTUP RECOVERY: PASS; REFERENCE FROZEN',flush=True)
        for name, nominal in CHECKPOINTS:
            print('\nCHECKPOINT:', name, '| THYMIO:',nominal['0'],'| KEYESTUDIO:',nominal['1'],'| HEADING: 90 deg',flush=True)
            print('Move robots BY HAND only, keep motors disabled, measure actual marker-center X Y in cm. Do not move objects or fixed markers.')
            measured=measured_coordinates(input('Enter Thymio X Y Keyestudio X Y (four space-separated numbers): '),nominal)
            cutoff=boottime_ns(); time.sleep(.5)
            station={'name':name,'nominal_xy_cm':nominal,'operator_measured_xy_cm':measured,'rows':[]}
            stations.append(station);prev=None
            for _ in range(5):
                record=capture();frame+=1
                row=estimate_frame(record,loc,H,ref,camera)
                row.update(session=stamp,frame_id=frame,sensor_timestamp_ns=record['sensor_timestamp_ns'],localization_valid=False,navigation_authorized=False,physical_commands_sent=0)
                # Preserve raw record even if the feedback gate rejects it.
                entry={'record':record,'raw_estimate':row};station['rows'].append(entry)
                row=gate.read(row,boottime_ns(),cutoff_ns=cutoff)
                if prev is not None:
                    require(row['sensor_timestamp_ns']-prev['sensor_timestamp_ns']>=100_000_000,'PAIR_INTERVAL_TOO_SHORT')
                    verify_stationary(prev,row)
                entry['stationary_pair_pass']=prev is not None
                prev=row
                entry['feedback']=row
                errors={rid:math.dist(measured[rid],(row['robots'][rid]['x_cm'],row['robots'][rid]['y_cm'])) for rid in RIDS}
                entry['position_errors_cm']=errors
                entry['measured_scene']=sup.evaluate_static(row['robots'],bodies,targets)
                entry['observed_scene']=sup.evaluate_static(row['robots'],bodies,observed)
                entry['position_pass']=all(e<=2 for e in errors.values())
                entry['heading_screen_pass']=all(85<=p['robot_heading_deg']<=95 for p in row['robots'].values())
                print('FRAME:',frame,'| ERRORS CM:',{k:round(v,3) for k,v in errors.items()},'| MARGINS:',round(entry['measured_scene']['minimum_margin_cm'],3),round(entry['observed_scene']['minimum_margin_cm'],3),'| SIZE:',{rid:round(row['robots'][rid]['marker_size_max_error_percent'],3) for rid in RIDS},flush=True)
                time.sleep(.12)
            station['pass']=all(e['position_pass'] and e['heading_screen_pass'] and e['measured_scene']['conservative_pass'] and e['observed_scene']['conservative_pass'] for e in station['rows'])
            print('CHECKPOINT PASS:',station['pass'],flush=True)
    except (Exception, KeyboardInterrupt) as exc:
        error=repr(exc);print('ABORT:',error)
    finally:
        if cam is not None:
            try:
                if started:cam.stop()
            finally:cam.close()
    report={'experiment':'V422_MANUAL_CORRIDOR_CHECKPOINTS','baseline_sha256':digest(BASE),'policy_sha256':POLICY_SHA,'script_sha256':digest(Path(__file__)),'fit_records':fit,'fit_quality':fit_quality,'candidate_homography':H.tolist() if H is not None else None,'candidate_reference_px':ref.tolist() if ref is not None else None,'stations':stations,'error':error,'checkpoints_pass':sum(s.get('pass',False) for s in stations),'expected_checkpoints':len(CHECKPOINTS),'all_sampled_points_pass':error is None and len(stations)==len(CHECKPOINTS) and all(s.get('pass',False) for s in stations),'continuous_corridor_validated':False,'independent_heading_validated':False,'ground_metric_validation_pending':True,'target_scene_assumed_unchanged':True,'physical_stopping_bound_certified':False,'operational_state_published':False,'physical_commands_sent':0,'navigation_authorized':False}
    with out.open('x') as f:json.dump(report,f,indent=2,allow_nan=False);f.write('\n')
    print('CHECKPOINTS PASS:',report['checkpoints_pass'],'/',len(CHECKPOINTS))
    print('REPORT:',out,'\nSHA256:',digest(out))
    print('CONTINUOUS CORRIDOR VALIDATED: False\nPHYSICAL COMMANDS SENT: 0\nNAVIGATION AUTHORIZED: False')
    return 0 if report['all_sampled_points_pass'] else 1

if __name__ == '__main__':
    raise SystemExit(main())

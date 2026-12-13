"""M4 session-start recovery and stationary feedback diagnostic. No actuators."""
import argparse
import copy
import json
import math
import time
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RIDS = ('0', '1')
FOLDER = ROOT / 'evidencias/calibracao/v422/elevated_planes_revalidation/A01_20261211_224528_168845'


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def number(v):
    return type(v) in (float, int) and math.isfinite(v)


class ShadowFeedback:
    """Strictly diagnostic. Never changes the legacy executor's authorization flags."""
    def __init__(self, size_check, limits):
        self.size_check, self.limits = size_check, limits
        self.session = None
        self.last_frame = 0
        self.last_timestamp = -1
        self.fault = None

    def read(self, row, now_ns, cutoff_ns=None):
        if self.fault is not None:
            raise RuntimeError('LATCHED:' + self.fault)
        try:
            require(row['localization_valid'] is False and row['navigation_authorized'] is False and row['physical_commands_sent'] == 0, 'NON_SHADOW_INPUT')
            session, frame, ts = row['session'], row['frame_id'], row['sensor_timestamp_ns']
            require(type(session) is str and bool(session), 'INVALID_SESSION')
            require(self.session in (None, session), 'SESSION_CHANGED')
            require(type(frame) is int and frame > self.last_frame, 'FRAME_REGRESSION')
            require(type(ts) is int and ts > self.last_timestamp and ts > 0, 'TIMESTAMP_REGRESSION')
            require(type(now_ns) is int and 0 <= now_ns-ts <= 500_000_000, 'STALE_OR_FUTURE_FRAME')
            require(cutoff_ns is None or ts > cutoff_ns, 'FRAME_BEFORE_CUTOFF')
            q = row['geometry_quality']['SESSION_RECOVERED']
            require(q['pass'] is True and row['experimental_geometry_pass'] is True, 'SESSION_GEOMETRY_INVALID')
            require(all(number(q[k]) and 0 <= q[k] <= v for k,v in [('rms_px',3),('maximum_px',6)]), 'GEOMETRY_LIMIT')
            require(set(row['robots']) == set(RIDS), 'INVALID_ROBOT_SET')
            decisions = {}
            for rid, robot in row['robots'].items():
                x,y,h = (robot[k] for k in ('x_cm','y_cm','robot_heading_deg'))
                require(all(number(v) for v in (x,y,h)), 'NONFINITE_POSE')
                require(robot['inside_arena'] is True and 0 <= x <= 100 and 0 <= y <= 130 and 0 <= h < 360, 'INVALID_POSE')
                require(robot['model'] == 'M4_DIRECT_RAW_HEIGHT' and robot['position_reference'] == 'marker_center', 'INVALID_REFERENCE')
                decisions[rid] = self.size_check(rid, robot['marker_size_max_error_percent'], self.limits)
                require(decisions[rid]['candidate_pass'], 'MARKER_SIZE_LIMIT:'+rid)
            self.session, self.last_frame, self.last_timestamp = session, frame, ts
            return {**row, 'dimensional_policy': decisions, 'feedback_checks_pass': True, 'sensor_age_ms': (now_ns-ts)/1e6}
        except (RuntimeError, ValueError, TypeError, KeyError) as e:
            self.fault = str(e)
            raise RuntimeError(self.fault) from e


def tests(size_check, limits):
    def sample():
        return {'session':'TEST','frame_id':1,'sensor_timestamp_ns':1_000_000_000,'localization_valid':False,'navigation_authorized':False,'physical_commands_sent':0,'experimental_geometry_pass':True,'geometry_quality':{'SESSION_RECOVERED':{'pass':True,'rms_px':1.0,'maximum_px':2.0}},'robots':{rid:{'x_cm':24 if rid=='0' else 72,'y_cm':30,'robot_heading_deg':90,'inside_arena':True,'model':'M4_DIRECT_RAW_HEIGHT','position_reference':'marker_center','marker_size_max_error_percent':5 if rid=='0' else 8} for rid in RIDS}}
    base=sample(); now=1_200_000_000
    gate=ShadowFeedback(size_check,limits)
    assert gate.read(base,now)['dimensional_policy']['1']['warning']
    mutations=[('stale',lambda x: None,1_500_000_001,None),('future',lambda x:None,999_999_999,None),('cutoff',lambda x:None,now,1_000_000_000),('geometry',lambda x:x['geometry_quality']['SESSION_RECOVERED'].update(maximum_px=6.01),now,None),('keyestudio',lambda x:x['robots']['1'].update(marker_size_max_error_percent=8.001),now,None),('thymio',lambda x:x['robots']['0'].update(marker_size_max_error_percent=5.001),now,None),('nan',lambda x:x['robots']['1'].update(x_cm=float('nan')),now,None),('negative_size',lambda x:x['robots']['1'].update(marker_size_max_error_percent=-1),now,None),('missing_robot',lambda x:x['robots'].pop('0'),now,None),('auth',lambda x:x.update(navigation_authorized=True),now,None),('outside',lambda x:x['robots']['1'].update(x_cm=101),now,None)]
    for name,change,clock,cut in mutations:
        row=sample();change(row);g=ShadowFeedback(size_check,limits)
        try:g.read(row,clock,cut)
        except RuntimeError:pass
        else:raise AssertionError(name)
        try:g.read(base,now)
        except RuntimeError:pass
        else:raise AssertionError('FAULT_NOT_LATCHED:'+name)
    for key,value in [('session','OTHER'),('frame_id',1),('sensor_timestamp_ns',1_000_000_000)]:
        g=ShadowFeedback(size_check,limits);g.read(base,now)
        row=sample();row.update(frame_id=2,sensor_timestamp_ns=1_100_000_000);row[key]=value
        try:g.read(row,now)
        except RuntimeError:pass
        else:raise AssertionError(key)
    print('SHADOW FEEDBACK CONTRACT TESTS: 15/15 PASS')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--live',action='store_true')
    p.add_argument('--self-test',action='store_true')
    a=p.parse_args()
    from validar_politica_marcadores_v422 import evaluate_size, verified, POLICY, POLICY_SHA, digest
    limits={'0':5.0,'1':8.0}
    tests(evaluate_size,limits)
    if a.self_test:return 0
    import numpy as np
    from observar_m4_v422 import estimate_frame, detector, record_markers, boottime_ns, SIZE, CROP
    from recuperar_calibracao_v422 import fixed, load_capture, recover
    from src.navigation.localization_v422 import FrozenLocalization, matrix, drift
    from src.navigation.geometry_safety_v42105 import Footprint
    from src.navigation import conservative_supervisor_v422 as sup
    from src.navigation.physical_feedback_v421 import verify_stationary
    policy=verified(POLICY,POLICY_SHA)
    require({rid:policy['robots'][rid]['maximum_size_error_percent'] for rid in RIDS}==limits,'POLICY_MISMATCH')
    require(policy['navigation_authorized'] is False,'POLICY_AUTHORIZED')
    require(sup.ADDITIONAL_MARGIN_CM==3 and sup.POSITION_UNCERTAINTY_CM==5,'SAFETY_CONFIG_MISMATCH')
    tpath=FOLDER/'target_session_recovery_20261211_224804_681723.json'
    t=verified(tpath,'e30c9a296241ad2c654fd525b714cc7222b2d26dd5fe23767fbb21b146b48459')
    mpath=FOLDER/'measured_scene_simulation_20261211_232517_191052.json'
    m=verified(mpath,'1a94bf48227d1b83bb3df2d1956701f3b69ced5d3746123a2961e712d57708a2')
    spath=FOLDER/'reviewed_scene_20261211_231013_800144.json'
    s=verified(spath,'a2734db0684bb0523bb8ac7edb78007d526fe1f564b8b015b9332e0195dd8a90')
    require(m['geometry_sha256']==digest(tpath) and m['scene_sha256']==digest(spath),'SOURCE_BINDING_MISMATCH')
    require(m['navigation_authorized'] is False and s['navigation_authorized'] is False,'UNEXPECTED_AUTHORIZATION')
    apath=FOLDER/'acquisition.json';require(digest(apath)==t['acquisition_sha256'],'ACQUISITION_HASH_MISMATCH')
    records=load_capture(apath)
    geo_path=ROOT/'config/geometry_v422_100x130.json'
    geo=verified(geo_path,'a9734fab4c98574344cc7c2e18d51826192f26d13bcef81048963598dd5215c5')
    loc=FrozenLocalization.load(ROOT)
    world=np.array([geo['aruco']['fixed_markers'][str(i)][:2] for i in (10,11,12,13)],dtype=np.float32)
    H,ref,quality=recover(records[:5],world)
    require(np.allclose(H,matrix(t['homography']),rtol=0,atol=1e-10) and np.allclose(ref,t['fixed_reference_px'],rtol=0,atol=1e-9) and all(q['pass'] for q in quality),'RECOVERY_MISMATCH')
    camera=np.asarray(t['camera_xyz_cm'],dtype=float);require(camera.tolist()==[50,-45,105],'CAMERA_MISMATCH')
    gpath=ROOT/'config/robots/physical_geometry_v42105.json';cfg=json.loads(gpath.read_text())
    require(cfg['arena']=={'width_cm':100.0,'length_cm':130.0} and cfg['position_reference']=='aruco_marker_center','GEOMETRY_MISMATCH')
    bodies={rid:Footprint(*(cfg['robots'][rid][k] for k in ('front_cm','rear_cm','left_cm','right_cm'))) for rid in RIDS}
    targets=m['physical_target_centers'];require(targets['coca_cola']['measured_center_cm']==[29,84.5] and targets['cup']['measured_center_cm']==[74.5,83.5],'TARGETS_MISMATCH')
    observed=copy.deepcopy(targets)
    for label,name in [('bottle','coca_cola'),('cup','cup')]:observed[name]['measured_center_cm']=s['target_summary'][label]['mean_contact_xy_cm']
    stamp=datetime.now().strftime('%Y%m%d_%H%M%S_%f');mode='LIVE_STATIONARY' if a.live else 'OFFLINE_REPLAY'
    gate=ShadowFeedback(evaluate_size,limits);rows=[];previous=None;error=None
    old_ref = ref.copy()
    fit_records = []
    fit_quality = []
    validation_records = []
    recovered = False
    nominal = {'0': (24, 26), '1': (72, 38)}
    def process(record,i,clock):
        nonlocal previous
        row=estimate_frame(record,loc,H,ref,camera)
        row.update(session=stamp,frame_id=i,sensor_timestamp_ns=record['sensor_timestamp_ns'],localization_valid=False,navigation_authorized=False,physical_commands_sent=0)
        row=gate.read(row,clock())
        row['static_measured']=sup.evaluate_static(row['robots'],bodies,targets)
        row['static_observed']=sup.evaluate_static(row['robots'],bodies,observed)
        row['stationary_pair_pass']=None
        row['initial_region_pass'] = all(
            abs(pose['x_cm'] - nominal[rid][0]) <= 2.0
            and abs(pose['y_cm'] - nominal[rid][1]) <= 2.0
            and 85 <= pose['robot_heading_deg'] <= 95
            for rid, pose in row['robots'].items()
        )
        if previous is not None:
            require(row['sensor_timestamp_ns']-previous['sensor_timestamp_ns']>=100_000_000,'PAIR_INTERVAL_TOO_SHORT')
            verify_stationary(previous,row);row['stationary_pair_pass']=True
        previous=row
        rows.append(row)
        print('FRAME:',i,'| AGE MS:',round(row['sensor_age_ms'],1),'| K SIZE:',round(row['robots']['1']['marker_size_max_error_percent'],3),'| MARGINS:',round(row['static_measured']['minimum_margin_cm'],3),round(row['static_observed']['minimum_margin_cm'],3),flush=True)
    print('MODE:',mode,'| ORIGINAL MARGIN: 3 CM | NO ACTUATION')
    try:
        if not a.live:
            for i,r in enumerate(records[5:],1):
                # Explicit replay clock, not a live freshness measurement.
                process(r,i,lambda r=r:r['sensor_timestamp_ns']+200_000_000)
            for rid in RIDS:
                maximum=max(r['robots'][rid]['marker_size_max_error_percent'] for r in rows)
                require(math.isclose(maximum,t['robots'][rid]['marker_size_max_error_percent'],abs_tol=1e-8,rel_tol=0),'REPLAY_ERROR_MISMATCH')
        else:
            require(input('Motors physically disabled; all fixed markers, camera position/height and objects checked; robots stationary at initial positions. Type READY: ')=='READY','OPERATOR_CONFIRMATION_REQUIRED')
            from picamera2 import Picamera2
            cam=Picamera2();started=False
            try:
                cam.configure(cam.create_video_configuration(main={'size':SIZE,'format':'RGB888'},controls={'FrameRate':10.0},queue=False));cam.start();started=True;time.sleep(5)
                det=detector()
                last_capture_ts = -1
                def capture_record():
                    nonlocal last_capture_ts
                    req = cam.capture_request()
                    try:
                        md = req.get_metadata()
                        image = req.make_array('main').copy()
                    finally:
                        req.release()
                    r = record_markers(image, md, det)
                    ts = int(md['SensorTimestamp'])
                    require(r['scaler_crop'] == CROP, 'INVALID_CROP')
                    require(ts > last_capture_ts, 'CAPTURE_TIMESTAMP_REGRESSION')
                    age = (boottime_ns() - ts) / 1e6
                    require(0 <= age <= 500, 'STALE_OR_FUTURE_CAPTURE')
                    last_capture_ts = ts
                    r.update(sensor_timestamp_ns=ts, capture_age_ms=age,
                             old_reference_quality=drift(fixed(r), old_ref))
                    return r
                for i in range(5):
                    fit_records.append(capture_record())
                    time.sleep(.12)
                H, ref, fit_quality = recover(fit_records, world)
                require(all(q['pass'] for q in fit_quality), 'RECOVERY_FIT_UNSTABLE')
                recovered = True
                print('STARTUP RECOVERY: PASS | OLD REFERENCE MAX PX:',
                      max(r['old_reference_quality']['maximum_px'] for r in fit_records), flush=True)
                # Freeze this candidate for the entire holdout. Never refit on validation frames.
                for i in range(1, 21):
                    r = capture_record()
                    validation_records.append(r)
                    process(r, i, boottime_ns)
                    time.sleep(.12)
            finally:
                try:
                    if started:cam.stop()
                finally:cam.close()
    except (Exception,KeyboardInterrupt) as e:error=repr(e)
    expected=20 if a.live else 5
    summary={'feedback_pass_frames':len(rows),'expected_frames':expected,'stationary_pairs_pass':sum(r['stationary_pair_pass'] is True for r in rows),'measured_static_pass_frames':sum(r['static_measured']['conservative_pass'] for r in rows),'observed_static_pass_frames':sum(r['static_observed']['conservative_pass'] for r in rows),'max_age_ms':max((r['sensor_age_ms'] for r in rows),default=None),'error':error}
    summary['robots']={rid:{'mean_xy_cm':[sum(r['robots'][rid][k] for r in rows)/len(rows) for k in ('x_cm','y_cm')],'marker_size_max_error_percent':max(r['robots'][rid]['marker_size_max_error_percent'] for r in rows),'warning_frames':sum(r['dimensional_policy'][rid]['warning'] for r in rows)} for rid in RIDS} if rows else {}
    summary['minimum_static_measured_cm']=min((r['static_measured']['minimum_margin_cm'] for r in rows),default=None)
    summary['minimum_static_observed_cm']=min((r['static_observed']['minimum_margin_cm'] for r in rows),default=None)
    summary['initial_region_pass_frames'] = sum(r['initial_region_pass'] for r in rows)
    summary['startup_recovery_pass'] = recovered if a.live else None
    summary['old_reference_max_px'] = max((r['old_reference_quality']['maximum_px'] for r in fit_records), default=None)
    summary['candidate_reference_max_px'] = max((r['geometry_quality']['SESSION_RECOVERED']['maximum_px'] for r in rows), default=None)
    summary['initial_setup_pass'] = bool(a.live and recovered and error is None and len(rows) == expected and summary['initial_region_pass_frames'] == expected and summary['measured_static_pass_frames'] == expected and summary['observed_static_pass_frames'] == expected)
    report={'experiment':'V422_M4_SESSION_START_FEEDBACK','mode':mode,'sources':{str(x.relative_to(ROOT)):digest(x) for x in (tpath,mpath,spath,apath,geo_path,gpath,POLICY)},'summary':summary,'rows':rows,'feedback_checks_pass':error is None and len(rows)==expected,'live_freshness_measured':a.live,'target_scene_assumed_unchanged':True,'target_footprints_revalidated':False,'continuous_corridor_validated':False,'physical_stopping_bound_certified':False,'operational_state_published':False,'localization_valid':False,'navigation_authorized':False,'physical_commands_sent':0}
    report.update(startup_fit_records=fit_records, startup_fit_quality=fit_quality,
                  validation_records=validation_records,
                  candidate_homography=H.tolist(), candidate_reference_px=ref.tolist(),
                  camera_xyz_cm=camera.tolist(), candidate_activated=False,
                  independent_ground_validation_pending=True,
                  physical_initial_position_validation_pending=True,
                  observed_target_source='HISTORICAL_YOLO_CONTACT_ESTIMATES_NOT_LIVE',
                  startup_recovery_used_robot_positions=False,
                  script_sha256=digest(Path(__file__)))
    out=ROOT/'evidencias/seguranca/v422'/f'feedback_m4_session_{stamp}.json'
    with out.open('x') as f:json.dump(report,f,indent=2,allow_nan=False);f.write('\n')
    print('SUMMARY:',json.dumps(summary,indent=2));print('REPORT:',out);print('SHA256:',digest(out));print('OPERATIONAL STATE PUBLISHED: False\nPHYSICAL COMMANDS SENT: 0\nNAVIGATION AUTHORIZED: False')
    return 0 if (summary['initial_setup_pass'] if a.live else report['feedback_checks_pass']) else 1

if __name__=='__main__':raise SystemExit(main())

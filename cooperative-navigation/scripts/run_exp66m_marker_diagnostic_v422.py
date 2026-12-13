#!/usr/bin/env python3
"""Stationary camera-only measurement after EXP66L-R1 rejected feedback.
No motors, sockets, policy changes or operational feedback publications.
Run using system Python on Pi5, with both motor supplies off.
"""
import argparse
import hashlib
import json
import math
import statistics
import time
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
EVIDENCE = ROOT / 'evidencias/seguranca/v422'
LIMITS = {'0': 6.0, '1': 8.0}
FAILED = EVIDENCE / 'exp64_exp66l_execute_20261213_110436_840180/summary.json'
FAILED_SHA = '9fb872d9be13c00a964f7cab70afe9c0af11f17717c8cea04637a6bae08861ab'


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def pose_stats(rows, rid):
    poses = [r['robots'][rid] for r in rows]
    errors = [p['marker_size_max_error_percent'] for p in poses]
    xy = [(p['x_cm'], p['y_cm']) for p in poses]
    return dict(frames=len(poses), error_min_percent=min(errors),
                error_median_percent=statistics.median(errors), error_max_percent=max(errors),
                accepted_size_frames=sum(0 <= e <= LIMITS[rid] for e in errors),
                limit_percent=LIMITS[rid],
                mean_xy_cm=[statistics.mean(v) for v in zip(*xy)],
                maximum_pairwise_displacement_cm=max(math.dist(a,b) for a in xy for b in xy),
                side_medians_cm=[statistics.median(v) for v in zip(*(p['marker_sides_cm'] for p in poses))])


def self_test():
    def row(error,x):
        return {'robots':{'1':{'marker_size_max_error_percent':error,'x_cm':x,'y_cm':66,
                               'marker_sides_cm':[10.5,10.5,11.3,10.5]}}}
    q=pose_stats([row(7.9,72),row(8.1,72.1)],'1')
    assert q['accepted_size_frames']==1 and q['error_max_percent']==8.1
    assert abs(q['maximum_pairwise_displacement_cm']-.1)<1e-8
    print('DIAGNOSTIC STATISTICS: PASS; NO HARDWARE')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--check',action='store_true')
    p.add_argument('--frames',type=int,default=12)
    args=p.parse_args()
    if args.check:
        self_test(); return 0
    require(5<=args.frames<=30,'INVALID_FRAME_COUNT')
    raw=FAILED.read_bytes()
    require(hashlib.sha256(raw).hexdigest()==FAILED_SHA,'FAILED_REPORT_HASH_MISMATCH')
    failed=json.loads(raw)
    require(failed['physical_move_attempts']=={'0':0,'1':1} and failed['completed_pulses']=={'0':0,'1':0},'UNEXPECTED_FAILED_REPORT')
    before=failed['actions'][-1]['before']
    require(input('Both motor supplies OFF; both robots stationary; no physical server. Type READY: ')=='READY','OPERATOR_CONFIRMATION_DENIED')
    import numpy as np
    from picamera2 import Picamera2
    from observar_m4_v422 import detector, record_markers, estimate_frame, SIZE, CROP
    from recuperar_calibracao_v422 import recover
    from src.navigation.localization_v422 import FrozenLocalization
    import validar_ipc_m4_v422 as ipc
    require(ipc.LIMITS==LIMITS,'POLICY_CHANGED')
    loc=FrozenLocalization.load(ROOT)
    geo=json.loads((ROOT/'config/geometry_v422_100x130.json').read_text())
    world=np.array([geo['aruco']['fixed_markers'][str(i)][:2] for i in (10,11,12,13)],dtype=np.float32)
    camera=np.array([50,-45,105],dtype=float)
    det=detector(); cam=Picamera2(); started=False; last=-1
    folder=EVIDENCE/('exp66m_stationary_marker_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    folder.mkdir(mode=0o700)
    rows=[]; entries=[]; report=dict(experiment='EXP66M_DIAGNOSTIC_ONLY',source_sha256=FAILED_SHA,
        navigation_authorized=False,physical_commands_sent=0,previous_action_verified=False,
        result='FAIL',error=None,rows=rows,diagnostic_entries=entries,limits_percent=LIMITS)
    def capture():
        nonlocal last
        req=cam.capture_request()
        try:
            md=req.get_metadata(); ts=int(md['SensorTimestamp']); image=req.make_array('main').copy()
        finally:
            req.release()
        require(ts>last and ts<=ipc.clock(),'INVALID_RAW_TIMESTAMP'); last=ts
        r=record_markers(image,md,det)
        require(r['scaler_crop']==CROP and 0<=ipc.clock()-ts<=500_000_000,'INVALID_CAPTURE')
        r['sensor_timestamp_ns']=ts
        return r
    try:
        cam.configure(cam.create_video_configuration(main={'size':SIZE,'format':'RGB888'},controls={'FrameRate':10.0},queue=False))
        cam.start(); started=True; time.sleep(5)
        fit=[capture() for _ in range(5)]
        H,ref,quality=recover(fit,world)
        require(all(q['pass'] for q in quality),'RECOVERY_FIT_UNSTABLE')
        report['fit_quality']=quality
        for i in range(1,args.frames+1):
            record=capture(); row=estimate_frame(record,loc,H,ref,camera)
            row.update(session=folder.name,frame_id=i,sensor_timestamp_ns=record['sensor_timestamp_ns'],localization_valid=False,navigation_authorized=False,physical_commands_sent=0)
            # Run the unchanged gate on each independent diagnostic sample; a rejected
            # observation is recorded as rejected, never used as operational feedback.
            gate=ipc.ShadowFeedback(ipc.evaluate_size,ipc.LIMITS)
            error=None
            try:
                gate.read(row,ipc.clock())
            except RuntimeError as exc:
                error=str(exc)
            entry=dict(record=record,row=row,gate_error=error,gate_pass=error is None,diagnostic_only=True)
            entries.append(entry); rows.append(row)
            ipc.publish(folder/f'diagnostic_{i:03}.json',entry)
            print('FRAME',i,'| THYMIO %',round(row['robots']['0']['marker_size_max_error_percent'],3),
                  '| KEYESTUDIO %',round(row['robots']['1']['marker_size_max_error_percent'],3),
                  '| GATE',error or 'PASS',flush=True)
        report['robots']={rid:pose_stats(rows,rid) for rid in LIMITS}
        report['gate_pass_frames']=sum(e['gate_pass'] for e in entries)
        report['gate_errors']=[e['gate_error'] for e in entries if not e['gate_pass']]
        for rid,q in report['robots'].items():
            p0=before['robots'][rid]
            q['before_xy_cm']=[p0['x_cm'],p0['y_cm']]
            q['estimated_displacement_from_pre_action_cm']=math.dist(q['before_xy_cm'],q['mean_xy_cm'])
        report['result']='DIAGNOSTIC_COMPLETE'
    except BaseException as exc:
        report['error']=repr(exc)
    finally:
        try:
            if started: cam.stop()
        finally:
            cam.close()
        ipc.publish(folder/'summary.json',report)
        print(json.dumps({k:v for k,v in report.items() if k not in ('rows','diagnostic_entries','fit_quality')},indent=2),flush=True)
        print('REPORT:',folder/'summary.json',flush=True)
    return int(report['result']!='DIAGNOSTIC_COMPLETE')


if __name__=='__main__':
    raise SystemExit(main())

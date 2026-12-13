#!/usr/bin/env python3
"""Read-only recovery of EXP66T-R1 evidence. No camera, motor or TCP access.
Never substitutes a historical waypoint for an undetected physical target.
"""
import argparse
import json
import math
from pathlib import Path
from datetime import datetime
import run_exp66t_r1_preflight_v422 as t

FLAT = t.EVIDENCE / 'exp64d_flat_target_20261212_132616_811679/chromatic_recovery_20261212_132934_461707/summary.json'
FLAT_SHA = 'd592ea357b227f348f8535dc610cee289b31d0b2c3094e039b480ed7f1872b6c'

def recover_bottle(frames, baseline, radius, body):
    obs = [t.resolve_target(f['objects'], 'bottle') for f in frames]
    pts = [o['contact_cm'] for o in obs]
    raw = t.mean(pts)
    jitter = max(math.dist(p, raw) for p in pts)
    t.require(jitter <= .5, 'TARGET_TEMPORAL_INSTABILITY:bottle')
    ref = baseline['target_summary']['bottle']
    t.require(ref['samples'] == 5, 'CALIBRATION_SAMPLE_COUNT')
    delta = [a-b for a,b in zip(ref['measured_center_cm'],ref['mean_contact_xy_cm'])]
    center = [a+b for a,b in zip(raw,delta)]
    for p in (raw,center):
        t.require(radius<=p[0]<=100-radius and radius<=p[1]<=130-radius,'TARGET_FOOTPRINT_OUTSIDE')
    pose = frames[-1]['row']['robots']['0']
    gaps = [t.clearance(pose, body, p, radius) for p in (raw,center)]
    return dict(raw_contact_cm=raw, experimental_center_cm=center, radius_cm=radius,
                temporal_max_cm=jitter, min_confidence=min(o['confidence'] for o in obs),
                raw_gap_cm=gaps[0], corrected_gap_cm=gaps[1], phase=t.phase(gaps),
                gap_certified=False, physical_center_validated=False)

def check():
    body=dict(front_cm=5.6,rear_cm=5.2,left_cm=5.5,right_cm=5.5)
    pose=dict(x_cm=20,y_cm=30,robot_heading_deg=90)
    base={'target_summary':{'bottle':{'samples':5,'measured_center_cm':[20,54],'mean_contact_xy_cm':[20,50]}}}
    frames=[{'objects':[{'class_name':'bottle','contact_cm':[20,50],'confidence':.35}], 'row':{'robots':{'0':pose}}} for _ in range(5)]
    result=recover_bottle(frames,base,2.75,body)
    assert result['experimental_center_cm']==[20,54]
    assert math.isclose(result['raw_gap_cm'],11.65)
    assert math.isclose(result['corrected_gap_cm'],15.65)
    assert not result['gap_certified']
    for bad in ([],frames[0]['objects']*2):
        try: recover_bottle([dict(frames[0],objects=bad)]*5,base,2.75,body)
        except RuntimeError as e: assert 'MISSING_OR_AMBIGUOUS_TARGET' in str(e)
        else: raise AssertionError('missing or duplicate accepted')
    print('EXP66T-R2 RECOVERY CONTRACTS: 6/6 PASS (synthetic)')

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--check',action='store_true');p.add_argument('--session',type=Path)
    a=p.parse_args();check()
    if a.check:return 0
    t.require(a.session is not None,'SESSION_REQUIRED')
    folder=a.session.resolve()
    t.require(folder.parent==t.EVIDENCE.resolve() and folder.name.startswith('exp64_exp66t_preflight_'),'INVALID_SESSION')
    for path,sha in t.SOURCES.items():t.require(t.digest(t.ROOT/path)==sha,'SOURCE_CHANGED:'+path)
    base=t.verified(t.BASE,t.BASE_SHA);m=t.verified(t.MEASURED,t.MEASURED_SHA)
    acq=t.load(folder/'acquisition.json');det=t.load(folder/'detections.json')
    t.require(acq['session']==det['session']==folder.name and det['acquisition_sha256']==t.digest(folder/'acquisition.json') and det['model_sha256']==t.MODEL_SHA,'ACQUISITION_BINDING')
    t.require(len(acq['frames'])==len(det['frames'])==t.COUNT,'MISSING_FRAMES')
    from src.navigation.physical_feedback_exp65f_v422 import verify_post_stop_stability
    frames=[];previous=None
    for f,d in zip(acq['frames'],det['frames']):
        t.require(f['frame_id']==d['frame_id'] and f['sha256']==d['image_sha256'] and t.digest(folder/f['image'])==f['sha256'],'FRAME_BINDING')
        if previous is not None: verify_post_stop_stability(previous,f['row'])
        previous=f['row'];frames.append({**f,'objects':d['objects']})
    bodies=t.load(t.ROOT/'config/robots/physical_geometry_v42105.json')['robots']
    radius=max(2.75,float(m['physical_target_centers']['coca_cola']['nominal_radius_cm']))
    flat=t.verified(FLAT,FLAT_SHA)
    # Expose existing detector configuration/metadata for reuse, not old coordinates as live.
    candidates=[]
    for f in sorted((t.ROOT/'scripts').glob('*.py')):
        if f.name.startswith('run_exp66t'):continue
        s=f.read_text(errors='replace')
        if 'chromatic_recovery' in s or ('mean_center_cm' in s and ('cv2.inRange' in s or 'connectedComponents' in s)):
            candidates.append(f.name)
    report={'experiment':'EXP66T_R2_EVIDENCE_RECOVERY','result':'PARTIAL_OBSERVATION_ONLY',
            'source_session':folder.name,'acquisition_sha256':t.digest(folder/'acquisition.json'),
            'detections_sha256':t.digest(folder/'detections.json'), 'navigation_authorized':False,
            'physical_commands_sent':0,'mission_goal_verified':False,
            'poses_at_capture':previous['robots'],'thymio':recover_bottle(frames,base,radius,bodies['0']),
            'keyestudio':{'status':'TARGET_NOT_RESOLVED','reason':'CUP_ABSENT_OR_NOT_DETECTED; FLAT_TARGET_REQUIRES_CURRENT_DETECTION'},
            'historical_flat_metadata':{k:v for k,v in flat.items() if k not in ('frames','rows','observations','detections','images','samples','candidates')},
            'existing_detector_scripts':candidates,
            'all_detected_classes':[[[o['class_name'],round(o['confidence'],3)] for o in f['objects']] for f in frames]}
    out=t.EVIDENCE/('exp64_exp66t_r2_recovery_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'));out.mkdir(mode=0o700)
    t.write(out/'summary.json',report)
    print(json.dumps(report,indent=2,allow_nan=False));print('REPORT:',out/'summary.json')
    return 0

if __name__=='__main__':raise SystemExit(main())

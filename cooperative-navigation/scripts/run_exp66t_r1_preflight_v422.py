#!/usr/bin/env python3
"""EXP66T: camera-only current-scene preflight. Never opens motors or TCP.
Detects current targets on the same captured frames used for M4 localization.
Historical contact-to-center residuals are an experimental calibration, not
current positions or certified error bounds. No physical authorization.
"""
import argparse
import hashlib
import json
import math
import os
import statistics
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
EVIDENCE = ROOT / 'evidencias/seguranca/v422'
CONDA = Path('/dados/ambientes/miniforge3/bin/conda')
MODEL = ROOT / 'recursos/models/yolov8n.pt'
MODEL_SHA = 'f59b3d833e2ff32e194b5bb8e08d211dc7c5bdf144b90d2c8412c47ccfc83b36'
BASE = EVIDENCE / 'exp64d_scene_20261212_131203_244505/yolo_m4_20261212_131555_489045/yolo_m4.json'
BASE_SHA = '22151f9ea6ada73b417a7d544f9e66e2ff677b356efe49e94681b4217bc71998'
MEASURED = ROOT / 'evidencias/calibracao/v422/elevated_planes_revalidation/A01_20261211_224528_168845/measured_scene_simulation_20261211_232517_191052.json'
MEASURED_SHA = '1a94bf48227d1b83bb3df2d1956701f3b69ced5d3746123a2961e712d57708a2'
SOURCES = {
    'scripts/observar_m4_v422.py': '19bead449c3416c8ff1562ef85952275fc6a60090f81e5a247cd2d05d0c08b6d',
    'scripts/recuperar_calibracao_v422.py': 'b3786c1a32c8e04f8c47dc25457f5ee6c8058c9814134ae025be62c96dfbeeb5',
    'src/navigation/localization_v422.py': '41084fdea132151c16dd413922fe9cdc801d200ccaf6af894697180de9c2327e',
    'scripts/validar_feedback_m4_session_v422.py': 'ae1c5abc870a622c1a5c1e8062eac12e46ced32fc22ef90bd56e1f2b51c6b346',
    'scripts/validar_politica_marcadores_v422.py': 'a7bd1129290d9e1d84fba75ba7fec590de8c91d6fc820240193b88259513be26',
    'config/geometry_v422_100x130.json': 'a9734fab4c98574344cc7c2e18d51826192f26d13bcef81048963598dd5215c5',
}
TARGETS = {'0': ('bottle', 'coca_cola'), '1': ('cup', 'cup')}
KEYS = ('x_cm', 'y_cm', 'robot_heading_deg')
LIMITS = {'0': 6., '1': 12.}
COUNT = 5


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def load(path):
    return json.loads(Path(path).read_text())


def write(path, data):
    with Path(path).open('x') as out:
        json.dump(data, out, indent=2, allow_nan=False)


def verified(path, sha):
    require(digest(path) == sha, 'HASH_MISMATCH:' + str(path))
    return load(path)


def clock():
    return time.clock_gettime_ns(time.CLOCK_BOOTTIME)


def point(H, xy):
    x, y = xy
    a, b, c = [sum(v*w for v,w in zip(row, (x,y,1.))) for row in H]
    require(all(math.isfinite(z) for z in (a,b,c)) and abs(c)>1e-10, 'INVALID_PROJECTION')
    return [a/c,b/c]


def inside(p):
    return len(p)==2 and all(math.isfinite(v) for v in p) and 0<=p[0]<=100 and 0<=p[1]<=130


def mean(points):
    return [statistics.mean(p[i] for p in points) for i in (0,1)]


def clearance(p, body, center, radius):
    x,y,h = (p[k] for k in KEYS)
    t=math.radians(h); dx=center[0]-x; dy=center[1]-y
    f=dx*math.cos(t)+dy*math.sin(t)
    l=-dx*math.sin(t)+dy*math.cos(t)
    nf=min(body['front_cm'],max(-body['rear_cm'],f))
    nl=min(body['left_cm'],max(-body['right_cm'],l))
    return math.hypot(f-nf,l-nl)-radius


def phase(gaps):
    low,high=min(gaps),max(gaps)
    if low<10: return 'STOP_OR_UNCERTAIN_CLEARANCE'
    if high<=12: return 'GOAL_ESTIMATED_NOT_CERTIFIED'
    if low<=12: return 'GOAL_DISAGREEMENT_STOP'
    if low<=15: return 'FINAL_APPROACH'
    return 'NORMAL_NAVIGATION'


def resolve_target(detections, label):
    hits=[d for d in detections if d['class_name']==label and inside(d['contact_cm'])]
    require(len(hits)==1, 'MISSING_OR_AMBIGUOUS_TARGET:'+label+':'+str(len(hits)))
    return hits[0]


def aggregate(frames, baseline, radii, bodies):
    require(len(frames)==COUNT, 'FRAME_COUNT')
    targets={}; distances={}; dynamic={}; raw_scene={}
    for rid,(label,name) in TARGETS.items():
        obs=[resolve_target(f['objects'],label) for f in frames]
        pts=[x['contact_cm'] for x in obs]; avg=mean(pts)
        jitter=max(math.dist(p,avg) for p in pts)
        require(jitter<=.5, 'TARGET_TEMPORAL_INSTABILITY:'+label)
        ref=baseline['target_summary'][label]
        require(ref['samples']==5, 'CALIBRATION_SAMPLE_COUNT')
        delta=[a-b for a,b in zip(ref['measured_center_cm'],ref['mean_contact_xy_cm'])]
        center=[a+b for a,b in zip(avg,delta)]
        require(inside(center), 'CORRECTED_CENTER_OUTSIDE:'+label)
        radius=radii[name]
        for p in (avg,center):
            require(radius<=p[0]<=100-radius and radius<=p[1]<=130-radius, 'TARGET_FOOTPRINT_OUTSIDE:'+label)
        targets[name]={'class_name':label,'assigned_robot':rid,'raw_contact_cm':avg,
                       'historical_calibration_offset_cm':delta,'estimated_center_cm':center,
                       'nominal_radius_cm':radius,'temporal_max_cm':jitter,
                       'minimum_detection_confidence':min(o['confidence'] for o in obs),
                       'physical_center_validated':False,'samples':COUNT}
        # Key names for geometry supervisor compatibility, not measured coordinates.
        dynamic[name]={'measured_center_cm':center,'nominal_radius_cm':radius}
        raw_scene[name]={'measured_center_cm':avg,'nominal_radius_cm':radius}
        pose=frames[-1]['row']['robots'][rid]
        g0=clearance(pose,bodies[rid],avg,radius); g1=clearance(pose,bodies[rid],center,radius)
        distances[rid]={'target':name,'raw_contact_hypothesis_gap_cm':g0,'corrected_center_gap_cm':g1,
                        'hypothesis_range_cm':[min(g0,g1),max(g0,g1)],'phase':phase([g0,g1]),
                        'gap_certified':False}
    require(math.dist(targets['cup']['estimated_center_cm'],targets['coca_cola']['estimated_center_cm'])>sum(radii.values()),'TARGETS_OVERLAP')
    return targets,distances,dynamic,raw_scene


def self_test():
    assert point([[2,0,1],[0,2,2],[0,0,1]],[3,4])==[7,10]
    body=dict(front_cm=5.6,rear_cm=5.2,left_cm=5.5,right_cm=5.5)
    p=dict(x_cm=20,y_cm=30,robot_heading_deg=90)
    assert math.isclose(clearance(p,body,[20,50],2.75),11.65)
    assert math.isclose(clearance(p,body,[40,30],2.75),11.75)
    assert phase([16,17])=='NORMAL_NAVIGATION'
    assert phase([13,15])=='FINAL_APPROACH'
    assert phase([10.5,11.9])=='GOAL_ESTIMATED_NOT_CERTIFIED'
    assert phase([9.9,12])=='STOP_OR_UNCERTAIN_CLEARANCE'
    assert phase([11,14])=='GOAL_DISAGREEMENT_STOP'
    def fail(fn,reason):
        try:fn()
        except RuntimeError as e:assert str(e).startswith(reason),str(e)
        else:raise AssertionError(reason)
    fail(lambda:resolve_target([], 'cup'),'MISSING_OR_AMBIGUOUS_TARGET')
    d={'class_name':'cup','contact_cm':[74,83],'confidence':.8}
    fail(lambda:resolve_target([d,d],'cup'),'MISSING_OR_AMBIGUOUS_TARGET')
    assert resolve_target([d], 'cup')==d
    base={'target_summary':{k:{'samples':5,'measured_center_cm':[x,84],'mean_contact_xy_cm':[x,80]} for k,x in [('bottle',29),('cup',74)]}}
    frames=[{'objects':[dict(d),{'class_name':'bottle','contact_cm':[29,80],'confidence':.8}], 'row':{'robots':{'0':p,'1':p}}} for _ in range(COUNT)]
    t,dist,_,_=aggregate(frames,base,{'coca_cola':2.75,'cup':5.75},{'0':body,'1':body})
    assert t['cup']['estimated_center_cm']==[74,87]
    assert t['coca_cola']['estimated_center_cm']==[29,84]
    assert dist['0']['gap_certified'] is False
    print('EXP66T OFFLINE CONTRACTS: PASS (14 assertions; no hardware)',flush=True)


def acquire(folder):
    import cv2
    import numpy as np
    from picamera2 import Picamera2
    from observar_m4_v422 import detector, record_markers, estimate_frame, SIZE, CROP
    from recuperar_calibracao_v422 import recover
    from src.navigation.localization_v422 import FrozenLocalization
    from validar_feedback_m4_session_v422 import ShadowFeedback
    from validar_politica_marcadores_v422 import evaluate_size
    loc=FrozenLocalization.load(ROOT)
    geo=load(ROOT/'config/geometry_v422_100x130.json')
    world=np.array([geo['aruco']['fixed_markers'][str(i)][:2] for i in (10,11,12,13)],dtype=np.float32)
    camera=np.array([50,-45,105],dtype=float)
    gate=ShadowFeedback(evaluate_size,LIMITS); det=detector();cam=Picamera2();started=False;last=-1
    frames=[]
    def capture():
        nonlocal last
        req=cam.capture_request()
        try:
            md=req.get_metadata();ts=int(md['SensorTimestamp']);image=req.make_array('main').copy()
        finally:req.release()
        require(ts>last and 0<=clock()-ts<=500_000_000,'INVALID_CAPTURE_TIME');last=ts
        r=record_markers(image,md,det)
        require(r['scaler_crop']==CROP,'INVALID_CROP');r['sensor_timestamp_ns']=ts
        return r,image
    try:
        cam.configure(cam.create_video_configuration(main={'size':SIZE,'format':'RGB888'},controls={'FrameRate':10.},queue=False))
        cam.start();started=True;time.sleep(5)
        fit=[capture()[0] for _ in range(5)]
        H,ref,quality=recover(fit,world)
        require(all(q['pass'] for q in quality),'RECOVERY_FIT_UNSTABLE')
        for i in range(1,COUNT+1):
            r,image=capture();row=estimate_frame(r,loc,H,ref,camera)
            row.update(session=folder.name,frame_id=i,sensor_timestamp_ns=r['sensor_timestamp_ns'],localization_valid=False,navigation_authorized=False,physical_commands_sent=0)
            row=gate.read(row,clock())
            image_path=folder/f'frame_{i:03}.jpg'
            require(cv2.imwrite(str(image_path),image,[cv2.IMWRITE_JPEG_QUALITY,97]),'IMAGE_WRITE_FAILED')
            frames.append({'frame_id':i,'image':image_path.name,'sha256':digest(image_path),'row':row})
            print('CAPTURE:',i,'AGE MS:',round(row['sensor_age_ms'],2),flush=True)
            time.sleep(.15)
    finally:
        try:
            if started:cam.stop()
        finally:cam.close()
    write(folder/'acquisition.json',{'session':folder.name,'homography':H.tolist(),'fit_quality':quality,'frames':frames,'physical_commands_sent':0,'navigation_authorized':False})


def infer(folder):
    from ultralytics import YOLO
    acq=load(folder/'acquisition.json');H=acq['homography'];model=YOLO(str(MODEL));out=[]
    for f in acq['frames']:
        path=folder/f['image'];require(digest(path)==f['sha256'],'IMAGE_HASH_MISMATCH')
        pred=model.predict(source=str(path),imgsz=2048,conf=.15,device='cpu',verbose=False)[0]
        objects=[]
        for b in pred.boxes:
            box=[float(v) for v in b.xyxy[0].tolist()];label=pred.names[int(b.cls[0].item())];confidence=float(b.conf[0].item())
            contact=[(box[0]+box[2])/2,box[3]];ground=point(H,contact)
            objects.append({'class_name':label,'confidence':confidence,'bbox_px':box,'contact_cm':ground})
        out.append({'frame_id':f['frame_id'],'image_sha256':f['sha256'],'objects':objects})
        print('YOLO FRAME:',f['frame_id'],'TARGETS:',[(o['class_name'],round(o['confidence'],3)) for o in objects if o['class_name'] in ('bottle','cup')],flush=True)
    write(folder/'detections.json',{'session':folder.name,'model_sha256':digest(MODEL),'acquisition_sha256':digest(folder/'acquisition.json'),'frames':out})


def preflight():
    for path,sha in SOURCES.items():require(digest(ROOT/path)==sha,'SOURCE_CHANGED:'+path)
    baseline=verified(BASE,BASE_SHA);m=verified(MEASURED,MEASURED_SHA)
    require(baseline['model_sha256']==MODEL_SHA and digest(MODEL)==MODEL_SHA,'MODEL_CHANGED')
    require(baseline['projection']=='M4_RAW_HOMOGRAPHY' and baseline['contact_estimation']=='BBOX_BOTTOM_CENTER','BASELINE_MODEL_CHANGED')
    cfg=load(ROOT/'config/robots/physical_geometry_v42105.json');bodies=cfg['robots']
    radii={name:float(m['physical_target_centers'][name]['nominal_radius_cm']) for _,name in TARGETS.values()}
    radii['coca_cola']=max(2.75,radii['coca_cola'])
    require(input('Both robots stopped; motor supplies OFF; camera/scene stationary; no physical server. Type READY: ')=='READY','CANCELLED')
    folder=EVIDENCE/('exp64_exp66t_preflight_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'));folder.mkdir(mode=0o700)
    report={'experiment':'EXP66T_LIVE_OBJECT_PREFLIGHT','result':'FAIL','error':None,'navigation_authorized':False,'physical_commands_sent':0,'mission_goal_verified':False,'object_positions_from_current_frames':False,'target_geometry_validated':False}
    try:
        env=os.environ.copy();env['PYTHONPATH']=str(ROOT)+':'+str(ROOT/'scripts');env.pop('PYTHONHOME',None);env.pop('LD_LIBRARY_PATH',None)
        script=str(Path(__file__).resolve())
        subprocess.run(['/usr/bin/python3',script,'--acquire',str(folder)],cwd=ROOT,env=env,check=True,timeout=60)
        subprocess.run([str(CONDA),'run','--no-capture-output','-n','thymio-yolo','python','-u',script,'--infer',str(folder)],cwd=ROOT,env=env,check=True,timeout=180)
        acq=load(folder/'acquisition.json');det=load(folder/'detections.json')
        require(acq['session']==det['session']==folder.name and det['acquisition_sha256']==digest(folder/'acquisition.json') and det['model_sha256']==MODEL_SHA,'ACQUISITION_BINDING')
        require(len(acq['frames'])==len(det['frames'])==COUNT,'MISSING_FRAMES')
        from src.navigation.physical_feedback_exp65f_v422 import verify_post_stop_stability
        frames=[];previous=None
        for f,d in zip(acq['frames'],det['frames']):
            require(f['frame_id']==d['frame_id'] and f['sha256']==d['image_sha256'] and digest(folder/f['image'])==f['sha256'],'FRAME_BINDING')
            if previous is not None:verify_post_stop_stability(previous,f['row'])
            previous=f['row'];frames.append({**f,'objects':d['objects']})
        targets,gaps,scene,raw=aggregate(frames,baseline,radii,bodies)
        report.update(result='OBSERVED_DYNAMIC_SCENE',object_positions_from_current_frames=True,
            current_poses=previous['robots'],targets=targets,distances=gaps,dynamic_scene=scene,raw_contact_scene=raw,
            historical_calibration_sha256=BASE_SHA,measured_geometry_sha256=MEASURED_SHA,
            acquisition_sha256=digest(folder/'acquisition.json'),detections_sha256=digest(folder/'detections.json'),
            notes=['Historical offsets are local experimental calibration, not certified accuracy.',
                   'Bounding-box contact point is not physical center.',
                   'No automatic motor dispatch; object geometry and other obstacles require review.',
                   'Both gap hypotheses use freshly detected objects. No old target position is used as current.'])
        # Keep every detection in the evidence; do not silently discard unknown obstacles.
        report['other_detections']=[{'frame_id':f['frame_id'],'objects':[o for o in f['objects'] if o['class_name'] not in ('cup','bottle') and inside(o['contact_cm'])]} for f in frames]
    except BaseException as e:report['error']=repr(e)
    path=folder/'summary.json';write(path,report)
    print(json.dumps({k:v for k,v in report.items() if k!='other_detections'},indent=2));print('REPORT:',path,'SHA256:',digest(path),flush=True)
    return int(report['result']=='FAIL')


def main():
    p=argparse.ArgumentParser(description=__doc__);m=p.add_mutually_exclusive_group(required=True)
    m.add_argument('--check',action='store_true');m.add_argument('--preflight',action='store_true');m.add_argument('--acquire',type=Path);m.add_argument('--infer',type=Path)
    a=p.parse_args()
    if a.check:self_test();return 0
    if a.preflight:self_test();return preflight()
    folder=(a.acquire or a.infer).resolve();require(folder.parent==EVIDENCE.resolve() and folder.name.startswith('exp64_exp66t_preflight_') and folder.is_dir(),'INVALID_SESSION_DIRECTORY')
    if a.acquire:acquire(folder)
    else:infer(folder)
    return 0

if __name__=='__main__':raise SystemExit(main())

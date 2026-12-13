#!/usr/bin/env python3
"""Read-only rim geometry experiment. No camera, transport or motor APIs.
Uses a current/pre-existing EXP66T-R1 image set and known object heights.
Candidates are not certified centers or permission to move.
"""
import argparse
import hashlib
import json
import math
from datetime import datetime
from pathlib import Path
import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
EVIDENCE = ROOT / 'evidencias/seguranca/v422'
# Same approximate camera center as the M4 acquisition. Not a certified bound.
CAMERA = np.array([50., -45., 105.])
PP = 24.0  # rectified pixels per cm; image-processing parameter only

def require(ok, message):
    if not ok:
        raise RuntimeError(message)

def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def verified(path, expected):
    require(sha(path) == expected, 'HASH_MISMATCH:' + str(path))
    return json.loads(path.read_text())

def elevation(H, height):
    require(math.isfinite(height) and 0 < height < CAMERA[2], 'INVALID_HEIGHT')
    k = 1 - height / CAMERA[2]
    E = np.array([[k, 0, (1-k)*CAMERA[0]], [0,k,(1-k)*CAMERA[1]], [0,0,1.]])
    return E @ np.array(H, dtype=float)

def transform(H, points):
    a = np.asarray(points, dtype=float).reshape(-1, 2)
    q = np.c_[a, np.ones(len(a))] @ H.T
    require(np.isfinite(q).all() and (np.abs(q[:,2]) > 1e-10).all(), 'INVALID_PROJECTION')
    return q[:,:2] / q[:,2,None]

def radial_support(edges, x, y, radius):
    # Fraction of angular bins with an edge within 0.12 cm of the rim.
    a = np.arange(120)*2*np.pi/120
    hits = np.zeros(len(a), dtype=bool)
    for dr in (-3,-2,-1,0,1,2,3):
        xx = np.rint(x+(radius+dr)*np.cos(a)).astype(int)
        yy = np.rint(y+(radius+dr)*np.sin(a)).astype(int)
        valid = (xx>=0)&(xx<edges.shape[1])&(yy>=0)&(yy<edges.shape[0])
        hits[valid] |= edges[yy[valid],xx[valid]]>0
    return float(hits.mean())

def candidates(image, H, box, height, radius):
    # Rectify the upper portion of the YOLO box (with padding) to a metric plane.
    x1,y1,x2,y2 = map(float,box)
    require(x2>x1 and y2>y1, 'INVALID_BOX')
    w,h=x2-x1,y2-y1
    corners=np.array([[x1-.18*w,y1-.16*h],[x2+.18*w,y1-.16*h],
                      [x2+.18*w,y1+.68*h],[x1-.18*w,y1+.68*h]])
    P=elevation(H,height)
    world=transform(P,corners); lo=world.min(axis=0)-.5; hi=world.max(axis=0)+.5
    W,Hh=np.ceil((hi-lo)*PP).astype(int)
    require(12<W<=1600 and 12<Hh<=1600,'RECTIFIED_ROI_INVALID')
    T=np.array([[PP,0,-PP*lo[0]],[0,PP,-PP*lo[1]],[0,0,1.]])
    M=T@P
    rect=cv2.warpPerspective(image,M,(W,Hh))
    grey=cv2.cvtColor(rect,cv2.COLOR_BGR2GRAY)
    grey=cv2.GaussianBlur(grey,(5,5),0)
    edges=cv2.Canny(grey,45,120)
    # Broad search ranges; not physical occupancy bounds.
    rmin=max(4,round(radius*.45*PP)); rmax=round(radius*1.25*PP)
    found=[]
    for threshold in (20,30,40):
        circles=cv2.HoughCircles(grey,cv2.HOUGH_GRADIENT,dp=1.2,minDist=max(8,rmin//2),param1=120,param2=threshold,minRadius=rmin,maxRadius=rmax)
        if circles is not None:
            found.extend((float(x),float(y),float(r)) for x,y,r in circles[0])
    contours,_=cv2.findContours(edges,cv2.RETR_LIST,cv2.CHAIN_APPROX_NONE)
    for contour in contours:
        if len(contour)<30:continue
        (x,y),(a,b),_=cv2.fitEllipse(contour)
        if min(a,b)<=0 or max(a,b)/min(a,b)>1.30:continue
        r=(a+b)/4
        if rmin<=r<=rmax:found.append((x,y,r))
    inv=np.linalg.inv(P)
    scored=[]
    for x,y,r in found:
        xy=lo+np.array([x,y])/PP
        uv=transform(inv,[xy])[0]
        if not (x1-.12*w<=uv[0]<=x2+.12*w and y1-.12*h<=uv[1]<=y1+.55*h):continue
        if not (0<=xy[0]<=100 and 0<=xy[1]<=130):continue
        support=radial_support(edges,x,y,r)
        if support<.40:continue
        scored.append(dict(center_cm=xy.tolist(),rim_radius_cm=float(r/PP),edge_support=support,rectified_xy=[x,y],rectified_radius=r))
    distinct=[]
    for c in sorted(scored,key=lambda c:c['edge_support'],reverse=True):
        if not any(math.dist(c['center_cm'],d['center_cm'])<.35 and abs(c['rim_radius_cm']-d['rim_radius_cm'])<.35 for d in distinct):distinct.append(c)
    # Keep alternatives for visual review. Never silently resolve ambiguous centers.
    distinct=distinct[:12]
    for i,c in enumerate(distinct):
        x,y=map(round,c['rectified_xy']);r=round(c['rectified_radius'])
        cv2.circle(rect,(x,y),r,(0,255,255),2);cv2.circle(rect,(x,y),3,(0,0,255),-1)
        cv2.putText(rect,str(i+1),(x+5,y),cv2.FONT_HERSHEY_SIMPLEX,.45,(0,0,255),1)
    return distinct,rect

def consensus(frames):
    if len(frames)!=5 or any(not f for f in frames):return dict(status='MISSING_RIM_CANDIDATES')
    options=[]
    for seed in frames[0]:
        group=[seed]
        for f in frames[1:]:
            nearby=[c for c in f if math.dist(c['center_cm'],seed['center_cm'])<=.55 and abs(c['rim_radius_cm']-seed['rim_radius_cm'])<=.55]
            if not nearby:break
            group.append(max(nearby,key=lambda c:c['edge_support']))
        if len(group)!=5:continue
        mean=np.mean([c['center_cm'] for c in group],axis=0).tolist()
        jitter=max(math.dist(c['center_cm'],mean) for c in group)
        if jitter>.55:continue
        if not any(math.dist(mean,q['center_cm'])<=.5 for q in options):
            options.append(dict(center_cm=mean,temporal_max_cm=jitter,mean_rim_radius_cm=float(np.mean([c['rim_radius_cm'] for c in group])),minimum_edge_support=min(c['edge_support'] for c in group)))
    return dict(status='UNIQUE_REPEATABLE_HYPOTHESIS' if len(options)==1 else 'AMBIGUOUS_OR_UNSTABLE',options=options)

def check():
    p=elevation(np.eye(3),14.2)
    assert np.allclose(transform(p,[CAMERA[:2]])[0],CAMERA[:2])
    assert np.allclose(transform(p,[[50,60]])[0],[50,45.8])
    assert np.allclose(transform(np.linalg.inv(p),transform(p,[[23,80]])),[[23,80]])
    im=np.zeros((240,240),dtype=np.uint8);cv2.circle(im,(120,120),60,255,2)
    assert radial_support(im,120,120,60)>.95
    assert radial_support(im,30,30,15)==0
    q=dict(center_cm=[28.,85.],rim_radius_cm=2.7,edge_support=.8)
    assert consensus([[q]]*5)['status']=='UNIQUE_REPEATABLE_HYPOTHESIS'
    assert consensus([[q]]*4+[[]])['status']=='MISSING_RIM_CANDIDATES'
    z=dict(q,center_cm=[31.,85.])
    assert consensus([[q,z]]*5)['status']=='AMBIGUOUS_OR_UNSTABLE'
    # End-to-end synthetic circle in a metric plane with an identity image-to-world mapping.
    # Use a realistic pixel scale; explicitly invert the assumed plane mapping.
    G=np.array([[1/PP,0,0],[0,1/PP,0],[0,0,1.]])
    h=10.;P=elevation(G,h);center=np.array([20.,30.]);uv=transform(np.linalg.inv(P),[center])[0]
    im=np.full((1200,1200,3),200,np.uint8);rad=round(2.75*PP/(1-h/105))
    cv2.circle(im,tuple(np.rint(uv).astype(int)),rad,(20,20,20),3)
    x,y=uv;box=[x-rad-5,y-rad-5,x+rad+5,y+rad*3]
    c,_=candidates(im,G,box,h,2.75)
    assert any(math.dist(i['center_cm'],center)<.4 for i in c),c
    print('RIM GEOMETRY CONTRACTS: 9/9 PASS (synthetic only)')

def audit(folder,expected,heights):
    require(folder.parent==EVIDENCE.resolve() and folder.name.startswith('exp64_exp66t_preflight_'),'INVALID_SOURCE')
    pre=verified(folder/'summary.json',expected)
    require(pre['result']=='OBSERVED_DYNAMIC_SCENE' and pre['physical_commands_sent']==0 and pre['navigation_authorized'] is False,'INVALID_PREFLIGHT')
    acq=verified(folder/'acquisition.json',pre['acquisition_sha256']);det=verified(folder/'detections.json',pre['detections_sha256'])
    require(acq['session']==det['session']==folder.name and det['acquisition_sha256']==pre['acquisition_sha256'],'SOURCE_BINDING')
    require(len(acq['frames'])==len(det['frames'])==5,'FRAME_COUNT')
    out=EVIDENCE/('exp64_exp66v_rim_geometry_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'));out.mkdir(mode=0o700)
    results={};H=np.array(acq['homography'],dtype=float)
    for name,label in [('coca_cola','bottle'),('cup','cup')]:
        target=pre['targets'][name];height=heights[name];frames=[]
        for f,d in zip(acq['frames'],det['frames']):
            path=(folder/f['image']).resolve()
            require(path.parent==folder and sha(path)==f['sha256']==d['image_sha256'] and f['frame_id']==d['frame_id'],'FRAME_BINDING')
            obs=[o for o in d['objects'] if o['class_name']==label and 0<=o['contact_cm'][0]<=100 and 0<=o['contact_cm'][1]<=130]
            require(len(obs)==1,'MISSING_OR_AMBIGUOUS_TARGET:'+name)
            im=cv2.imread(str(path));require(im is not None,'IMAGE_READ_FAILED')
            cs,annotated=candidates(im,H,obs[0]['bbox_px'],height,target['nominal_radius_cm'])
            require(cv2.imwrite(str(out/f"{name}_{f['frame_id']:03}.jpg"),annotated),'IMAGE_WRITE_FAILED')
            frames.append(cs)
            print('RIM FRAME:',name,f['frame_id'],'CANDIDATES:',len(cs),flush=True)
        result=consensus(frames)
        for q in result.get('options',[]):
            q['distance_to_raw_cm']=math.dist(q['center_cm'],target['raw_contact_cm'])
            q['distance_to_corrected_cm']=math.dist(q['center_cm'],target['estimated_center_cm'])
        results[name]=dict(height_cm=height,raw_contact_cm=target['raw_contact_cm'],corrected_center_cm=target['estimated_center_cm'],nominal_occupancy_radius_cm=target['nominal_radius_cm'],**result,frames=frames)
        print(name,json.dumps({k:v for k,v in results[name].items() if k!='frames'},allow_nan=False),flush=True)
    report=dict(experiment='EXP66V_RIM_GEOMETRY',result='OFFLINE_RIM_HYPOTHESES_ONLY',source_session=folder.name,source_sha256=expected,camera_assumed_center_cm=CAMERA.tolist(),targets=results,physical_commands_sent=0,navigation_authorized=False,target_geometry_validated=False,mission_goal_verified=False,notes=['Rim radius is not occupancy radius.','Repeatability is not accuracy.','Shared camera calibration, not an independent sensor.','Independent physical validation and uncertainty bounds required.','No physical executor changes.'])
    path=out/'summary.json';path.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print('RESULT:',report['result'],'REPORT:',path,'SHA256:',sha(path),flush=True)

def main():
    p=argparse.ArgumentParser(description=__doc__);g=p.add_mutually_exclusive_group(required=True);g.add_argument('--check',action='store_true');g.add_argument('--session',type=Path);p.add_argument('--sha256');p.add_argument('--bottle-height-cm',type=float);p.add_argument('--cup-height-cm',type=float);a=p.parse_args()
    if a.check:check();return
    require(a.sha256 and all(v is not None and math.isfinite(v) and 0<v<40 for v in (a.bottle_height_cm,a.cup_height_cm)),'MEASURED_HEIGHTS_AND_HASH_REQUIRED')
    audit(a.session.resolve(),a.sha256,{'coca_cola':a.bottle_height_cm,'cup':a.cup_height_cm})

if __name__=='__main__':main()

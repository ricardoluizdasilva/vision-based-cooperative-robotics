#!/usr/bin/env python3
"""Recover cup candidates from EXP66T captured images. Offline camera evidence only.
No motors, network controller, or live navigation. No coordinates entered manually.
Tile detections are hypotheses; historical bbox correction is not certified for tiles.
"""
import argparse
import json
import math
from pathlib import Path
from datetime import datetime
import run_exp66t_r1_preflight_v422 as t


def windows(w, h, fraction, n):
    cw, ch = round(w*fraction), round(h*fraction)
    return [(round(i*(w-cw)/(n-1)), round(j*(h-ch)/(n-1)), cw, ch)
            for j in range(n) for i in range(n)]


def iou(a,b):
    x1,y1,x2,y2=a; u1,v1,u2,v2=b
    overlap=max(0,min(x2,u2)-max(x1,u1))*max(0,min(y2,v2)-max(y1,v1))
    union=(x2-x1)*(y2-y1)+(u2-u1)*(v2-v1)-overlap
    return overlap/union if union>0 else 0.


def distinct(items):
    # Cluster only highly overlapping hypotheses; do not choose one of distinct cups.
    keep=[]
    for item in sorted(items,key=lambda o:o['confidence'],reverse=True):
        if not any(iou(item['bbox_px'],k['bbox_px'])>=.5 for k in keep):
            keep.append(item)
    return keep


def translated(box, tile):
    x,y,_,_=tile
    return [box[0]+x,box[1]+y,box[2]+x,box[3]+y]


def check():
    tiles=windows(4056,3040,.65,2)
    assert len(tiles)==4 and tiles[0][:2]==(0,0)
    assert tiles[-1][0]+tiles[-1][2]==4056
    assert tiles[-1][1]+tiles[-1][3]==3040
    assert translated([10,20,30,40],(100,200,50,50))==[110,220,130,240]
    assert iou([0,0,10,10],[0,0,10,10])==1
    assert iou([0,0,10,10],[20,20,30,30])==0
    a={'bbox_px':[0,0,10,10],'confidence':.6};b={'bbox_px':[1,1,11,11],'confidence':.8}
    assert distinct([a,b])==[b]
    assert len(distinct([a,{'bbox_px':[20,20,30,30],'confidence':.7}]))==2
    print('EXP66T-R3 TILE CONTRACTS: 8/8 PASS (synthetic)',flush=True)


def run(folder):
    import cv2
    from ultralytics import YOLO
    t.require(folder.parent==t.EVIDENCE.resolve() and folder.name.startswith('exp64_exp66t_preflight_'),'INVALID_SESSION')
    for path,sha in t.SOURCES.items():t.require(t.digest(t.ROOT/path)==sha,'SOURCE_CHANGED:'+path)
    base=t.verified(t.BASE,t.BASE_SHA); m=t.verified(t.MEASURED,t.MEASURED_SHA)
    t.require(t.digest(t.MODEL)==t.MODEL_SHA,'MODEL_CHANGED')
    acq=t.load(folder/'acquisition.json');det=t.load(folder/'detections.json')
    t.require(acq['session']==det['session']==folder.name and det['acquisition_sha256']==t.digest(folder/'acquisition.json') and det['model_sha256']==t.MODEL_SHA,'ACQUISITION_BINDING')
    t.require(len(acq['frames'])==len(det['frames'])==t.COUNT,'MISSING_FRAMES')
    for f,d in zip(acq['frames'],det['frames']):
        t.require(f['frame_id']==d['frame_id'] and f['sha256']==d['image_sha256'] and t.digest(folder/f['image'])==f['sha256'],'FRAME_BINDING')
    out=t.EVIDENCE/('exp64_exp66t_r3_cup_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'));out.mkdir(mode=0o700)
    model=YOLO(str(t.MODEL)); H=acq['homography'];frames=[]; results=[]
    def detect(image, tiles, size):
        h,w=image.shape[:2]; candidates=[]
        for tile in tiles:
            x,y,cw,ch=tile
            pred=model.predict(source=image[y:y+ch,x:x+cw],imgsz=size,conf=.15,device='cpu',classes=[41],verbose=False)[0]
            for b in pred.boxes:
                label=pred.names[int(b.cls[0].item())]
                if label!='cup':continue
                box=[float(v) for v in b.xyxy[0].tolist()]
                # Reject truncated detections at internal tile boundaries.
                if (x>0 and box[0]<3) or (y>0 and box[1]<3) or (x+cw<w and box[2]>cw-3) or (y+ch<h and box[3]>ch-3):continue
                box=translated(box,tile);contact=t.point(H,[(box[0]+box[2])/2,box[3]])
                if t.inside(contact):candidates.append(dict(class_name='cup',confidence=float(b.conf[0].item()),bbox_px=box,contact_cm=contact,source='tile',tile_px=list(tile)))
        return candidates
    for f,d in zip(acq['frames'],det['frames']):
        image=cv2.imread(str(folder/f['image']));t.require(image is not None,'IMAGE_READ_FAILED')
        h,w=image.shape[:2];cand=detect(image,windows(w,h,.65,2),1536)
        unique=distinct(cand)
        # Second scale only if first scale produced no candidate.
        if not unique:
            cand+=detect(image,windows(w,h,.48,3),1280);unique=distinct(cand)
        print('FRAME',f['frame_id'],'CUP CANDIDATES:',[(round(o['confidence'],3),[round(v,2) for v in o['contact_cm']]) for o in unique],flush=True)
        annotated=image.copy()
        for o in [*d['objects'],*unique]:
            if o['class_name'] not in ('cup','bottle'):continue
            x1,y1,x2,y2=map(round,o['bbox_px']); color=(0,255,0) if o['class_name']=='cup' else (0,0,255)
            cv2.rectangle(annotated,(x1,y1),(x2,y2),color,6);cv2.putText(annotated,f"{o['class_name']} {o['confidence']:.2f}",(x1,max(40,y1-10)),cv2.FONT_HERSHEY_SIMPLEX,1.5,color,3)
        cv2.imwrite(str(out/f"review_{f['frame_id']:03}.jpg"),cv2.resize(annotated,(2028,1520)))
        results.append(dict(frame_id=f['frame_id'],image_sha256=f['sha256'],all_tile_candidates=cand,distinct_candidates=unique))
        frames.append({**f,'objects':[o for o in d['objects'] if o['class_name']!='cup']+unique})
    report=dict(experiment='EXP66T_R3_CUP_TILE_RECOVERY',result='PARTIAL_OBSERVATION_ONLY',source_session=folder.name,acquisition_sha256=t.digest(folder/'acquisition.json'),original_detections_sha256=t.digest(folder/'detections.json'),model_sha256=t.MODEL_SHA,physical_commands_sent=0,navigation_authorized=False,mission_goal_verified=False,target_geometry_validated=False,cup_detected_frames=sum(len(r['distinct_candidates'])==1 for r in results),frames=results)
    try:
        bodies=t.load(t.ROOT/'config/robots/physical_geometry_v42105.json')['robots']
        radii={name:float(m['physical_target_centers'][name]['nominal_radius_cm']) for _,name in t.TARGETS.values()};radii['coca_cola']=max(2.75,radii['coca_cola'])
        targets,gaps,scene,raw=t.aggregate(frames,base,radii,bodies)
        report.update(result='BOTH_TARGETS_OBSERVED_UNVALIDATED',targets=targets,distances=gaps,dynamic_scene=scene,raw_contact_scene=raw)
    except RuntimeError as e:report['geometry_error']=str(e)
    report['notes']=['Captured-frame evidence, not fresh navigation permission.','Tiled bbox correction is experimental; operator review and independent geometric validation required.','No historical target position substituted.']
    t.write(out/'summary.json',report)
    print(json.dumps({k:v for k,v in report.items() if k!='frames'},indent=2));print('REPORT:',out/'summary.json','SHA256:',t.digest(out/'summary.json'),flush=True)
    return 0 if report['result']=='BOTH_TARGETS_OBSERVED_UNVALIDATED' else 1


def main():
    p=argparse.ArgumentParser(description=__doc__);g=p.add_mutually_exclusive_group(required=True);g.add_argument('--check',action='store_true');g.add_argument('--session',type=Path);a=p.parse_args();check()
    return 0 if a.check else run(a.session.resolve())

if __name__=='__main__':raise SystemExit(main())

#!/usr/bin/env python3
"""EXP66U: V421 catalogue + saved V422 observations + cooperative model replay.
Read-only with respect to the original evidence/config. Never dispatches motors,
opens camera, or connects to a server. Unknown detections remain unresolved.
"""
import argparse
import copy
import hashlib
import json
import math
from pathlib import Path
from datetime import datetime

ROOT = Path(__file__).resolve().parents[1]
EVIDENCE = ROOT / 'evidencias/seguranca/v422'
CAT = ROOT / 'config/objects/object_catalog_v421.json'
RIDS = ('0', '1')
ASSIGN = {'0': ('bottle', 'coca_cola'), '1': ('cup', 'cup')}
KEYS = ('x_cm', 'y_cm', 'robot_heading_deg')
LIMITS = {'0': 6., '1': 12.}
# Use the later, more conservative V422 can radius, not the old 2.5 cm.
CAN_MIN = 2.75
KNOWN_IDS = {'bottle': 39, 'cup': 41, 'bowl': 45, 'tv': 62}
PRE_SHA = '16f358a2677fae1a6fc1a7a1f02a7d0477301f6cf254eff2b9362ae30a97496a'
DEFAULT = 'exp64_exp66t_preflight_20261213_130228_460861'


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def load(path):
    return json.loads(Path(path).read_text())


def verified(path, sha):
    require(digest(path) == sha, 'HASH_MISMATCH:'+str(path))
    return load(path)


def catalog_effective(original):
    cat = copy.deepcopy(original)
    require(cat['version'] == 'V421.0-experimental' and cat['physical_navigation_authorized'] is False,
            'CATALOG_VERSION_OR_AUTHORIZATION')
    changes = []
    for label, _ in ASSIGN.values():
        q = cat['objects'][label]
        require(q['class_id']==KNOWN_IDS[label] and q['target_candidate'] is True, 'CATALOG_TARGET_INVALID:'+label)
        r,m,o = (q[k] for k in ('physical_radius_cm','safety_margin_cm','occupancy_radius_cm'))
        require(all(math.isfinite(x) for x in (r,m,o)) and r>0 and m>=0 and o>=r+m, 'CATALOG_RADIUS_INVALID')
        if label == 'bottle' and r < CAN_MIN:
            changes.append({'object':label,'catalogue_radius_cm':r,'effective_radius_cm':CAN_MIN,
                            'reason':'LATER_V422_DIMENSION; ORIGINAL_CATALOG_UNCHANGED'})
            q['physical_radius_cm'] = CAN_MIN
            q['occupancy_radius_cm'] = max(o,CAN_MIN+m)
    return cat, changes


def inside(p):
    return len(p)==2 and all(math.isfinite(x) for x in p) and 0<=p[0]<=100 and 0<=p[1]<=130


def normalize(objects, catalog):
    known, unresolved, outside = [], [], []
    for i, o in enumerate(objects):
        if not inside(o['contact_cm']):
            outside.append(o); continue
        label=o['class_name']
        if label not in KNOWN_IDS:
            unresolved.append(o); continue
        known.append(dict(o,object_id=i,class_id=KNOWN_IDS[label],position_cm=o['contact_cm'],inside_arena=True,
                          target_candidate=catalog['objects'].get(label,{}).get('target_candidate',False)))
    return known, unresolved, outside


def markers_for_image(path):
    import cv2
    img=cv2.imread(str(path))
    require(img is not None,'IMAGE_READ_FAILED')
    gray=cv2.cvtColor(img,cv2.COLOR_BGR2GRAY)
    params=cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod=cv2.aruco.CORNER_REFINE_SUBPIX
    det=cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50),params)
    required={0,1,10,11,12,13}
    for scale in (.5,1.):
        g=cv2.resize(gray,None,fx=scale,fy=scale,interpolation=cv2.INTER_AREA) if scale!=1 else gray
        corners,ids,_=det.detectMarkers(g)
        if ids is None: continue
        ids=[int(x) for x in ids.flatten()]
        if len(ids)==len(required) and set(ids)==required:
            return {'result':'PASS','image':str(path),'duplicate_ids':[],
                    'markers':[{'id':i,'corners_px':(c.reshape(4,2)/scale).tolist()} for i,c in zip(ids,corners)]}
    return None


def catalog_frame(objects, row, image, cat, marker_detection):
    from src.planning.object_scene_v421 import build_object_scene, resolve_duplicates
    from src.planning.robot_object_association_v421 import associate_robot_detections
    known, unresolved, outside=normalize(objects,cat)
    associations=[]
    if marker_detection is not None:
        perception={'image':str(image),'navigation_authorized':False,'fixed_references':[10,11,12,13],
                    'objects':known,'robots':{r:{'inside_arena':row['robots'][r]['inside_arena'],
                         'marker_position_cm':[row['robots'][r]['x_cm'],row['robots'][r]['y_cm']]} for r in RIDS}}
        known,associations=associate_robot_detections(perception,marker_detection,cat)
    retained,suppressed=resolve_duplicates(known,cat)
    # Never discard uncharacterized in-arena detections from the evidence.
    unresolved.extend(o for o in retained if o['class_name'] not in cat['objects'])
    subset=[o for o in retained if o['class_name'] in cat['objects']]
    selected={r:build_object_scene(subset,cat,label)['target'] for r,(label,_) in ASSIGN.items()}
    return {'targets':selected,'retained_catalog_objects':subset,'suppressed':suppressed,
            'robot_associations':associations,'association_attempted':marker_detection is not None,
            'unresolved':unresolved,'outside':outside}


def read_scene(folder, sha):
    import run_exp66t_r1_preflight_v422 as t
    require(folder.parent==EVIDENCE.resolve() and folder.name.startswith('exp64_exp66t_preflight_'),'INVALID_SOURCE_SESSION')
    pre=verified(folder/'summary.json',sha)
    require(pre['result']=='OBSERVED_DYNAMIC_SCENE' and pre['object_positions_from_current_frames'] is True
            and pre['physical_commands_sent']==0 and pre['navigation_authorized'] is False,'INVALID_PREFLIGHT')
    acq=verified(folder/'acquisition.json',pre['acquisition_sha256'])
    det=verified(folder/'detections.json',pre['detections_sha256'])
    require(acq['session']==det['session']==folder.name and det['acquisition_sha256']==pre['acquisition_sha256']
            and det['model_sha256']==t.MODEL_SHA,'INVALID_FRAME_BINDING')
    cat,changes=catalog_effective(load(CAT))
    baseline=verified(t.BASE,t.BASE_SHA)
    bodies=load(ROOT/'config/robots/physical_geometry_v42105.json')['robots']
    radii={name:cat['objects'][label]['physical_radius_cm'] for label,name in ASSIGN.values()}
    require(len(acq['frames'])==len(det['frames'])==5,'FRAME_COUNT')
    frames=[]; audit=[]; previous=0
    for a,d in zip(acq['frames'],det['frames']):
        image=(folder/a['image']).resolve()
        require(image.parent==folder and digest(image)==a['sha256']==d['image_sha256'] and
                a['frame_id']==d['frame_id'] and a['frame_id']>previous,'IMAGE_BINDING')
        previous=a['frame_id']; row=a['row']
        for r in RIDS:
            p=row['robots'][r]
            require(p['inside_arena'] is True and all(math.isfinite(p[k]) for k in KEYS)
                    and 0<=p['marker_size_max_error_percent']<=LIMITS[r], 'INVALID_POSE:'+r)
        try: md=markers_for_image(image)
        except (ImportError,AttributeError): md=None
        fa=catalog_frame(d['objects'],row,image,cat,md)
        audit.append(dict(frame_id=previous,**fa))
        frames.append(dict(a,objects=list(fa['targets'].values())))
    targets,gaps,corrected,raw=t.aggregate(frames,baseline,radii,bodies)
    poses=copy.deepcopy(frames[-1]['row']['robots'])
    return dict(catalog_version=cat['version'],catalog_sha256=digest(CAT),catalog_changes=changes,
                source_sha256=sha,poses=poses,targets=targets,distances=gaps,scenes={'RAW_CONTACT_HYPOTHESIS':raw,'CORRECTED_CENTER_HYPOTHESIS':corrected},
                frame_audit=audit,unresolved_counts=[len(a['unresolved']) for a in audit],
                associations_require_review=True,physical_geometry_validated=False)


def simulate(scene, maximum):
    """Use existing kinematics, scheduler and S0/R3 without changing margins."""
    import run_exp66l_r3_coordinator_v422 as r3
    from run_exp66j_offline import SCALES
    from src.navigation.incremental_controller import Action
    from src.navigation import conservative_supervisor_v422 as s0
    from rotation_envelope_exp66_r3_v422 import evaluate_rotation
    import mission_scheduler_exp66o_v422 as scheduler
    from run_exp66k_coordinator_v422 import Budget
    planner,_,_=r3.prepare_offline(); model=planner.model
    # Only use the existing body/kinematic model, not its old goal or scene.
    scenes=scene['scenes']; poses=copy.deepcopy(scene['poses']); trace=[]; blocks=[]; history=[]
    corrected=scenes['CORRECTED_CENTER_HYPOTHESIS']; raw=scenes['RAW_CONTACT_HYPOTHESIS']
    # Legacy rotation API insists on three specific keys. Third is an explicit
    # duplicate of one current hypothesis, not a third independent measurement.
    rotation_scenes={'MEASURED':corrected,'OBSERVED_HISTORICAL':raw,'OBSERVED_CURRENT_M4':corrected}
    def gap(r,p,g):
        o=g[ASSIGN[r][1]]
        return model.bodies[r].circle_clearance(*(p[k] for k in KEYS),o['measured_center_cm'],o['nominal_radius_cm'])
    def gaps(r,p): return {n:gap(r,p,g) for n,g in scenes.items()}
    def err(r,p):
        x,y=corrected[ASSIGN[r][1]]['measured_center_cm']
        return (math.degrees(math.atan2(y-p['y_cm'],x-p['x_cm']))-p['robot_heading_deg']+180)%360-180
    budget=Budget(maximum); frame=0
    def next_row():
        nonlocal frame
        frame+=1
        return {'session':'EXP66U_MODEL_REPLAY','frame_id':frame,'robots':copy.deepcopy(poses)}
    def choose(row,r,attempts):
        current=row['robots'];p=current[r];gs=gaps(r,p);low=min(gs.values());high=max(gs.values())
        static={n:s0.evaluate_static(current,model.bodies,g) for n,g in scenes.items()}
        limiting=min(static.values(),key=lambda z:z['minimum_margin_cm'])
        base={'robot_id':r,'gaps_cm':gs,'proposed_action':None,'static_margin_cm':limiting['minimum_margin_cm'],
              'dominant_constraint':limiting['dominant_constraint'],'navigation_authorized':False}
        if not all(q['conservative_pass'] for q in static.values()):return 'BLOCKED',dict(base,reason='STATIC_S0')
        if 10<=low and high<=12:return 'GOAL',dict(base,reason='ESTIMATED_GOAL_BOTH_HYPOTHESES')
        if low<=12:return 'BLOCKED',dict(base,reason='GOAL_OR_CLEARANCE_DISAGREEMENT')
        e=err(r,p); actions=[Action.FORWARD] if abs(e)<=12 else [Action.TURN_LEFT if e>0 else Action.TURN_RIGHT,Action.FORWARD]
        rejected=[]
        for action in actions:
            ends=[model.endpoint(r,p,action,k) for k in (1.,SCALES[r])]
            if any(not all(math.isfinite(v) for v in q.values()) for q in ends):raise RuntimeError('INVALID_ENDPOINT')
            if action==Action.FORWARD:
                if any(min(gs[n]-gap(r,z,g) for n,g in scenes.items())<.2 for z in ends):
                    rejected.append([action.value,'PROGRESS']);continue
                if any(min(gaps(r,z).values())<10 for z in ends):
                    rejected.append([action.value,'GAP_FLOOR']);continue
            elif any(abs(err(r,z))>=abs(e) for z in ends):
                rejected.append([action.value,'ANGLE']);continue
            c=dict(robot_id=r,action=action.value,candidate_accepted=True,predicted_pose=ends[0],amplified_pose=ends[1],physical_motion_authorized=False,navigation_authorized=False)
            if action==Action.FORWARD:
                try: checks=[s0.evaluate_candidate(r,current,dict(c,predicted_pose=z),model.bodies,g) for g in scenes.values() for z in ends]
                except RuntimeError as exc:
                    if str(exc)!='INVALID_CANDIDATE_MOTION':raise
                    rejected.append([action.value,str(exc)]);continue
                ok=all(q['conservative_pass'] for q in checks); margin=min(q['conservative_margin_cm'] for q in checks)
            else:
                q=evaluate_rotation(r,current,c,model.bodies,rotation_scenes);ok=q['conservative_pass'];margin=q.get('minimum_margin_cm')
            if not ok or margin is None or margin<.5:
                rejected.append([action.value,'S0_R3_MARGIN',margin]);continue
            return 'ACTION',dict(base,reason='SIMULATION_CANDIDATE',proposed_action=action.value,endpoint=ends[0],margin_cm=margin,
                                  physically_tested_action=(action.value in r3.ALLOWED[r]))
        return 'BLOCKED',dict(base,reason='NO_ADMISSIBLE_ACTION',rejected=rejected)
    def execute(row,r,d,b):
        a=d['proposed_action'];b.claim(r,a);poses[r].update(d['endpoint']);b.confirm(r,a)
        trace.append(dict(robot_id=r,action=a,margin_cm=d['margin_cm'],after_gaps_cm=gaps(r,poses[r]),
                          simulated=True,physically_tested_action=d['physically_tested_action']))
    state=scheduler.schedule_mission(budget,next_row,choose,execute,blocks,history)
    return dict(state=state,counts=budget.completed,goals_estimated=budget.goals,trace=trace,blocks=blocks,history=history,
                final_poses=poses,final_gaps_cm={r:gaps(r,poses[r]) for r in RIDS},
                final_decisions={r:choose({'robots':poses},r,budget.attempts[r])[1] for r in RIDS},
                original_S0_retained=True,unknown_obstacles_not_modelled=True,
                simulation_only=True,physical_commands_sent=0,navigation_authorized=False)


def self_test():
    cat={'version':'V421.0-experimental','physical_navigation_authorized':False,'objects':{
        'bottle':{'class_id':39,'target_candidate':True,'physical_radius_cm':2.5,'safety_margin_cm':3.,'occupancy_radius_cm':5.5},
        'cup':{'class_id':41,'target_candidate':True,'physical_radius_cm':5.75,'safety_margin_cm':3.,'occupancy_radius_cm':8.75}}}
    effective,changes=catalog_effective(cat)
    assert cat['objects']['bottle']['physical_radius_cm']==2.5
    assert effective['objects']['bottle']['physical_radius_cm']==2.75
    assert effective['objects']['bottle']['occupancy_radius_cm']==5.75
    assert effective['objects']['cup']==cat['objects']['cup']
    assert len(changes)==1
    k,u,o=normalize([{'class_name':'cup','contact_cm':[10,10]},{'class_name':'phone','contact_cm':[20,20]}, {'class_name':'bottle','contact_cm':[-1,0]}],effective)
    assert len(k)==len(u)==len(o)==1 and k[0]['class_id']==41 and u[0]['class_name']=='phone'
    bad=copy.deepcopy(cat);bad['physical_navigation_authorized']=True
    try:catalog_effective(bad)
    except RuntimeError:pass
    else:raise AssertionError('authorization not rejected')
    print('EXP66U LOCAL CONTRACTS: PASS (7 assertions, no hardware)',flush=True)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--check',action='store_true');p.add_argument('--session',type=Path);p.add_argument('--sha256',default=PRE_SHA);p.add_argument('--max-per-robot',type=int,default=80)
    a=p.parse_args();self_test()
    if a.check:return 0
    require(1<=a.max_per_robot<=100,'INVALID_BUDGET')
    folder=(a.session or EVIDENCE/DEFAULT).resolve()
    out=EVIDENCE/('exp64_exp66u_catalog_plan_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'));out.mkdir(mode=0o700)
    report={'experiment':'EXP66U_CATALOG_MODEL_REPLAY','result':'FAIL','physical_commands_sent':0,'navigation_authorized':False,'mission_goal_verified':False}
    try:
        scene=read_scene(folder,a.sha256);report['scene']=scene
        print('CATALOG:',scene['catalog_version'],'UNRESOLVED PER FRAME:',scene['unresolved_counts'],flush=True)
        print('CURRENT CAPTURE GAPS:',json.dumps(scene['distances']),flush=True)
        report['simulation']=simulate(scene,a.max_per_robot);report['result']='SIMULATION_COMPLETED'
    except Exception as e:report['error']=repr(e)
    path=out/'summary.json';path.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print(json.dumps({k:v for k,v in report.items() if k not in ('scene','simulation')},indent=2))
    if 'simulation' in report:
        print(json.dumps({k:v for k,v in report['simulation'].items() if k not in ('trace','history','blocks')},indent=2))
    print('REPORT:',path,'SHA256:',digest(path),flush=True)
    return int(report['result']=='FAIL')

if __name__=='__main__':raise SystemExit(main())

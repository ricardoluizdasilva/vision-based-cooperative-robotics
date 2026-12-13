#!/usr/bin/env python3
"""EXP66U-R5: common-hypothesis goal search and visual evidence review.
Simulation only. Never opens motors, camera, or network. Reuses the completed
R4.2 simulated staging endpoint, NOT the physical position of either robot.
The two estimates are hypotheses, not certified uncertainty bounds.
"""
import argparse
import copy
import json
import math
from datetime import datetime
from pathlib import Path

RIDS = ('0', '1')
RAW = 'RAW_CONTACT_HYPOTHESIS'
CORRECTED = 'CORRECTED_CENTER_HYPOTHESIS'
KEYS = ('x_cm', 'y_cm', 'robot_heading_deg')


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def common_goal(gaps, low=10., high=12.):
    return (set(gaps) == {RAW, CORRECTED} and
            all(math.isfinite(x) and low <= x <= high for x in gaps.values()))


def validate_stage(report, source_sha):
    require(report['experiment'] == 'EXP66U_R4_2_STAGED_APPROACH_SENSITIVITY', 'WRONG_REPORT_TYPE')
    require(report['source_sha256'] == source_sha, 'PREFLIGHT_BINDING_MISMATCH')
    require(report['simulation_only'] is True and report['physical_commands_sent'] == 0
            and report['navigation_authorized'] is False, 'UNEXPECTED_AUTHORIZATION')
    s = report['stage']
    require(s['result'] == 'BOTH_ESTIMATED_GOALS_REACHED' and
            set(s['active_target_hypotheses']) == {RAW, CORRECTED} and
            s['robot_error_assumption_cm'] == 5. and s['target_error_assumption_cm'] == 1.
            and s['goal_band_cm'] == [15.,20.] and s['simulation_only'] is True
            and s['physical_commands_sent'] == 0 and s['navigation_authorized'] is False,
            'INCOMPATIBLE_STAGE')
    require(set(s['goals_estimated']) == set(RIDS) and all(s['goals_estimated'].values()), 'STAGE_INCOMPLETE')
    require(set(s['counts']) == set(RIDS) and all(type(n) is int and n >= 0 for n in s['counts'].values()), 'INVALID_COUNTS')
    require(set(s['final_poses']) == set(RIDS) and set(s['final_gaps_cm']) == set(RIDS), 'INVALID_STAGE_ROBOTS')
    for r in RIDS:
        require(all(math.isfinite(s['final_poses'][r][k]) for k in KEYS), 'INVALID_POSE')
        require(common_goal(s['final_gaps_cm'][r], 15., 20.), 'INVALID_STAGE_GAPS')
    require(len(s['actions']) == sum(s['counts'].values()), 'ACTION_COUNT_MISMATCH')
    return s


def same_pose(a,b):
    return (math.isclose(a['x_cm'], b['x_cm'], abs_tol=1e-7, rel_tol=0.) and
            math.isclose(a['y_cm'], b['y_cm'], abs_tol=1e-7, rel_tol=0.) and
            abs((a['robot_heading_deg']-b['robot_heading_deg']+180)%360-180) <= 1e-7)


def replay(stage, scene, model, supervisor, actions, scales):
    """Revalidate saved nominal/amplified actions, without searching again."""
    poses = copy.deepcopy(scene['poses']); counts = dict.fromkeys(RIDS,0)
    minimum = math.inf
    for a in stage['actions']:
        rid, label = a['robot_id'], a['action']
        require(rid in RIDS and label in ('FORWARD','TURN_LEFT','TURN_RIGHT'), 'BAD_ACTION')
        require(a['simulated'] is True and a['physical_motion_authorized'] is False
                and a['navigation_authorized'] is False, 'UNEXPECTED_ACTION_AUTHORIZATION')
        ok, static_margin = supervisor.static(poses)
        require(ok, 'REPLAY_STATIC_REJECTED')
        ends = [model.endpoint(rid, poses[rid], actions[label], k) for k in (1.,scales[rid])]
        require(same_pose(ends[0],a['endpoint']) and same_pose(ends[1],a['amplified_endpoint']), 'REPLAY_ENDPOINT_MISMATCH')
        for p in ends:
            require(min(supervisor.gaps(rid,p).values()) >= 15., 'REPLAY_STAGE_FLOOR')
        margin, reason = supervisor.sweep(rid,poses,label,ends)
        require(margin is not None, 'REPLAY_SWEEP_REJECTED:'+reason)
        require(math.isclose(margin,a['margin_cm'],rel_tol=0.,abs_tol=1e-7), 'REPLAY_MARGIN_MISMATCH')
        minimum = min(minimum,static_margin,margin)
        poses[rid].update(ends[0]); counts[rid] += 1
    require(counts == stage['counts'], 'REPLAY_COUNT_MISMATCH')
    for r in RIDS:
        require(same_pose(poses[r],stage['final_poses'][r]), 'REPLAY_FINAL_POSE_MISMATCH')
        gaps=supervisor.gaps(r,poses[r])
        require(common_goal(gaps,15.,20.), 'REPLAY_STAGE_GOAL_MISMATCH')
        require(all(math.isclose(gaps[k],stage['final_gaps_cm'][r][k],abs_tol=1e-7,rel_tol=0.) for k in gaps), 'REPLAY_GAP_MISMATCH')
    require(supervisor.static(poses)[0], 'REPLAY_FINAL_STATIC_REJECTED')
    return {'actions':sum(counts.values()),'counts':counts,'minimum_margin_cm':minimum,'simulation_only':True}


def make_review(folder, output, scene, u):
    """Create a review image from captured evidence; no new camera acquisition."""
    import cv2
    import numpy as np
    acq=u.load(folder/'acquisition.json'); frame=acq['frames'][-1]
    audit=scene['frame_audit'][-1]
    require(audit['frame_id']==frame['frame_id'], 'REVIEW_FRAME_MISMATCH')
    p=(folder/frame['image']).resolve()
    require(p.parent==folder and u.digest(p)==frame['sha256'], 'REVIEW_IMAGE_HASH')
    img=cv2.imread(str(p)); require(img is not None,'REVIEW_IMAGE_READ')
    H=np.asarray(acq['homography'],dtype=float); require(H.shape==(3,3) and np.isfinite(H).all(),'INVALID_H')
    inv=np.linalg.inv(H)
    def pixel(xy):
        a=inv @ np.array([*xy,1.]); require(np.isfinite(a).all() and abs(a[2])>1e-10,'INVALID_REVIEW_PROJECTION')
        return tuple(int(round(v/a[2])) for v in a[:2])
    # Raw detections are image boxes; centre hypotheses are ground projections.
    # Use distinct colours; unresolved detections remain visible, not suppressed.
    def box(obj,color,label):
        x1,y1,x2,y2=map(lambda z:int(round(z)),obj['bbox_px'])
        cv2.rectangle(img,(x1,y1),(x2,y2),color,6)
        cv2.putText(img,label,(x1,max(35,y1-12)),cv2.FONT_HERSHEY_SIMPLEX,1.05,color,3,cv2.LINE_AA)
    for o in audit['unresolved']:
        box(o,(0,165,255),'UNRESOLVED '+o['class_name']+' '+str(round(o['confidence'],2)))
    for r,o in audit['targets'].items():
        box(o,(60,220,60),o['class_name']+' '+str(round(o['confidence'],2)))
    for name in ('coca_cola','cup'):
        t=scene['targets'][name]
        for k,col,tag in (('raw_contact_cm',(255,160,20),'RAW'),('estimated_center_cm',(255,0,255),'CORRECTED')):
            xy=t[k]; px=pixel(xy)
            cv2.drawMarker(img,px,col,cv2.MARKER_CROSS,45,5)
            cv2.putText(img,tag+' '+name,(px[0]+25,px[1]+25),cv2.FONT_HERSHEY_SIMPLEX,1.05,col,3,cv2.LINE_AA)
            rad=t['nominal_radius_cm']
            poly=np.array([pixel((xy[0]+rad*math.cos(th),xy[1]+rad*math.sin(th))) for th in np.linspace(0,2*math.pi,65)],dtype=np.int32)
            cv2.polylines(img,[poly],True,col,4,cv2.LINE_AA)
    cv2.putText(img,'CAPTURED EVIDENCE ONLY - NOT A LIVE SAFETY CHECK',(25,55),cv2.FONT_HERSHEY_SIMPLEX,1.3,(0,0,255),4,cv2.LINE_AA)
    dest=output/'review_frame.jpg'; require(cv2.imwrite(str(dest),img),'REVIEW_WRITE_FAILED')
    return {'path':str(dest),'sha256':u.digest(dest),'frame_id':frame['frame_id'],'unresolved':audit['unresolved']}


def self_test():
    assert common_goal({RAW:10.,CORRECTED:12.})
    assert not common_goal({RAW:8.16,CORRECTED:11.58})
    assert not common_goal({RAW:11.41,CORRECTED:15.31})
    assert not common_goal({RAW:11.})
    assert not common_goal({RAW:float('nan'),CORRECTED:11.})
    assert same_pose(dict(x_cm=1,y_cm=2,robot_heading_deg=0),dict(x_cm=1,y_cm=2,robot_heading_deg=360))
    assert not same_pose(dict(x_cm=1,y_cm=2,robot_heading_deg=0),dict(x_cm=1,y_cm=2,robot_heading_deg=1))
    pose=dict(x_cm=1.,y_cm=2.,robot_heading_deg=90.)
    s=dict(result='BOTH_ESTIMATED_GOALS_REACHED',active_target_hypotheses=[RAW,CORRECTED],robot_error_assumption_cm=5.,target_error_assumption_cm=1.,goal_band_cm=[15.,20.],simulation_only=True,physical_commands_sent=0,navigation_authorized=False,goals_estimated=dict.fromkeys(RIDS,True),counts=dict.fromkeys(RIDS,0),final_poses={r:dict(pose) for r in RIDS},final_gaps_cm={r:{RAW:15.5,CORRECTED:19.5} for r in RIDS},actions=[])
    rep=dict(experiment='EXP66U_R4_2_STAGED_APPROACH_SENSITIVITY',source_sha256='abc',simulation_only=True,physical_commands_sent=0,navigation_authorized=False,stage=s)
    assert validate_stage(rep,'abc') is s
    for key,value in [('source_sha256','bad'),('navigation_authorized',True),('physical_commands_sent',1)]:
        try:validate_stage(dict(rep,**{key:value}),'abc')
        except RuntimeError:pass
        else:raise AssertionError(key)
    print('EXP66U-R5 CHECKS: 11/11 PASS (synthetic only)',flush=True)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--check',action='store_true'); ap.add_argument('--session',type=Path); ap.add_argument('--sha256'); ap.add_argument('--previous',type=Path); ap.add_argument('--previous-sha256'); ap.add_argument('--width',type=int,default=16); ap.add_argument('--depth',type=int,default=50); ap.add_argument('--max-per-robot',type=int,default=40)
    a=ap.parse_args(); self_test()
    if a.check:return 0
    require(a.session and a.sha256 and a.previous and a.previous_sha256 and 1<=a.width<=32 and 1<=a.depth<=100 and 1<=a.max_per_robot<=80,'INVALID_ARGUMENTS')
    import run_exp66u_catalog_plan_v422 as u
    import run_exp66u_r4_2_approach_v422 as r4
    import run_exp66l_r3_coordinator_v422 as legacy
    from run_exp66j_offline import SCALES
    from src.navigation.incremental_controller import Action
    from src.navigation import conservative_supervisor_v422 as s0
    from rotation_envelope_exp66_r3_v422 import LIMITS,evaluate_rotation
    source=a.session.resolve(); previous=a.previous.resolve()
    require(previous.parent.parent==u.EVIDENCE.resolve() and previous.parent.name.startswith('exp64_exp66u_r4_2_approach_') and previous.name=='summary.json','INVALID_PREVIOUS_PATH')
    stage=validate_stage(u.verified(previous,a.previous_sha256),a.sha256)
    scene=u.read_scene(source,a.sha256)
    planner,_,_=legacy.prepare_offline(); model=planner.model
    sup=r4.ApproachSupervisor(model.bodies,scene['scenes'],s0,LIMITS,5.,(RAW,CORRECTED))
    replay_result=replay(stage,scene,model,sup,Action,SCALES)
    print('STAGING REPLAY:',json.dumps(replay_result),flush=True)
    folder=u.EVIDENCE/('exp64_exp66u_r5_common_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')); folder.mkdir(mode=0o700)
    review=make_review(source,folder,scene,u)
    print('REVIEW IMAGE:',review['path'],flush=True)
    final=r4.run_stage(scene,model,s0,LIMITS,evaluate_rotation,SCALES,Action,stage['final_poses'],(RAW,CORRECTED),2.,10.,12.,a.max_per_robot,a.depth,a.width)
    joint=final['result']=='BOTH_ESTIMATED_GOALS_REACHED' and all(common_goal(final['final_gaps_cm'][r]) for r in RIDS)
    report=dict(experiment='EXP66U_R5_COMMON_GOAL',result='COMMON_HYPOTHESIS_SIMULATION_GOAL' if joint else 'COMMON_GOAL_NOT_FOUND_IN_BOUNDED_SEARCH',source_sha256=a.sha256,previous_sha256=a.previous_sha256,staging_replay=replay_result,common_final=final,review=review,unresolved_counts=scene['unresolved_counts'],unknown_obstacles_not_modelled=True,target_uncertainty_certified=False,continuous_bounds_certified=False,simulation_only=True,physical_commands_sent=0,navigation_authorized=False,mission_goal_verified=False)
    path=folder/'summary.json';path.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print('RESULT:',report['result'],'REPORT:',path,'SHA256:',u.digest(path),flush=True)
    return 0


if __name__=='__main__':raise SystemExit(main())

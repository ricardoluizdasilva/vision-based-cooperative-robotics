"""EXP64D camera-only preflight; no actuator or network connections."""
import copy
import json
from datetime import datetime
from pathlib import Path

import run_cooperative_two_pulse_trial_v422 as c
import validar_missao_prolongada_v422 as d
from src.navigation.physical_feedback_v421 import verify_stationary

SIM = 'exp64d_extended_simulated_20261212_135036_494332/summary.json'
SIM_SHA = '308255d25fff9577e82a77ca75664d3858eda5e8c46357cada478bdf3c37b08f'
YOLO = 'exp64d_scene_20261212_131203_244505/yolo_m4_20261212_131555_489045/yolo_m4.json'
YOLO_SHA = '22151f9ea6ada73b417a7d544f9e66e2ff677b356efe49e94681b4217bc71998'
LIMIT = 5
RIDS = ('0', '1')


def main():
    hashes = {**d.HASHES,
              'scripts/validar_missao_prolongada_v422.py': '0c69446e16653f06c753bd3f31e4240a4512ed44b45aced9591b00f65160aa81',
              'scripts/producer_m4_extended_v422.py': '42d967d0a15853893ce41da059d3fe81211cf525e5e4c7a4009cde268f5648cd'}
    for name, sha in hashes.items():
        c.require(c.digest(c.ROOT/name) == sha, 'SOURCE_CHANGED:'+name)
    ipc,g,sup,targets,observed,bodies,motion,sources = c.prepare()
    sim = ipc.verified(c.EVIDENCE/SIM,SIM_SHA)
    physical = ipc.verified(c.EVIDENCE/d.C_REPORT,d.C_SHA)
    flat = ipc.verified(c.EVIDENCE/d.FLAT_REPORT,d.FLAT_SHA)
    yolo = ipc.verified(c.EVIDENCE/YOLO,YOLO_SHA)
    c.require(sim['result']=='PASS' and sim['cleanup_completed'] is True and sim['actual_robots_stationary'] is True and sim['physical_commands_sent']==0 and sim['completed_frames']==34 and sim['budget']['completed']=={'0':5,'1':5}, 'INVALID_SIMULATION')
    c.require(physical['result']=='PASS' and physical['cleanup_completed'] is True and physical['completed_pulses']=={'0':2,'1':2},'INVALID_PHYSICAL_BASELINE')
    c.require(flat['summary']['unique_detections']==5 and flat['navigation_authorized'] is False,'INVALID_FLAT_BASELINE')
    c.require(yolo['target_summary']['bottle']['samples']==5 and yolo['physical_commands_sent']==0,'INVALID_YOLO_BASELINE')
    planner = d.FlatScenePlanner(sup,g.predict,motion,bodies,targets,observed,flat['summary']['mean_center_cm'])
    current = copy.deepcopy(planner.scenes['MEASURED'])
    current['coca_cola']['measured_center_cm'] = yolo['target_summary']['bottle']['mean_contact_xy_cm']
    planner.scenes['OBSERVED_CURRENT_M4'] = current
    c.require(input('Both motor powers physically disabled; no motion server; cup removed, flat marker secured, Coca-Cola and camera geometry checked, arena clear. Type READY: ')=='READY','OPERATOR_CONFIRMATION_REQUIRED')
    folder = c.EVIDENCE/('exp64d_preflight_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    folder.mkdir(mode=0o700)
    report = dict(experiment='EXP64D_THREE_SCENE_PREFLIGHT',result='FAIL',error=None,script_sha256=c.digest(Path(__file__)),sources={**sources,**hashes},simulation_sha256=SIM_SHA,physical_baseline_sha256=d.C_SHA,flat_target_sha256=d.FLAT_SHA,yolo_sha256=YOLO_SHA,scene_centers={n:o['coca_cola']['measured_center_cm'] for n,o in planner.scenes.items()},goal_center_cm=list(planner.center),rows=[],predicted_actions=[],physical_commands_sent=0,navigation_authorized=False,mission_goal_verified=False,objects_live_redetected=False,cleanup_completed=False)
    cam = d.IterativeCamera(ipc,folder,44,report)
    try:
        cam.start()
        a = cam.read(c.clock())
        b = cam.read(a['sensor_timestamp_ns']+c.PAIR_NS)
        verify_stationary(a,b)
        for row in (a,b):
            verify_stationary(physical['rows'][-1],row)
            planner.validate_scene(row['robots'])
        report['initial_observation'] = b
        poses = copy.deepcopy(b['robots'])
        counts = dict.fromkeys(RIDS,0)
        blocked = {}
        initial = {r:planner.distance(r,poses[r]) for r in RIDS}
        for cycle in range(1,LIMIT+1):
            for rid in RIDS:
                if rid in blocked: continue
                if rid=='1' and planner.distance(rid,poses[rid])<=2:
                    blocked[rid]='ESTIMATED_GOAL_REGION'; continue
                decision = planner.decide(rid,poses)
                report['predicted_actions'].append(dict(cycle=cycle,robot_id=rid,decision=decision))
                if decision['action']=='STOP':
                    blocked[rid]=decision['reason']; print('STOP:',rid,blocked[rid],flush=True); continue
                c.require(decision['candidate_accepted'] is True and decision['conservative_pass'] is True and decision['physical_motion_authorized'] is False and decision['navigation_authorized'] is False,'INVALID_DECISION')
                c.require(set(decision['evaluations'])==set(planner.scenes),'MISSING_SCENE')
                poses[rid].update(decision['predicted_pose'])
                planner.validate_scene(poses)
                counts[rid]+=1
                print('PREDICTED:',cycle,rid,'MARGIN:',decision['conservative_margin_cm'],flush=True)
        report.update(predicted_counts=counts,predicted_blocked=blocked,initial_distances_cm=initial,final_distances_cm={r:planner.distance(r,poses[r]) for r in RIDS},final_synthetic_poses=poses)
        final = cam.read(c.clock())
        verify_stationary(a,final)
        planner.validate_scene(final['robots'])
        report['final_observation']=final
        cam.finish()
        c.require(counts=={'0':5,'1':5},'FIVE_CYCLE_PROGRESSION_NOT_DEMONSTRATED')
        report['result']='PASS'
    except (Exception,KeyboardInterrupt) as exc:
        report['error']=repr(exc)
        print('ABORT:',report['error'],flush=True)
    finally:
        try:
            cam.close()
            report['cleanup_completed']=True
        except Exception as exc:
            report['result']='FAIL'; report['cleanup_error']=repr(exc)
        report['completed_frames']=cam.i
        out=folder/'summary.json'
        ipc.publish(out,report)
        print(json.dumps({k:v for k,v in report.items() if k not in ('rows','startup','sources','predicted_actions','initial_observation','final_observation')},indent=2))
        print('REPORT:',out,'\nSHA256:',c.digest(out),flush=True)
    return int(report['result']!='PASS')


if __name__=='__main__':
    raise SystemExit(main())

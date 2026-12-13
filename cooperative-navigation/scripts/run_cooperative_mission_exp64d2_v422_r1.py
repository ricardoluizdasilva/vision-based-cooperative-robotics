"""EXP64D2 validation coordinator: offline and camera-only preflight.
No physical mode, no transport or actuator connections.
"""
import argparse
import copy
import json
import os
import subprocess
from datetime import datetime
from pathlib import Path
from contextlib import ExitStack
import run_cooperative_two_pulse_trial_v422 as c
import validar_missao_prolongada_v422 as extended
import preflight_exp64d_v422 as p
from run_cooperative_mission_exp64d_v422_r1 import TrialCamera as OriginalCamera
from src.navigation.mission_planner_continuation_v422 import ContinuationPlanner, SCALES
from src.navigation.physical_feedback_v421 import verify_stationary

PRELIMINARY = 'exp64d_preflight_20261212_135458_637944/summary.json'
PRELIMINARY_SHA = 'ef828b7eb764b032997aec7ad4f2d111bac2c2abeb2c5d9649c9bec7a9d5bbe9'
EXPECTED_COUNTS = {'0':5,'1':5} # historical reports only
BASELINE = 'exp64d_bounded_execute_20261212_201902_468456/summary.json'
BASELINE_SHA = '8b9eb989f8e8e374c1f0c738e894d30c984180a7edafc9fe32d994b012d1b605'
LIMIT = 10
FRAME_BUDGET = 84
RIDS = ('0','1')
require = c.require
clock = c.clock

class TrialCamera(OriginalCamera):
    def start(self):
        env = os.environ.copy()
        env['PYTHONPATH'] = str(c.ROOT)+':'+str(c.ROOT/'scripts')
        env.pop('PYTHONHOME', None)
        env.pop('LD_LIBRARY_PATH', None)
        self.child = subprocess.Popen([
            '/usr/bin/python3', str(c.ROOT/'scripts/producer_m4_continuation_v422.py'),
            '--folder', str(self.folder), '--frames', str(self.count),
        ], cwd=c.ROOT, env=env)
        start = self.ipc.await_file(self.folder/'startup.json', self.child, 30)
        require(start['session']==self.folder.name and start['navigation_authorized'] is False, 'INVALID_STARTUP')
        self.report['startup'] = start
        print('M4 READY', flush=True)

    def finish(self):
        if self.i == self.count:
            c.CameraSession.finish(self)
        else:
            super().finish()


def simulate(planner, initial, endpoint):
    poses = copy.deepcopy(initial)
    counts = dict.fromkeys(RIDS,0)
    blocked = {}
    actions = []
    planner.validate_scene(poses)
    for cycle in range(1,LIMIT+1):
        for rid in RIDS:
            if rid in blocked: continue
            if rid=='1' and planner.distance(rid,poses[rid])<=2:
                blocked[rid]='ESTIMATED_GOAL_REGION'; continue
            decision=planner.decide(rid,poses)
            if decision['action']=='STOP':
                blocked[rid]=decision['reason']; continue
            require(decision['candidate_accepted'] is True and decision['conservative_pass'] is True and decision['physical_motion_authorized'] is False and decision['navigation_authorized'] is False,'INVALID_DECISION')
            require(set(decision['evaluations'])==set(decision['amplified_evaluations'])==set(planner.scenes),'MISSING_SCENE')
            poses[rid].update(decision[endpoint]); planner.validate_scene(poses)
            counts[rid]+=1
            actions.append(dict(cycle=cycle,robot_id=rid,decision=decision))
            print('PREDICTED:',endpoint,cycle,rid,'MARGIN:',decision['conservative_margin_cm'],flush=True)
    return dict(counts=counts,blocked=blocked,actions=actions,final_poses=poses,
                minimum_margin_cm=min((a['decision']['conservative_margin_cm'] for a in actions),default=None),
                final_distances_cm={r:planner.distance(r,poses[r]) for r in RIDS})


def run(args):
    hashes = {**extended.HASHES,
              'scripts/validar_missao_prolongada_v422.py':'0c69446e16653f06c753bd3f31e4240a4512ed44b45aced9591b00f65160aa81',
              'scripts/producer_m4_extended_v422.py':'42d967d0a15853893ce41da059d3fe81211cf525e5e4c7a4009cde268f5648cd',
              'scripts/preflight_exp64d_v422.py':'0cb97ca83653f36d94b2136512ef96fefbfbd5a838f2be10b5ae6958f5662ba6',
              'scripts/run_cooperative_mission_v422.py':'47f69ed28da8a29b7afa1bd4303b2c1749850234809cf3bb924163abcbe57c51'}
    hashes.update({
        'scripts/run_cooperative_mission_exp64d_v422_r1.py': '783a6af15bd3dff987f56dadc499321ef4e7d54678b64d95f246419e72f17dbb',
        'scripts/producer_m4_continuation_v422.py': '7bc5b1167c8df171991e6f39119ba441a473fd67e51be58bf968b7f34def9f17',
        'src/navigation/mission_planner_continuation_v422.py': '40af2ab905e1268315e31d4d4123ab3cb4415ffc5fa711c9227008ed56c6b5a2',
    })
    for name,sha in hashes.items(): require(c.digest(c.ROOT/name)==sha,'SOURCE_CHANGED:'+name)
    ipc,g,sup,targets,observed,bodies,motion,sources = c.prepare()
    sources.update(hashes)
    sim = ipc.verified(c.EVIDENCE/p.SIM,p.SIM_SHA)
    physical = ipc.verified(c.EVIDENCE/extended.C_REPORT,extended.C_SHA)
    flat = ipc.verified(c.EVIDENCE/extended.FLAT_REPORT,extended.FLAT_SHA)
    yolo = ipc.verified(c.EVIDENCE/p.YOLO,p.YOLO_SHA)
    preliminary = ipc.verified(c.EVIDENCE/PRELIMINARY,PRELIMINARY_SHA)
    require(sim['result']=='PASS' and sim['cleanup_completed'] is True and sim['actual_robots_stationary'] is True and sim['physical_commands_sent']==0 and sim['completed_frames']==34 and sim['budget']['completed']==EXPECTED_COUNTS and sim['complete_response']['simulated'] is True and sim['complete_response']['trial_completed'] is True,'INVALID_SIMULATION')
    require(physical['result']=='PASS' and physical['cleanup_completed'] is True and physical['completed_pulses']=={'0':2,'1':2},'INVALID_PHYSICAL_BASELINE')
    require(flat['summary']['unique_detections']==5 and flat['navigation_authorized'] is False,'INVALID_FLAT_BASELINE')
    require(yolo['target_summary']['bottle']['samples']==5 and yolo['physical_commands_sent']==0,'INVALID_YOLO_BASELINE')
    planner = ContinuationPlanner(sup,g.predict,motion,bodies,targets,observed,flat['summary']['mean_center_cm'])
    current = copy.deepcopy(planner.scenes['MEASURED'])
    current['coca_cola']['measured_center_cm'] = yolo['target_summary']['bottle']['mean_contact_xy_cm']
    planner.scenes['OBSERVED_CURRENT_M4'] = current
    scene_centers = {n:o['coca_cola']['measured_center_cm'] for n,o in planner.scenes.items()}
    require(len(scene_centers)==3 and all(set(o)=={'coca_cola'} for o in planner.scenes.values()),'INVALID_SCENE_SET')
    require(preliminary['result']=='PASS' and preliminary['cleanup_completed'] is True and preliminary['physical_commands_sent']==0 and preliminary['navigation_authorized'] is False and preliminary['predicted_counts']==EXPECTED_COUNTS and preliminary['script_sha256']==hashes['scripts/preflight_exp64d_v422.py'] and preliminary['simulation_sha256']==p.SIM_SHA and preliminary['physical_baseline_sha256']==extended.C_SHA and preliminary['flat_target_sha256']==extended.FLAT_SHA and preliminary['yolo_sha256']==p.YOLO_SHA and preliminary['scene_centers']==scene_centers and preliminary['goal_center_cm']==list(planner.center),'INVALID_PRELIMINARY')
    require(all(sources.get(k)==v for k,v in preliminary['sources'].items()),'PRELIMINARY_SOURCE_MISMATCH')
    previous=ipc.verified(c.EVIDENCE/BASELINE,BASELINE_SHA)
    require(previous['result']=='PASS' and previous['mode']=='EXECUTE' and previous['cleanup_completed'] is True and previous['completed_pulses']==EXPECTED_COUNTS and previous['physical_move_attempts']==EXPECTED_COUNTS and previous['budget']['pending'] is None and previous['budget']['fault'] is None and previous['budget']['completed']==EXPECTED_COUNTS and previous['remote_final']['trial_completed'] is True and previous['remote_final']['completed_pulses']==5 and previous['navigation_authorized'] is False and previous['mission_goal_verified'] is False,'INVALID_CONTINUATION_BASELINE')
    require(previous['script_sha256']==hashes['scripts/run_cooperative_mission_exp64d_v422_r1.py'] and all(sources.get(k)==v for k,v in previous['sources'].items()),'BASELINE_SOURCE_MISMATCH')
    require(previous['scene_centers']==scene_centers and previous['goal_center_cm']==list(planner.center),'BASELINE_SCENE_MISMATCH')
    historical=previous['final_observation']
    require(historical==previous['rows'][-1] and historical['frame_id']==41 and historical['feedback_checks_pass'] is True,'INVALID_FINAL_OBSERVATION')
    if args.preflight:
        require(input('Both motor powers physically disabled; no motion server; unchanged scene and fixed flat marker checked. Type READY: ')=='READY','OPERATOR_CONFIRMATION_DENIED')
    folder=c.EVIDENCE/('exp64d2_'+('preflight' if args.preflight else 'offline')+'_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    folder.mkdir(mode=0o700)
    report=dict(experiment='EXP64D2_VALIDATION_ONLY',mode='PREFLIGHT' if args.preflight else 'OFFLINE',result='FAIL',error=None,script_sha256=c.digest(Path(__file__)),sources=sources,baseline_sha256=BASELINE_SHA,scene_centers=scene_centers,goal_center_cm=list(planner.center),scales=SCALES,rows=[],physical_commands_sent=0,navigation_authorized=False,mission_goal_verified=False,cleanup_completed=False)
    cam=None
    try:
        with ExitStack() as stack:
            initial=historical
            if args.preflight:
                cam=TrialCamera(ipc,folder,FRAME_BUDGET,report)
                stack.callback(cam.close); cam.start()
                a=cam.read(clock()); initial=cam.read(a['sensor_timestamp_ns']+c.PAIR_NS)
                verify_stationary(a,initial)
                for row in (a,initial):
                    verify_stationary(historical,row); planner.validate_scene(row['robots'])
            report['initial_observation']=initial
            report['cases']={}
            for endpoint in ('predicted_pose','amplified_pose'):
                report['cases'][endpoint]=simulate(planner,initial['robots'],endpoint)
            if cam is not None:
                final=cam.read(clock()); verify_stationary(initial,final); verify_stationary(historical,final)
                planner.validate_scene(final['robots']); report['final_observation']=final; cam.finish()
        report['cleanup_completed']=True
        require(all(v['counts']=={'0':LIMIT,'1':LIMIT} for v in report['cases'].values()),'FULL_PROGRESSION_NOT_DEMONSTRATED')
        report['result']='PASS'
    except (Exception,KeyboardInterrupt) as exc:
        report['error']=repr(exc); print('ABORT:',report['error'],flush=True)
    finally:
        report['completed_frames']=cam.i if cam is not None else 0
        out=folder/'summary.json'; ipc.publish(out,report)
        print(json.dumps({k:v for k,v in report.items() if k not in ('rows','startup','sources','cases','initial_observation','final_observation')},indent=2))
        for name,case in report.get('cases',{}).items():
            print('CASE:',name,json.dumps({k:v for k,v in case.items() if k not in ('actions','final_poses')}))
        print('REPORT:',out,'\nSHA256:',c.digest(out),flush=True)
    return int(report['result']!='PASS')

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    modes=parser.add_mutually_exclusive_group(required=True)
    modes.add_argument('--offline',action='store_true')
    modes.add_argument('--preflight',action='store_true')
    raise SystemExit(run(parser.parse_args()))

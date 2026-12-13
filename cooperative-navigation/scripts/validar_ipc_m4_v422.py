"""EXP63A: cross-interpreter camera/decision dry run; no motor or network access."""
import argparse
import copy
import json
import math
import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from datetime import datetime

from validar_politica_marcadores_v422 import evaluate_size, verified, digest, POLICY, POLICY_SHA
from validar_feedback_m4_session_v422 import ShadowFeedback, require
from validar_corredor_m4_cde_v422 import candidate_tests

ROOT = Path(__file__).resolve().parents[1]
LIMITS = {'0': 6.0, '1': 8.0}
RIDS = ('0', '1')
N = 20
FOLDER = ROOT/'evidencias/calibracao/v422/elevated_planes_revalidation/A01_20261211_224528_168845'
EVIDENCE = ROOT/'evidencias/seguranca/v422'
SOURCES = {
    'scripts/validar_feedback_m4_session_v422.py':'ae1c5abc870a622c1a5c1e8062eac12e46ced32fc22ef90bd56e1f2b51c6b346',
    'scripts/validar_corredor_m4_cde_v422.py':'28095ed0d1f9dc1b1106b4c0ab92936cd8b2426fa801922da8d64c20d13f702c',
    'scripts/validar_politica_marcadores_v422.py':'a7bd1129290d9e1d84fba75ba7fec590de8c91d6fc820240193b88259513be26',
    'scripts/observar_m4_v422.py':'19bead449c3416c8ff1562ef85952275fc6a60090f81e5a247cd2d05d0c08b6d',
    'scripts/recuperar_calibracao_v422.py':'b3786c1a32c8e04f8c47dc25457f5ee6c8058c9814134ae025be62c96dfbeeb5',
    'scripts/simular_exp61g_v422.py':'bd52e952ff19990e11ef22dfba2c08e74862c99353b4df94ba7c2ccf80048be0',
    'src/navigation/localization_v422.py':'41084fdea132151c16dd413922fe9cdc801d200ccaf6af894697180de9c2327e',
    'src/navigation/conservative_supervisor_v422.py':'91974e04ceefa58ea86c4c64d3b2786a2d4aadc3cc720904786830f489a0b7e6',
    'config/geometry_v422_100x130.json':'a9734fab4c98574344cc7c2e18d51826192f26d13bcef81048963598dd5215c5',
}


def clock():
    return time.clock_gettime_ns(time.CLOCK_BOOTTIME)


def publish(path, value):
    # Unique directory, one writer, never an operational-state pathname.
    tmp = path.with_suffix('.tmp')
    require(not path.exists(), 'DUPLICATE_PUBLICATION')
    with tmp.open('x') as f:
        json.dump(value, f, allow_nan=False, separators=(',', ':'))
    os.replace(tmp, path)


def await_file(path, child, timeout):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if path.exists():
            return json.loads(path.read_text())
        if child.poll() is not None:
            raise RuntimeError('PRODUCER_EXITED_BEFORE:'+path.name)
        time.sleep(.005)
    raise RuntimeError('IPC_TIMEOUT:'+path.name)


def self_test():
    candidate_tests(evaluate_size, LIMITS)
    with tempfile.TemporaryDirectory() as d:
        p = Path(d)/'frame.json'
        class Alive:
            def poll(self): return None
        class Dead:
            def poll(self): return 1
        publish(p, {'frame':1, 'navigation_authorized':False})
        require(await_file(p, Alive(), .05)['frame']==1, 'IPC_READ_FAILED')
        require(not p.with_suffix('.tmp').exists(), 'TEMP_REMAINS')
        for name, fn in [('DUPLICATE_PUBLICATION',lambda:publish(p,{})),
                         ('IPC_TIMEOUT',lambda:await_file(Path(d)/'missing.json',Alive(),.02)),
                         ('PRODUCER_EXITED',lambda:await_file(Path(d)/'missing.json',Dead(),.02))]:
            try: fn()
            except RuntimeError as e: require(str(e).startswith(name), 'WRONG_TEST_FAILURE')
            else: raise AssertionError(name)
    print('IPC CONTRACT TESTS: 4/4 PASS', flush=True)


def producer(folder):
    import numpy as np
    from picamera2 import Picamera2
    from observar_m4_v422 import detector, record_markers, estimate_frame, SIZE, CROP
    from recuperar_calibracao_v422 import recover
    from src.navigation.localization_v422 import FrozenLocalization
    loc = FrozenLocalization.load(ROOT)
    geo = json.loads((ROOT/'config/geometry_v422_100x130.json').read_text())
    world = np.array([geo['aruco']['fixed_markers'][str(i)][:2] for i in (10,11,12,13)], dtype=np.float32)
    camera = np.array([50,-45,105], dtype=float)
    gate = ShadowFeedback(evaluate_size, LIMITS)
    det = detector()
    cam = Picamera2(); started = False; last = -1
    def capture():
        nonlocal last
        req = cam.capture_request()
        try:
            md=req.get_metadata(); image=req.make_array('main').copy()
        finally: req.release()
        r=record_markers(image,md,det); ts=int(md['SensorTimestamp'])
        require(r['scaler_crop']==CROP and ts>last and 0<=clock()-ts<=500_000_000,'INVALID_CAPTURE')
        last=ts; r['sensor_timestamp_ns']=ts
        return r
    try:
        cam.configure(cam.create_video_configuration(main={'size':SIZE,'format':'RGB888'},controls={'FrameRate':10.0},queue=False))
        cam.start(); started=True; time.sleep(5)
        fit=[capture() for _ in range(5)]
        H,ref,quality=recover(fit,world)
        require(all(q['pass'] for q in quality),'RECOVERY_FIT_UNSTABLE')
        publish(folder/'startup.json', {'session':folder.name,'python':sys.version,'pid':os.getpid(),'fit':fit,'fit_quality':quality,'homography':H.tolist(),'reference_px':ref.tolist(),'navigation_authorized':False})
        for i in range(1,N+1):
            r=capture(); row=estimate_frame(r,loc,H,ref,camera)
            row.update(session=folder.name,frame_id=i,sensor_timestamp_ns=r['sensor_timestamp_ns'],localization_valid=False,navigation_authorized=False,physical_commands_sent=0)
            gate.read(row,clock())
            publish(folder/f'frame_{i:03}.json', {'record':r,'row':row,'published_ns':clock()})
            # Handshake for a diagnostic consumer only. Timeout on consumer loss.
            deadline=time.monotonic()+1.2
            while not (folder/f'ack_{i:03}.json').exists():
                require(time.monotonic()<deadline,'CONSUMER_ACK_TIMEOUT')
                time.sleep(.005)
            ack=json.loads((folder/f'ack_{i:03}.json').read_text())
            require(ack=={'frame_id':i,'session':folder.name,'diagnostic_only':True},'INVALID_DIAGNOSTIC_ACK')
    finally:
        try:
            if started: cam.stop()
        finally: cam.close()


def run():
    import simular_exp61g_v422 as g
    from src.navigation import conservative_supervisor_v422 as sup
    from src.navigation.physical_feedback_v421 import verify_stationary
    require(sys.version_info[:2]==(3,10),'RUN_FROM_CONDA_THYMIO')
    for name,sha in SOURCES.items(): require(digest(ROOT/name)==sha,'SOURCE_CHANGED:'+name)
    policy=verified(POLICY,POLICY_SHA)
    require(policy['navigation_authorized'] is False and {r:policy['robots'][r]['maximum_size_error_percent'] for r in RIDS}=={'0':5,'1':8},'POLICY_CHANGED')
    require(sup.ADDITIONAL_MARGIN_CM==3 and sup.POSITION_UNCERTAINTY_CM==5,'SAFETY_CONFIG_CHANGED')
    pre=verified(EVIDENCE/'first_pulse_preflight_20261212_002213_146968.json','33d65d88a0260e6f73a766bb7dacdfe84ef8030d1cacb064b8bcc93b05eb6253')
    require(pre['accepted_evaluations']==20 and pre['navigation_authorized'] is False,'PRECHECK_INVALID')
    corridor=verified(EVIDENCE/'corridor_m4_candidate_6_8_20261212_001553_019166.json','3d13f2c96a9f28e76121862c7563b04421a9e38c06f325395f23acc79204247f')
    require(corridor['all_sampled_points_pass'] is True and corridor['navigation_authorized'] is False,'CORRIDOR_INVALID')
    baseline=verified(EVIDENCE/'feedback_m4_session_20261211_235716_080265.json','de0768529ff0120857764a8b3ff4f238f9ff6e825f3e4d528cf622dc82012d94')
    for name,sha in baseline['sources'].items(): require(digest(ROOT/name)==sha,'BASE_SOURCE_CHANGED:'+name)
    m=verified(FOLDER/'measured_scene_simulation_20261211_232517_191052.json','1a94bf48227d1b83bb3df2d1956701f3b69ced5d3746123a2961e712d57708a2')
    s=verified(FOLDER/'reviewed_scene_20261211_231013_800144.json','a2734db0684bb0523bb8ac7edb78007d526fe1f564b8b015b9332e0195dd8a90')
    targets=m['physical_target_centers']; observed=copy.deepcopy(targets)
    for label,name in [('bottle','coca_cola'),('cup','cup')]: observed[name]['measured_center_cm']=s['target_summary'][label]['mean_contact_xy_cm']
    cfg=g.load(g.CONFIG)
    bodies={r:g.Footprint(*(cfg['robots'][r][k] for k in ('front_cm','rear_cm','left_cm','right_cm'))) for r in RIDS}
    motion={r:g.ExperimentalMotionModel(str(ROOT/g.MOTION[r])) for r in RIDS}
    station=next(x for x in corridor['stations'] if x['name']=='E_RETURN')
    measured=station['operator_measured_xy_cm']
    require(input('Motor power physically disabled; robots still at E; fixed markers, camera, objects checked. Type READY: ')=='READY','CONFIRMATION_REQUIRED')
    stamp=datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    folder=EVIDENCE/f'exp63a_ipc_{stamp}';folder.mkdir(mode=0o700)
    gate=ShadowFeedback(evaluate_size,LIMITS); rows=[]; previous=None; startup=None; error=None; child=None
    try:
        env=os.environ.copy(); env['PYTHONPATH']=str(ROOT)+':'+str(ROOT/'scripts')
        env.pop('PYTHONHOME',None); env.pop('LD_LIBRARY_PATH',None)
        child=subprocess.Popen(['/usr/bin/python3',str(Path(__file__).resolve()),'--producer',str(folder)],cwd=ROOT,env=env)
        startup=await_file(folder/'startup.json',child,30)
        require(startup['session']==folder.name and startup['navigation_authorized'] is False,'STARTUP_BINDING')
        print('IPC STARTUP: PASS | PRODUCER:',startup['python'].split()[0], '| CONSUMER:',sys.version.split()[0],flush=True)
        for i in range(1,N+1):
            packet=await_file(folder/f'frame_{i:03}.json',child,1.2)
            now=clock(); raw=packet['row']; require(raw['session']==folder.name and raw['frame_id']==i,'IPC_BINDING_INVALID')
            require(raw['sensor_timestamp_ns']<=packet['published_ns']<=now,'INVALID_PUBLICATION_TIME')
            row=gate.read(raw,now)
            entry={'feedback':row,'ipc_delay_ms':(now-packet['published_ns'])/1e6,'decisions':[]}; rows.append(entry)
            require(all(math.dist(measured[r],(row['robots'][r]['x_cm'],row['robots'][r]['y_cm']))<=2 and 85<=row['robots'][r]['robot_heading_deg']<=95 for r in RIDS),'INITIAL_REGION_INVALID')
            if previous is not None:
                require(row['sensor_timestamp_ns']-previous['sensor_timestamp_ns']>=100_000_000,'PAIR_INTERVAL_TOO_SHORT')
                verify_stationary(previous,row)
            entry['stationary_pair_pass']=previous is not None; previous=row
            for name,objects in [('MEASURED',targets),('OBSERVED',observed)]:
                static=sup.evaluate_static(row['robots'],bodies,objects)
                require(static['conservative_pass'] is True,'STATIC_REJECTED:'+name)
                for r in RIDS:
                    decision={'robot_id':r,'action':'FORWARD','candidate_accepted':True,'predicted_pose':g.predict(motion[r],row['robots'][r]),'physical_motion_authorized':False}
                    result=sup.evaluate_candidate(r,row['robots'],decision,bodies,objects)
                    entry['decisions'].append({'robot_id':r,'scene':name,'result':result})
                    require(result['physical_motion_authorized'] is False and result['candidate_accepted'] is True,'CANDIDATE_REJECTED:'+r+':'+name)
            age=(clock()-row['sensor_timestamp_ns'])/1e6
            entry['age_after_decisions_ms']=age
            require(0<=age<=500,'STALE_AFTER_DECISIONS')
            publish(folder/f'ack_{i:03}.json',{'frame_id':i,'session':folder.name,'diagnostic_only':True})
            print('FRAME:',i,'| READ AGE MS:',round(row['sensor_age_ms'],1),'| DECISION AGE MS:',round(age,1),'| IPC MS:',round(entry['ipc_delay_ms'],2),'| CANDIDATES: 4/4',flush=True)
        require(child.wait(timeout=5)==0,'PRODUCER_FAILED')
    except (Exception,KeyboardInterrupt) as e:
        error=repr(e); print('ABORT:',error,flush=True)
    finally:
        if child is not None and child.poll() is None:
            child.terminate()
            try: child.wait(timeout=5)
            except subprocess.TimeoutExpired: child.kill();child.wait()
    result={'experiment':'EXP63A_CROSS_INTERPRETER_DRY_RUN','producer':startup,'consumer_python':sys.version,'sources':SOURCES,'policy_candidate':LIMITS,'rows':rows,'error':error,'frames_complete':sum('age_after_decisions_ms' in r and r['age_after_decisions_ms']<=500 for r in rows),'decisions_accepted':sum(d['result']['candidate_accepted'] is True for r in rows for d in r['decisions']),'max_decision_age_ms':max((r['age_after_decisions_ms'] for r in rows if 'age_after_decisions_ms' in r),default=None),'result':'PASS' if error is None and len(rows)==N else 'FAIL','physical_stopping_bound_certified':False,'continuous_corridor_validated':False,'operational_state_published':False,'physical_commands_sent':0,'navigation_authorized':False}
    out=folder/'summary.json';publish(out,result)
    print('SUMMARY:',json.dumps({k:v for k,v in result.items() if k not in ('rows','producer','sources')},indent=2));print('REPORT:',out,'\nSHA256:',digest(out))
    return 0 if result['result']=='PASS' else 1


def main():
    p=argparse.ArgumentParser();p.add_argument('--self-test',action='store_true');p.add_argument('--producer',type=Path);a=p.parse_args()
    if a.producer is not None:
        require(a.producer.resolve().parent==EVIDENCE.resolve() and a.producer.name.startswith('exp63a_ipc_'),'INVALID_DIAGNOSTIC_DIRECTORY')
        producer(a.producer);return 0
    self_test()
    return 0 if a.self_test else run()

if __name__=='__main__': raise SystemExit(main())

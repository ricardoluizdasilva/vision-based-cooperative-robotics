#!/usr/bin/env python3
"""Stationary diagnostic of R1 startup. No movement commands, no timeout changes."""
import argparse
import hashlib
import json
import time
import threading
import traceback
from contextlib import ExitStack
from pathlib import Path
from types import SimpleNamespace
from datetime import datetime

R1_SHA = '7d4b4c2c4988e0ca0dcafac3c2714bc34461b1f30b67abb36926ec4b70d96989'
ROOT = Path(__file__).resolve().parents[1]
EVIDENCE = ROOT / 'evidencias/seguranca/v422'

def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)

def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()

class Trace:
    def __init__(self):
        self.events = []
        self.lock = threading.Lock()
    def run(self, label, fn, *args, **kwargs):
        t = time.monotonic_ns()
        print('BEGIN:', label, flush=True)
        try:
            value = fn(*args, **kwargs)
        except BaseException as e:
            self.record(label, t, repr(e))
            raise
        self.record(label, t, None)
        return value
    def record(self, label, t, error):
        row = dict(stage=label, elapsed_ms=round((time.monotonic_ns()-t)/1e6,3), error=error)
        with self.lock:
            self.events.append(row)
            print('TRACE:', json.dumps(row), flush=True)

def stationary_transport(base, trace):
    class StationaryTransport(base):
        def send(self, command, **payload):
            require(command in ('HEARTBEAT','STOP'), 'MOTION_COMMAND_FORBIDDEN:'+str(command))
            return trace.run('TCP:'+command, super().send, command, **payload)
    return StationaryTransport

def deny_motion(*args, **kwargs):
    raise RuntimeError('LOCAL_MOTION_FORBIDDEN')

def check():
    class Fake:
        def send(self, command, **kw):
            return command
    tr = Trace(); t = stationary_transport(Fake,tr)()
    assert t.send('HEARTBEAT') == 'HEARTBEAT'
    assert t.send('STOP') == 'STOP'
    for cmd in ('ACTION','CHALLENGE','VERIFY','COMPLETE'):
        try: t.send(cmd)
        except RuntimeError as e: assert 'MOTION_COMMAND_FORBIDDEN' in str(e)
        else: raise AssertionError(cmd)
    try: deny_motion()
    except RuntimeError: pass
    else: raise AssertionError('motion allowed')
    try: tr.run('synthetic timeout', lambda: (_ for _ in ()).throw(TimeoutError('timed out')))
    except TimeoutError: assert tr.events[-1]['error'] is not None
    else: raise AssertionError('timeout suppressed')
    print('STARTUP DIAGNOSTIC CHECK: 8/8 PASS (synthetic only)', flush=True)

def run(a):
    import run_exp66v_r1_coordinator_v422 as r1
    import run_exp66s_coordinator_v422 as s
    import thymio_persistent_exp66s as persistent
    from src.navigation.physical_feedback_exp65f_v422 import verify_post_stop_stability
    from src.execution.cooperative_mission_transport_v421 import CooperativeTransport
    from src.execution.thymio_cooperative_telemetry_v421 import CooperativeTelemetryCapture
    from scripts.run_cooperative_physical_trial_v421 import thymio_stopped
    require(digest(r1.__file__)==R1_SHA,'R1_BASELINE_CHANGED')
    u,r3,scene,planner,base,model,sup,s0,scales,action = r1.load_context(a)
    review=r1.verified(a.review_report,a.review_sha256)
    require(review['experiment']=='EXP66V_R1_DUAL_GATE_PREVIEW' and review['result']=='PREVIEW_BOTH_ADMISSIBLE' and review['source_sha256']==a.sha256 and review['script_sha256']==R1_SHA and review['catalog_sha256']==scene['catalog_sha256'],'PREVIEW_MISMATCH')
    require(digest(review['review']['path'])==review['review']['sha256'],'REVIEW_IMAGE_CHANGED')
    s.verify_sources(); bench=s.validate_bench(a.bench_report,a.bench_sha256)
    p=r3.prepare_live(planner,base); c=p['c']; ipc=p['ipc']
    acq=u.load(a.session/'acquisition.json'); stamp=acq['frames'][-1]['row']['sensor_timestamp_ns']
    require(0<=c.clock()-stamp<=900_000_000_000,'PREFLIGHT_TOO_OLD_OR_WRONG_BOOT')
    print('NO MOTION DIAGNOSTIC. Both robots stationary, motor supplies disabled where possible, no competing controllers, level contained arena clear of people and animals, immediate independent motor cutoffs, charging cables disconnected, battery protection checked. Do not bypass initialization or any stop check. Camera, objects and robot positions unchanged; review all five images and unresolved detections. No retries.',flush=True)
    require(input('Type STATIONARY DIAGNOSTIC: ')=='STATIONARY DIAGNOSTIC','CANCELLED')
    folder=EVIDENCE/('exp64_exp66v_startup_diagnostic_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'));folder.mkdir(mode=0o700)
    trace=Trace(); report=dict(experiment='EXP66V_R1_STATIONARY_STARTUP_DIAGNOSTIC',result='FAIL',error=None,traceback=None,source_sha256=a.sha256,review_sha256=a.review_sha256,bench_sha256=a.bench_sha256,r1_sha256=R1_SHA,rows=[],trace=trace.events,physical_commands_sent=0,navigation_authorized=False,cleanup_completed=False)
    cam=r3.camera_class(p)(ipc,folder,44,report)
    transport=stationary_transport(CooperativeTransport,trace)(port=r3.PORT)
    adapter=persistent.make_adapter(bench); capture=CooperativeTelemetryCapture()
    try:
        with ExitStack() as stack:
            stack.callback(trace.run,'CAMERA_CLOSE',cam.close)
            trace.run('CAMERA_START',cam.start)
            stack.callback(trace.run,'TELEMETRY_CLOSE',capture.close)
            trace.run('TELEMETRY_INSTALL',capture.install)
            stack.callback(trace.run,'THYMIO_CLOSE',adapter.close)
            status=trace.run('THYMIO_CONNECT',adapter.connect)
            adapter.controller.impulso=deny_motion
            trace.run('TELEMETRY_BIND',capture.bind_controller,adapter.controller)
            require(adapter.controller.firmware_source_sha==bench['firmware_source_sha'] and status['stopped'] is True and status['executor_loaded'] is True,'THYMIO_INITIAL_STATE_INVALID')
            trace.run('THYMIO_INITIAL_STOP',thymio_stopped,adapter,capture)
            require(input('Pi4 EXP66L maximum 1 ready; type CONNECT DIAGNOSTIC: ')=='CONNECT DIAGNOSTIC','CONNECT_CANCELLED')
            stack.callback(trace.run,'TCP_CLOSE',transport.close)
            deadline=c.clock()+175_000_000_000
            trace.run('TCP_CONNECT',transport.connect)
            with transport.lock: transport.stream=c.PhysicalStream(transport.stream)
            def health():
                transport.check_health();require(c.clock()<deadline,'MISSION_TIMEOUT')
            def both_stopped():
                health();res=transport.send('HEARTBEAT')
                require(res.get('experiment')==r3.EXPERIMENT and res.get('maximum_pulses')==1 and all(res.get(k) is True for k in ('healthy','disarmed','software_stopped')),'REMOTE_NOT_STOPPED')
                return trace.run('THYMIO_STOP_WITH_HEARTBEAT',thymio_stopped,adapter,capture)
            gate=SimpleNamespace(bodies=model.bodies,scenes=scene['scenes'])
            def read(cutoff):
                row=trace.run('CAMERA_READ',cam.read,cutoff,health)
                r3.static_r2(gate,row);require(sup.static(row['robots'])[0],'STAGING_STATIC_REJECTED')
                return row
            def pair(cutoff):
                x=read(cutoff);y=read(x['sensor_timestamp_ns']+c.PAIR_NS)
                verify_post_stop_stability(x,y);return x,y
            trace.run('FIRST_BOTH_STOPPED',both_stopped)
            _,previous=trace.run('FIRST_CAMERA_PAIR',pair,c.clock())
            require(r1.pose_close(scene['poses'],previous['robots']),'POSE_CHANGED_AFTER_PREFLIGHT')
            report['initial_observation']=previous
            for i in range(2):
                trace.run('BOTH_STOPPED_'+str(i+1),both_stopped)
                x,y=trace.run('CAMERA_PAIR_'+str(i+1),pair,c.clock())
                verify_post_stop_stability(previous,x); previous=y
            report['final_observation']=previous
            trace.run('FINAL_BOTH_STOPPED',both_stopped)
            require(transport.physical_attempts==0,'NONZERO_REMOTE_ATTEMPTS')
            trace.run('CAMERA_FINISH',cam.finish)
        report['cleanup_completed']=True
        require(transport.fault is None,'TRANSPORT_FAULT:'+str(transport.fault))
        report['result']='STATIONARY_INTEGRATION_PASS'
    except BaseException as e:
        report['error']=repr(e);report['traceback']=traceback.format_exc()
        print(report['traceback'],flush=True)
        print('CUT BOTH MOTOR POWERS; VERIFY STOP; NO AUTOMATIC RETRY',flush=True)
    finally:
        report['transport_fault']=transport.fault
        report['remote_attempts']=transport.physical_attempts
        path=folder/'summary.json';path.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
        print('RESULT:',report['result'],'ERROR:',report['error'],'REPORT:',path,'SHA256:',digest(path),flush=True)
    return int(report['result']!='STATIONARY_INTEGRATION_PASS')

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    m=ap.add_mutually_exclusive_group(required=True);m.add_argument('--check',action='store_true');m.add_argument('--diagnose',action='store_true')
    for key in ('session','review-report','bench-report'):ap.add_argument('--'+key,type=Path)
    for key in ('sha256','review-sha256','bench-sha256'):ap.add_argument('--'+key)
    a=ap.parse_args()
    if a.check:check();return 0
    require(all((a.session,a.sha256,a.review_report,a.review_sha256,a.bench_report,a.bench_sha256)),'EVIDENCE_REQUIRED')
    return run(a)

if __name__=='__main__':raise SystemExit(main())

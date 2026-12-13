"""Validate candidate firmware on stable stand, wheels suspended. No arena motion."""
import argparse
import json
import time
from contextlib import ExitStack
from datetime import datetime
from pathlib import Path
import thymio_persistent_exp66s as s

ROOT=Path(__file__).resolve().parents[1]
EVIDENCE=ROOT/'evidencias/seguranca/v422'


def main():
    p=argparse.ArgumentParser(description=__doc__)
    modes=p.add_mutually_exclusive_group(required=True)
    modes.add_argument('--check',action='store_true');modes.add_argument('--bench',action='store_true')
    a=p.parse_args();s.self_test()
    if a.check:return 0
    from src.execution.thymio_cooperative_telemetry_v421 import CooperativeTelemetryCapture
    from scripts.run_cooperative_physical_trial_v421 import thymio_stopped
    s.require(input('Stable stand, both wheels fully suspended, no other controllers, immediate motor cutoff, operator present. Type BENCH: ')=='BENCH','CANCELLED')
    f=EVIDENCE/('exp66s_bench_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'));f.mkdir(parents=True,exist_ok=False)
    r=dict(experiment='EXP66S_SUSPENDED_BENCH',result='FAIL',error=None,cleanup_completed=False,navigation_authorized=False,arena_motion=False,attempts=0,proofs=[],controller_sha256=s.digest(s.__file__),script_sha256=s.digest(__file__))
    try:
        with ExitStack() as stack:
            cap=CooperativeTelemetryCapture();stack.callback(cap.close);cap.install()
            adapter=s.make_adapter();stack.callback(adapter.close);adapter.connect();ctrl=adapter.controller;cap.bind_controller(ctrl)
            r.update(node_id=ctrl.node_id,device_uuid=ctrl.device_uuid,legacy_sources=ctrl.legacy_sources,firmware_source_sha=ctrl.firmware_source_sha,firmware_candidate_sha=ctrl.firmware_candidate_sha)
            thymio_stopped(adapter,cap)
            for i in range(3):
                thymio_stopped(adapter,cap);r['attempts']+=1
                proof=ctrl.impulso(100,100,.5,deadline=time.monotonic()+.5)
                thymio_stopped(adapter,cap);r['proofs'].append(proof)
                print('BENCH VERIFIED:',i+1,'/ 3',flush=True)
        r.update(result='PASS',cleanup_completed=True)
    except BaseException as exc:
        r['error']=repr(exc);print('CUT POWER; VERIFY STOP; NO RETRY',flush=True)
    path=f/'summary.json';path.write_text(json.dumps(r,indent=2));print('RESULT:',r['result'],'ERROR:',r['error'],'ATTEMPTS:',r['attempts'],'VERIFIED:',len(r['proofs']));print('REPORT:',path,'SHA256:',s.digest(path))
    return int(r['result']!='PASS')

if __name__=='__main__':raise SystemExit(main())

"""EXP63B: isolated, supervised single-pulse bench trial; not navigation."""
import argparse
import hashlib
import json
import time
from contextlib import ExitStack
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute', action='store_true')
    args = parser.parse_args()
    sources = [ROOT / p for p in (
        'src/execution/thymio_physical.py',
        'src/execution/thymio_cooperative_telemetry_v421.py',
        'scripts/run_cooperative_physical_trial_v421.py',
        'config/robots/motion_model_thymio_v409.json',
    )]
    hashes = {str(p.relative_to(ROOT)): digest(p) for p in sources}
    model = json.loads(sources[-1].read_text())['actions']['FORWARD']
    require((model['left_motor_target'], model['right_motor_target'], model['duration_ms']) == (100, 100, 500), 'MODEL_MISMATCH')
    print('EXP63B: ISOLATED THYMIO STOP TRIAL; NOT AUTONOMOUS NAVIGATION')
    print('SOURCE HASHES:', json.dumps(hashes, indent=2))
    print('FORWARD: 100 / 100; 500 ms; MAXIMUM ONE ATTEMPT')
    if not args.execute:
        print('READ-ONLY PREFLIGHT: PASS; NO HARDWARE IMPORTS OR CONNECTIONS')
        return 0
    print('Required: level floor or enclosed test area, physical containment,')
    print('Keyestudio motor power disconnected, no other motor controllers,')
    print('clear area, operator at immediate physical power cutoff, independent video/ruler ready.')
    require(input('Type SUPERVISED SINGLE THYMIO PULSE: ') == 'SUPERVISED SINGLE THYMIO PULSE', 'OPERATOR_CONFIRMATION_REQUIRED')
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    out = ROOT / 'evidencias/seguranca/v422' / f'exp63b_thymio_stop_{stamp}.json'
    report = {'experiment':'EXP63B_ISOLATED_THYMIO_STOP', 'sources':hashes,
              'attempts':0, 'movement':None, 'done_event':None,
              'stop_confirmation_boottime_ns':None, 'cleanup_completed':False,
              'telemetry_result':'FAIL', 'error':None,
              'independent_mechanical_stop_verified':False,
              'physical_stopping_bound_certified':False,
              'navigation_authorized':False}
    try:
        from src.execution.thymio_physical import ThymioPhysicalAdapter
        from src.execution.thymio_cooperative_telemetry_v421 import CooperativeTelemetryCapture
        from scripts.run_cooperative_physical_trial_v421 import thymio_stopped
        adapter = ThymioPhysicalAdapter()
        capture = CooperativeTelemetryCapture()
        with ExitStack() as cleanup:
            cleanup.callback(capture.close)
            capture.install()
            cleanup.callback(adapter.close)
            initial = adapter.connect()
            capture.bind_controller(adapter.controller)
            require(initial['stopped'] is True and initial['executor_loaded'] is True, 'INVALID_INITIAL_STATE')
            thymio_stopped(adapter, capture)
            report['initial_state'] = initial
            # No camera gate here: this is an isolated actuator characterization.
            # Deadline bounds dispatch of this one bench command only.
            report['attempts'] = 1
            movement = adapter.controller.impulso(100, 100, 0.5, deadline=time.monotonic() + 0.5)
            report['movement'] = movement
            require(movement['ack_received'] is True and movement['done_received'] is True, 'EXECUTION_UNCONFIRMED')
            report['done_event'] = capture.find_done(movement['sequence'])
            report['stop_confirmation_boottime_ns'] = thymio_stopped(adapter, capture)
            require(adapter.status()['stopped'] is True, 'STOP_UNCONFIRMED')
        report['cleanup_completed'] = True
        report['telemetry_result'] = 'PASS'
    except BaseException as exc:
        report['error'] = repr(exc)
        print('ABORT: CUT MOTOR POWER; VERIFY STOP; DO NOT RETRY', flush=True)
    finally:
        with out.open('x') as f:
            json.dump(report, f, indent=2, allow_nan=False)
            f.write('\n')
        print(json.dumps(report, indent=2))
        print('REPORT:', out)
        print('SHA256:', digest(out))
        print('CUT MOTOR POWER BEFORE MEASURING; NO AUTOMATIC RETRY')
    return 0 if report['telemetry_result'] == 'PASS' else 1


if __name__ == '__main__':
    raise SystemExit(main())

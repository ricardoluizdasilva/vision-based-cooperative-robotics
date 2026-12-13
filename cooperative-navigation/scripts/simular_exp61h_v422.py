"""EXP61H: offline fault injection on the existing coordinator and V422 supervisor.
No camera, hardware, sockets or physical executor. All clocks and faults are synthetic.
"""
import copy
import hashlib
import json
from contextlib import contextmanager
from datetime import datetime, timezone
from pathlib import Path

from src.navigation.cooperative_coordinator_v42105 import CooperativeCoordinator
from src.navigation.geometry_safety_v42105 import Footprint
import src.navigation.conservative_supervisor_v42105 as legacy
import src.navigation.conservative_supervisor_v422 as supervisor

ROOT = Path(__file__).resolve().parents[1]
EVIDENCE = ROOT / 'evidencias/seguranca/v422'
MARGINS_REPORT = EVIDENCE / 'exp61g_margins_20261211_004751_264103.json'
PREFLIGHT = EVIDENCE / 'preflight_20261211_002729_570621.json'
EXPECTED = {
    MARGINS_REPORT: 'e517ef79c14e6d2a2e63534e8765348ee361af85e9f7fa4ee9308fa59f742ad7',
    PREFLIGHT: '94079a153a2f5a277369c3104904a44d39ebfa4246b3bddc856f81bd01bbfbb7',
    ROOT / 'src/navigation/conservative_supervisor_v422.py': '91974e04ceefa58ea86c4c64d3b2786a2d4aadc3cc720904786830f489a0b7e6',
}


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


@contextmanager
def margin(value):
    old = (legacy.ADDITIONAL_MARGIN_CM, supervisor.ADDITIONAL_MARGIN_CM)
    require(old == (3.0, 3.0), 'BASELINE_MARGIN_CHANGED')
    try:
        legacy.ADDITIONAL_MARGIN_CM = value
        supervisor.ADDITIONAL_MARGIN_CM = value
        yield
    finally:
        legacy.ADDITIONAL_MARGIN_CM, supervisor.ADDITIONAL_MARGIN_CM = old


# Expected fault, number of simulated execution calls (not physical commands).
CASES = {
    'HEALTHY_STOP': (None, 0),
    'LINK_BEFORE_OBSERVATION': ('INJECTED_LINK_LOSS', 0),
    'LINK_BEFORE_EXECUTION': ('INJECTED_LINK_LOSS', 0),
    'LINK_AFTER_EXECUTION': ('INJECTED_LINK_LOSS', 1),
    'LOCALIZATION_INVALID_INITIAL': ('LOCALIZATION_INVALID', 0),
    'LOCALIZATION_LOST_AFTER_EXECUTION': ('LOCALIZATION_INVALID', 1),
    'MISSING_ROBOT': ('INVALID_ROBOT_SET', 0),
    'STALE_INITIAL': ('INJECTED_STALE_SENSOR', 0),
    'STALE_AFTER_EXECUTION': ('INJECTED_STALE_SENSOR', 1),
    'FRAME_REPEATED': ('FRAME_NOT_PROGRESSIVE', 1),
    'TIMESTAMP_REPEATED': ('SENSOR_NOT_PROGRESSIVE', 1),
    'SESSION_CHANGED': ('SESSION_CHANGED', 1),
    'MARKER_SIZE_LIMIT': ('INVALID_MARKER_GEOMETRY:1', 0),
    'NONFINITE_POSE': ('NONFINITE_OBSERVATION:0', 0),
    'UNEXPECTED_AUTHORIZATION': ('UNEXPECTED_AUTHORIZATION', 0),
    'EXECUTION_NOT_CONFIRMED': ('EXECUTION_NOT_CONFIRMED', 1),
    'EXECUTION_NOT_SIMULATED': ('SIMULATED_EXECUTION_REQUIRED', 1),
    'EXECUTION_EXCEPTION': ('INJECTED_EXECUTION_TIMEOUT', 1),
    'REJECT_UNSAFE_INITIAL_GEOMETRY': ('CURRENT_GEOMETRY_INVALID:0', 0),
}


def run_case(case, bodies, targets):
    poses = {
        '0': {'x_cm': 24.0, 'y_cm': 26.0, 'robot_heading_deg': 90.0,
              'marker_size_max_error_percent': 0.0},
        '1': {'x_cm': 72.0, 'y_cm': 38.0, 'robot_heading_deg': 90.0,
              'marker_size_max_error_percent': 0.0},
    }
    count = {'health': 0, 'observe': 0, 'execute': 0}
    events = []

    def health():
        count['health'] += 1
        events.append('HEALTH')
        if count['health'] == {
            'LINK_BEFORE_OBSERVATION': 1,
            'LINK_BEFORE_EXECUTION': 2,
            'LINK_AFTER_EXECUTION': 3,
        }.get(case, -1):
            raise RuntimeError('INJECTED_LINK_LOSS')

    def observe():
        count['observe'] += 1
        n = count['observe']
        events.append('OBSERVE')
        state = {'localization_valid': True, 'navigation_authorized': False,
                 'session': 'EXP61H_SYNTHETIC', 'frame_id': n,
                 'sensor_timestamp_ns': n * 100_000_000,
                 'sensor_age_ms': 100.0, 'robots': copy.deepcopy(poses)}
        if case == 'LOCALIZATION_INVALID_INITIAL' or (
            case == 'LOCALIZATION_LOST_AFTER_EXECUTION' and n > 1):
            state['localization_valid'] = False
        if case == 'MISSING_ROBOT':
            del state['robots']['1']
        if case == 'STALE_INITIAL' or (case == 'STALE_AFTER_EXECUTION' and n > 1):
            state['sensor_age_ms'] = 501.0
        if case == 'FRAME_REPEATED' and n > 1:
            state['frame_id'] = 1
        if case == 'TIMESTAMP_REPEATED' and n > 1:
            state['sensor_timestamp_ns'] = 100_000_000
        if case == 'SESSION_CHANGED' and n > 1:
            state['session'] = 'OTHER_SESSION'
        if case == 'MARKER_SIZE_LIMIT':
            state['robots']['1']['marker_size_max_error_percent'] = 5.01
        if case == 'NONFINITE_POSE':
            state['robots']['0']['x_cm'] = float('nan')
        if case == 'UNEXPECTED_AUTHORIZATION':
            state['navigation_authorized'] = True
        if case == 'REJECT_UNSAFE_INITIAL_GEOMETRY':
            state['robots']['0']['x_cm'] = 1.0
        # Freshness guard is supplied by the test adapter, NOT native to coordinator.
        require(0 <= state['sensor_age_ms'] <= 500.0, 'INJECTED_STALE_SENSOR')
        return state

    def decide(rid, state):
        events.append('DECIDE')
        if case == 'HEALTHY_STOP':
            return {'action': 'STOP', 'reason': 'GEOMETRIC_MARGIN'}
        p = dict(state['robots'][rid])
        p['y_cm'] += 1.0  # Synthetic pulse; no motor model used in this experiment.
        result = supervisor.evaluate_candidate(
            rid, state['robots'], {'robot_id': rid, 'action': 'FORWARD',
                'candidate_accepted': True, 'predicted_pose': p,
                'physical_motion_authorized': False}, bodies, targets)
        require(result['candidate_accepted'] is True, 'TEST_FIXTURE_NOT_ACCEPTED')
        return result

    def execute(rid, before, decision):
        events.append('SIMULATED_EXECUTE')
        count['execute'] += 1
        require(count['execute'] == 1, 'UNEXPECTED_SECOND_EXECUTION')
        require(decision['physical_motion_authorized'] is False, 'UNEXPECTED_PHYSICAL_AUTHORIZATION')
        if case == 'EXECUTION_EXCEPTION':
            raise RuntimeError('INJECTED_EXECUTION_TIMEOUT')
        if case == 'EXECUTION_NOT_CONFIRMED':
            return {'simulated': True, 'completed': False}
        if case == 'EXECUTION_NOT_SIMULATED':
            return {'simulated': False, 'completed': True}
        poses[rid].update(decision['predicted_pose'])
        return {'simulated': True, 'completed': True}

    coordinator = CooperativeCoordinator(decide, observe, execute, health, bodies, targets)
    error = None
    try:
        coordinator.run()
    except Exception as exc:
        error = str(exc)
    expected_error, expected_calls = CASES[case]
    expected_state = 'CONSERVATIVE_STOP' if expected_error is None else 'FAULT'
    passed = (error == expected_error and count['execute'] == expected_calls
              and coordinator.state == expected_state)
    return {'case': case, 'expected_error': expected_error, 'actual_error': error,
            'expected_execute_calls': expected_calls, 'execute_calls': count['execute'],
            'coordinator_state': coordinator.state, 'events': events, 'pass': passed}


def main():
    for path, expected in EXPECTED.items():
        require(digest(path) == expected, 'HASH_MISMATCH:' + str(path))
    preflight = json.loads(PREFLIGHT.read_text())
    require(preflight['simulation_authorized'] is True and
            preflight['navigation_authorized'] is False, 'INVALID_PREFLIGHT')
    config_path = ROOT / 'config/robots/physical_geometry_v42105.json'
    config = json.loads(config_path.read_text())
    bodies = {r: Footprint(*(v[k] for k in ('front_cm','rear_cm','left_cm','right_cm')))
              for r,v in config['robots'].items()}
    targets = {v['name']: v for v in config['targets'].values()}
    rows = []
    print('========== V422 EXP61H FAULT INJECTION ==========')
    for m in (3.0, 1.0):
        with margin(m):
            for case in CASES:
                row = run_case(case, bodies, targets)
                row['simulation_margin_cm'] = m
                rows.append(row)
                print(f'MARGIN={m} | {case} | STATE={row["coordinator_state"]} | '
                      f'CALLS={row["execute_calls"]} | ERROR={row["actual_error"]} | PASS={row["pass"]}')
    restored = (legacy.ADDITIONAL_MARGIN_CM, supervisor.ADDITIONAL_MARGIN_CM) == (3.0, 3.0)
    passed = restored and all(r['pass'] for r in rows)
    report = {'experiment':'V422_EXP61H_OFFLINE_FAULT_INJECTION', 'cases':rows,
              'summary':{'cases':len(rows),'passed':sum(r['pass'] for r in rows),'pass':passed},
              'source_hashes':{str(p.relative_to(ROOT)):digest(p) for p in (*EXPECTED, config_path,
                  ROOT/'src/navigation/cooperative_coordinator_v42105.py',
                  ROOT/'src/navigation/conservative_supervisor_v42105.py',
                  ROOT/'src/navigation/geometry_safety_v42105.py',Path(__file__))},
              'synthetic_clock':True,'freshness_guard_in_test_adapter':True,
              'real_communication_tested':False,'real_stop_latency_tested':False,
              'successful_post_motion_feedback_tested':False,'original_margins_restored':restored,
              'physical_commands_sent':0,'navigation_authorized':False}
    output = EVIDENCE / f'exp61h_{datetime.now(timezone.utc):%Y%m%d_%H%M%S_%f}.json'
    with output.open('x') as f:
        json.dump(report,f,indent=2,allow_nan=False)
        f.write('\n')
    print('TOTAL CASES:',len(rows))
    print('PASSED:',report['summary']['passed'])
    print('SIMULATION PASS:',passed)
    print('ORIGINAL MARGINS RESTORED:',restored)
    print('REPORT:',output)
    print('SHA256:',digest(output))
    print('PHYSICAL COMMANDS SENT: 0')
    print('NAVIGATION AUTHORIZED: False')
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())

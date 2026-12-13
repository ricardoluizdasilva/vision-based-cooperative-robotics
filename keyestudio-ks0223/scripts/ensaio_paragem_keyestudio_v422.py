"""EXP63C: isolated, locally supervised actuator characterization, not navigation."""
import argparse
import hashlib
import json
import signal
import socket
import time
from contextlib import ExitStack
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SOURCES = {
    'scripts/run_cooperative_mission_v421.py': '3881d118d2207fc6c058d02229cc5d08cb2cd29fe94a05fc7f6213f6aa68ffd0',
    'src/control/cooperative_executor_v421.py': 'f5736c940b7c5893b705a1580c9066205e8a0988bf017f5cea8802279ca1c0a2',
    'src/communication/cooperative_authorization_v421.py': '8b99d1a31809bfe1d77d58b0d4de712ec82ae26a097c4189b892085c8c9a73df',
}


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute', action='store_true')
    args = parser.parse_args()
    require(socket.gethostname() == 'madrlspi4robot', 'INVALID_HOST')
    for name, expected in SOURCES.items():
        require(hashlib.sha256((ROOT / name).read_bytes()).hexdigest() == expected, 'SOURCE_MISMATCH:' + name)
    print('EXP63C: ISOLATED KEYESTUDIO STOP TRIAL; NOT AUTONOMOUS NAVIGATION')
    print('FORWARD: 30/30; 100 ms; MAXIMUM ONE ATTEMPT')
    print('SOURCE INTEGRITY: PASS')
    if not args.execute:
        print('READ-ONLY PREFLIGHT: PASS; NO HARDWARE IMPORTS OR CONNECTIONS')
        return 0
    print('Required: contained level floor, clear area, Thymio powered off, no concurrent controllers, immediate physical motor power cutoff, battery protection, USB-C power disconnected, fixed video/ruler ready.')
    require(input('Type SUPERVISED SINGLE KEYESTUDIO PULSE: ') == 'SUPERVISED SINGLE KEYESTUDIO PULSE', 'OPERATOR_AUTHORIZATION_DENIED')
    from scripts.run_cooperative_mission_v421 import health
    from scripts.run_robot_server_integrated import wait_until_ready
    from src.control.cooperative_executor_v421 import CooperativeSafetyExecutor, DeadlineMotorController
    from src.control.guarded_executor import WatchdogAdapter
    from src.control.safety_executor import SafetySupervisorAdapter
    from src.control.power_monitor import PowerMonitor, read_power_status
    from src.control.watchdog import Watchdog

    report = dict(experiment='EXP63C_ISOLATED_KEYESTUDIO_STOP', sources=SOURCES, attempts=0,
                  local_authorization_only=True, visual_feedback_used=False, cleanup_completed=False,
                  software_result='FAIL', independent_mechanical_stop_verified=False,
                  physical_stopping_bound_certified=False, navigation_authorized=False, error=None)
    executor = CooperativeSafetyExecutor(motor_factory=DeadlineMotorController, watchdog_timeout=0.5, supervision_timeout=0.05)
    primary = Watchdog(WatchdogAdapter(executor), interval_s=0.01)
    secondary = Watchdog(SafetySupervisorAdapter(executor), interval_s=0.01)
    power = PowerMonitor(on_fault=executor.power_fault, interval_s=0.1)

    def interrupted(signum, frame):
        raise KeyboardInterrupt('SIGNAL:' + str(signum))

    def wait_ready():
        deadline = time.monotonic() + 0.4
        while time.monotonic() < deadline:
            state = health(executor)
            if state['state'] == 'READY' and state['stop_pending'] is False:
                return state
            time.sleep(0.005)
        raise RuntimeError('STOP_CONFIRMATION_TIMEOUT')

    old_handlers = {s: signal.signal(s, interrupted) for s in (signal.SIGTERM, signal.SIGHUP)}
    try:
        require(read_power_status() == 0, 'ABNORMAL_POWER_STATUS')
        with ExitStack() as stack:
            stack.callback(executor.close)
            executor.start()
            stack.callback(primary.stop)
            primary.start()
            stack.callback(power.stop)
            power.start()
            stack.callback(secondary.stop)
            secondary.start()
            wait_until_ready(executor, primary, secondary, power)
            executor.enable_safety(power, secondary)
            stack.callback(executor.disconnect)
            try:
                initial = health(executor)
                require(initial['state'] == 'DISARMED' and initial['stop_pending'] is False, 'INVALID_INITIAL_STATE')
                require(read_power_status() == 0, 'ABNORMAL_POWER_STATUS')
                # Local one-shot operator authorization; no fabricated remote perception or VERIFY.
                deadline_ns = time.monotonic_ns() + 500_000_000
                require(executor.heartbeat(), 'HEARTBEAT_REJECTED')
                require(executor.arm(), 'ARM_REJECTED')
                require(health(executor)['state'] == 'READY', 'ARM_UNCONFIRMED')
                require(time.monotonic_ns() < deadline_ns, 'DISPATCH_EXPIRED')
                report['attempts'] += 1
                require(executor.move_authorized(30, 30, 100, deadline_ns=deadline_ns), 'MOVE_REJECTED')
                wait_ready()
                activation = executor.activation_status()
                report['activation'] = activation
                require(activation['activation_valid'] is True, 'ACTIVATION_INVALID')
                require(executor.stop(), 'STOP_REJECTED')
                wait_ready()
                require(executor.disarm(), 'DISARM_REJECTED')
                final = health(executor)
                require(final['state'] == 'DISARMED' and final['stop_pending'] is False, 'DISARM_UNCONFIRMED')
                require(read_power_status() == 0, 'ABNORMAL_POWER_STATUS_AFTER')
                report['software_stopped'] = True
                report['disarmed'] = True
            except BaseException:
                executor.supervisor_fault()
                raise
        report['cleanup_completed'] = True
        report['software_result'] = 'PASS'
    except BaseException as exc:
        report['error'] = repr(exc)
        print('FAIL: CUT MOTOR POWER; DO NOT RETRY')
    finally:
        for sig, handler in old_handlers.items():
            signal.signal(sig, handler)
        path = ROOT / 'evidencias' / ('EXP63C_KEYESTUDIO_STOP_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f') + '.json')
        with path.open('x') as out:
            json.dump(report, out, indent=2, allow_nan=False)
            out.write('\n')
        print(json.dumps(report, indent=2))
        print('REPORT:', path)
        print('SHA256:', hashlib.sha256(path.read_bytes()).hexdigest())
        print('CUT MOTOR POWER BEFORE MEASURING; NO AUTOMATIC RETRY')
    return int(report['software_result'] != 'PASS')


if __name__ == '__main__':
    raise SystemExit(main())

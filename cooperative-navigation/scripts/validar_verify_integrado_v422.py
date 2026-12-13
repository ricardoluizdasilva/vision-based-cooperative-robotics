"""V422 VERIFY regression: live M4 + real TCP + simulated GPIO only.
No physical adapters, no physical movement, no live telemetry confirmation.
"""
import copy
import json
import sys
import textwrap
import time
import uuid
from datetime import datetime
from pathlib import Path

import run_cooperative_two_pulse_trial_v422 as c
from src.execution.cooperative_mission_transport_v421 import CooperativeTransport
from src.navigation.physical_feedback_v421 import verify_stationary, verify_forward

EXPECTED = '9d5fe96c3137c1ae66ebcb4ee255aa00a39f35964cba8a345ba7917e428d5d55'


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


class SimulatedStream:
    def __init__(self, stream):
        self.stream = stream

    def readline(self, n):
        raw = self.stream.readline(n)
        require(bool(raw) and len(raw) <= 4096 and raw.endswith(b'\n'), 'INVALID_SIMULATED_RESPONSE')
        data = json.loads(raw)
        require(isinstance(data, dict) and data.get('simulated') is True
                and type(data.get('physical_commands_sent')) is int
                and data['physical_commands_sent'] == 0
                and type(data.get('simulated_move_attempts')) is int
                and data['simulated_move_attempts'] == data.get('physical_move_attempts'),
                'NOT_SIMULATED_SERVER')
        return raw

    def close(self):
        self.stream.close()


def main():
    require(c.digest(Path(c.__file__)) == EXPECTED, 'COORDINATOR_SOURCE_CHANGED')
    source = Path(c.__file__).read_text()
    start = source.index('                # VERIFY only after two real post-stop frames')
    end = source.index('                require(budget.completed', start)
    verify_block = compile(textwrap.dedent(source[start:end]), '<verified-coordinator-VERIFY-block>', 'exec')
    c.self_test()
    ipc, g, sup, targets, observed, bodies, motion, sources = c.prepare()
    require(input('Motors physically disabled; no physical server; fixed camera, markers and objects checked. Type READY: ') == 'READY', 'OPERATOR_CONFIRMATION_REQUIRED')
    folder = c.EVIDENCE / ('exp63dc_verify_simulated_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    folder.mkdir(mode=0o700)
    report = {'experiment':'EXP63D_VERIFY_INTEGRATED_REGRESSION', 'result':'FAIL',
              'error':None, 'rows':[], 'coordinator_sha256':EXPECTED,
              'script_sha256':c.digest(Path(__file__)), 'sources':sources,
              'physical_commands_sent':0, 'navigation_authorized':False,
              'physical_stopping_bound_certified':False,
              'live_camera':True, 'simulated_gpio_only':True,
              'verify_is_simulated':True, 'telemetry_delay_is_simulated':True,
              'physical_telemetry_exercised':False, 'cleanup_completed':False,
              'simulated_action_attempts':0, 'action':{}}
    cam = c.CameraSession(ipc, folder, 3, report)
    transport = CooperativeTransport(port=18770)
    clock = c.clock
    validate_dispatch = c.validate_dispatch
    budget = c.PulseBudget()  # Used only as a synthetic sequence counter.
    record = report['action']

    def health():
        transport.check_health()

    def heartbeat():
        p = transport.send('HEARTBEAT')
        require(all(p.get(k) is True for k in ('healthy','disarmed','software_stopped')), 'REMOTE_NOT_STOPPED')

    def static(row):
        for name, objects in [('MEASURED', targets), ('OBSERVED_HISTORICAL', observed)]:
            q = sup.evaluate_static(row['robots'], bodies, objects)
            require(q['conservative_pass'] is True and q['physical_motion_authorized'] is False, 'STATIC_REJECTED:'+name)

    def wait_until(end):
        while clock() < end:
            health()
            time.sleep(.005)

    try:
        cam.start()
        print('M4 READY. Start SIMULATED server on Pi4 port 18770, then type CONNECT.', flush=True)
        require(input() == 'CONNECT', 'CONNECT_CANCELLED')
        transport.connect()  # Initial HEARTBEAT only.
        with transport.lock:
            transport.stream = SimulatedStream(transport.stream)
        heartbeat()  # Confirm simulation envelope before CHALLENGE or ACTION.
        require(transport.physical_attempts == 0, 'UNEXPECTED_INITIAL_COUNTER')
        challenge_start = clock()
        grant = transport.send('CHALLENGE')
        received = clock()
        require(grant['ttl_ms'] == 500 and isinstance(grant['nonce'], str) and grant['nonce'], 'INVALID_GRANT')
        before = cam.read(received, health)
        static(before)
        predicted = g.predict(motion['1'], before['robots']['1'])
        decision = {'robot_id':'1','action':'FORWARD','candidate_accepted':True,
                    'predicted_pose':predicted,'physical_motion_authorized':False}
        record['decisions'] = [sup.evaluate_candidate('1',before['robots'],copy.deepcopy(decision),bodies,objects)
                               for objects in (targets, observed)]
        require(all(q['candidate_accepted'] is True and q['conservative_pass'] is True
                    and q['physical_motion_authorized'] is False for q in record['decisions']), 'CANDIDATE_REJECTED')
        health()
        record['dispatch_timing'] = validate_dispatch(before['sensor_timestamp_ns'],clock(),challenge_start,received)
        command_id = uuid.uuid4().hex
        budget.claim('0'); budget.confirm('0'); budget.claim('1')  # Synthetic predecessor; no Thymio commands.
        report['simulated_action_attempts'] = 1
        action_start = clock()
        response = transport.send('ACTION', nonce=grant['nonce'], command_id=command_id,
                                  action='FORWARD', visual_session=before['session'],
                                  frame_id=before['frame_id'], perception_valid=True)
        stop = clock()
        require(response['simulated'] is True and response['simulated_move_attempts'] == 1
                and response['command_id'] == command_id and response['software_stopped'] is True
                and response['disarmed'] is True and transport.physical_attempts == 1, 'SIMULATED_ACTION_UNCONFIRMED')
        activation = response['activation']
        require(activation['activation_valid'] is True and activation['authorization_expired'] is False
                and activation['pwm_first_on_ns'] <= activation['pwm_all_on_ns'] < activation['authorization_deadline_ns']
                and activation['stop_completed_ns'] >= activation['pwm_all_on_ns'], 'INVALID_ACTIVATION_TRACE')
        record['action_response'] = response
        execution = {'command_id':command_id,'stop_ns':stop}
        cutoff = stop + c.SETTLE_NS
        wait_until(cutoff)
        a = cam.read(cutoff, health)
        b = cam.read(a['sensor_timestamp_ns']+c.PAIR_NS, health)
        verify_stationary(before,a); verify_stationary(a,b)
        static(a); static(b)
        synthetic = copy.deepcopy(before)
        synthetic['robots']['1'].update(predicted)
        record['synthetic_motion_metrics'] = verify_forward(before,synthetic,'1')
        report['actual_robots_stationary'] = True
        # Execute the exact revised VERIFY block from the verified physical coordinator,
        # against a simulation-only transport. Its VERIFY flag is not physical evidence.
        namespace = dict(health=health, clock=clock, record=record, b=b, execution=execution,
                         validate_dispatch=validate_dispatch, transport=transport, require=require, budget=budget)
        exec(verify_block, namespace)
        timing = record['verify_timing']
        timing['action_send_to_verify_ack_ms'] = (timing['verify_ack_ns']-action_start)/1e6
        timing['frame_age_at_verify_ack_ms'] = (timing['verify_ack_ns']-b['sensor_timestamp_ns'])/1e6
        print('VERIFY TIMING:',json.dumps(timing,indent=2),flush=True)
        # Conservative checks at ACK, including lock wait and round trip.
        require(0 <= timing['frame_age_at_verify_ack_ms'] <= 500, 'VERIFY_ACK_FRESHNESS_NOT_DEMONSTRATED')
        require(0 <= timing['action_send_to_verify_ack_ms'] < 2000, 'VERIFY_REMOTE_WINDOW_NOT_DEMONSTRATED')
        require(budget.completed == {'0':1,'1':1}, 'SIMULATED_SEQUENCE_INCOMPLETE')
        # Model the previously observed ~2 s full telemetry confirmation AFTER VERIFY.
        # No physical Thymio adapter or telemetry is used in this experiment.
        wait_until(clock()+2_000_000_000)
        heartbeat()
        final = transport.send('COMPLETE')
        require(final['simulated'] is True and final['trial_completed'] is True
                and final['simulated_move_attempts'] == 1 and final['completed_pulses'] == 1, 'SIMULATED_COMPLETE_FAILED')
        report['complete_response'] = final
        cam.finish()
        report['result'] = 'PASS'
    except (Exception, KeyboardInterrupt) as exc:
        budget.abort()
        report['error'] = repr(exc)
        print('ABORT:', report['error'], flush=True)
    finally:
        cleanup_errors = []
        for close in (transport.close, cam.close):
            try:
                close()
            except Exception as exc:
                cleanup_errors.append(repr(exc))
        report['cleanup_errors'] = cleanup_errors
        report['cleanup_completed'] = not cleanup_errors
        if cleanup_errors:
            report['result'] = 'FAIL'
        out = folder/'summary.json'
        ipc.publish(out,report)
        print(json.dumps({k:v for k,v in report.items() if k not in ('rows','startup','sources','action')},indent=2))
        print('VERIFY TIMING:',json.dumps(record.get('verify_timing'),indent=2))
        print('REPORT:',out,'\nSHA256:',c.digest(out))
        print('PHYSICAL COMMANDS SENT: 0')
    return int(report['result'] != 'PASS')


if __name__ == '__main__':
    sys.exit(main())

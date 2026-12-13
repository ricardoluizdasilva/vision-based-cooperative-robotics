#!/usr/bin/env python3
"""EXP66R: no-motion persistent Aseba confirmation experiment.

Uses the existing ControladorThymio connection and temporary zero-motor
firmware. No production executor changes, no navigation authorization.
The host sends each diagnostic sequence once. Only reads are repeated.
"""
import argparse
import json
import queue
import secrets
import sys
import time
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
LEGACY = Path('/dados/projetos/mestrado_ai_estudos/robotica_visao/thymio_autonomo')
ASM = '''
probe.request: equ _userdata
probe.ack: equ _userdata+1
probe.done: equ _userdata+2
probe.phase: equ _userdata+3
    dc end_toc
    dc _ev.init, init
    dc _ev.timer1, tick
end_toc:
init:
    push.s 0
    store motor.left.target
    push.s 0
    store motor.right.target
    push.s 0
    store timer.period
    push.s 0
    store probe.request
    push.s 0
    store probe.ack
    push.s 0
    store probe.done
    push.s 0
    store probe.phase
    push.s 500
    store timer.period+1
    emit 103, probe.phase, 1
    stop
tick:
    push.s 0
    store motor.left.target
    push.s 0
    store motor.right.target
    load probe.phase
    push.s 1
    jump.if.not eq check_request
    load probe.ack
    store probe.done
    push.s 0
    store probe.phase
    emit 101, probe.done, 1
    stop
check_request:
    load probe.request
    load probe.ack
    jump.if.not gt idle
    load probe.request
    store probe.ack
    push.s 1
    store probe.phase
    emit 100, probe.ack, 1
idle:
    stop
'''


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def classify(data, token, previous):
    """Strictly a diagnostic state classifier, not motor authorization."""
    require(len(data) == 4 and all(type(x) is int for x in data), 'BAD_DATA')
    req, ack, done, phase = data
    require(phase in (0, 1) and 0 <= done <= ack <= req <= token, 'BAD_STATE')
    if req < token:
        require(req <= previous and ack <= previous and done <= previous, 'UNEXPECTED_TOKEN')
        return 'WAIT_REQUEST'
    require(ack in (previous, token) and done in (previous, token), 'WRONG_SEQUENCE')
    if ack == done == token:
        require(phase == 0, 'DONE_WHILE_ACTIVE')
        return 'PERSISTENT_DONE'
    if ack == token:
        require(done == previous and phase == 1, 'INVALID_ACK_STATE')
        return 'PERSISTENT_ACK'
    require(ack == done == previous and phase == 0, 'INVALID_PENDING_STATE')
    return 'WAIT_ACK'


def self_test():
    old, token = 101, 102
    cases = [([101,101,101,0], 'WAIT_REQUEST'), ([102,101,101,0], 'WAIT_ACK'),
             ([102,102,101,1], 'PERSISTENT_ACK'), ([102,102,102,0], 'PERSISTENT_DONE')]
    for data, expected in cases:
        assert classify(data,token,old) == expected
    for data in ([102,101,102,0],[103,103,103,0],[102,102,102,1],
                 [102,102,100,1],[102,102,101,0],[102,102,102,2]):
        try: classify(data,token,old)
        except RuntimeError: pass
        else: raise AssertionError(data)
    lines = [line.strip() for line in ASM.splitlines() if line.strip()]
    assert all(lines[i-1] == 'push.s 0' for i,x in enumerate(lines) if x.startswith('store motor.'))
    print('EXP66R OFFLINE CONTRACTS: 11/11 PASS; NO HARDWARE')


def probe(count, label):
    require(input('Thymio on stable stand, wheels suspended, only one connection, no mission active. Type PROBE: ') == 'PROBE', 'CANCELLED')
    sys.path[:0] = [str(LEGACY/'src/navegacao'),str(LEGACY)]
    from controlar_thymio import ControladorThymio
    from validar_comunicacao import validar_comunicacao
    from thymiodirect.assembler import Assembler
    from thymiodirect.connection import Connection, Message
    folder = ROOT/'evidencias/seguranca/v422'/('exp66r_'+label+'_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    folder.mkdir(parents=True,exist_ok=False)
    ctrl = ControladorThymio(timeout=20.)
    q = queue.Queue(); events = []; base = None
    old_handler = Connection.handle_message
    report = dict(experiment='EXP66R_PERSISTENT_NO_MOTION', connection_label=label,
                  requested_pairs=count, events=events, sequences=[], error=None,
                  physical_motion_commands_sent=0, navigation_authorized=False)
    async def observed(connection,msg):
        if connection is ctrl.conn and msg.source_node == ctrl.node_id:
            now = time.monotonic_ns()
            if msg.id in (100,101,102,103):
                events.append(dict(event_id=msg.id,args=list(msg.user_event_arg),received_ns=now))
            elif base is not None and msg.id == Message.ID_VARIABLES and msg.var_offset == base and len(msg.var_data) == 4:
                q.put((now,list(msg.var_data)))
        await old_handler(connection,msg)
    Connection.handle_message = observed
    try:
        ctrl.ligar(); ctrl.parar(); validar_comunicacao(ctrl)
        if hasattr(ctrl,'validar_identidade_sessao'): ctrl.validar_identidade_sessao()
        report['node_id'] = ctrl.node_id
        report['port'] = ctrl.porta
        with ctrl.conn.input_lock:
            node=ctrl.conn.remote_nodes[ctrl.node_id]
            assembler=Assembler(node,ASM); defs=assembler.node_definitions(); bytecode=assembler.assemble()
            base=defs['_userdata']
            require(base==128 and base+4<=defs['_topdata'] and 0<len(bytecode)<=node.bytecode_size,'ASSEMBLY_INVALID')
        ctrl.conn.set_refreshing_coverage({'motor.left.target','motor.right.target','motor.left.speed','motor.right.speed','timer.period','button.center'})
        ctrl.conn.set_bytecode(ctrl.node_id,bytecode); time.sleep(.3); validar_comunicacao(ctrl)
        ctrl.conn.reset(ctrl.node_id);time.sleep(.1);ctrl.conn.run(ctrl.node_id)
        # Obtain a fresh raw initialization snapshot, not a local variable cache.
        def sample():
            stamp=time.monotonic_ns();ctrl.conn.get_variables(ctrl.node_id,base,4)
            deadline=time.monotonic()+.2
            while time.monotonic()<deadline:
                try: t,data=q.get(timeout=max(.001,deadline-time.monotonic()))
                except queue.Empty: return None
                if t>=stamp: return data
            return None
        deadline=time.monotonic()+5
        while time.monotonic()<deadline:
            validar_comunicacao(ctrl)
            if sample()==[0,0,0,0]: break
            time.sleep(.05)
        else: raise RuntimeError('INITIAL_STATE_NOT_OBSERVED')
        # Random first sequence avoids accepting stale responses from an older test.
        first=1000+secrets.randbelow(24000); previous=0
        for token in range(first,first+count):
            if hasattr(ctrl,'validar_identidade_sessao'): ctrl.validar_identidade_sessao()
            validar_comunicacao(ctrl)
            t0=time.monotonic_ns(); record=dict(sequence=token, result='PENDING', samples=0, ack_snapshot=False, done_snapshot=False)
            report['sequences'].append(record)
            ctrl.conn.set_variables(ctrl.node_id,base,[token]) # diagnostic request, exactly once
            deadline=time.monotonic()+4
            while time.monotonic()<deadline:
                validar_comunicacao(ctrl)
                data=sample()
                if data is not None:
                    record['samples']+=1
                    state=classify(data,token,previous)
                    if state=='PERSISTENT_ACK': record['ack_snapshot']=True
                    if state=='PERSISTENT_DONE':
                        record.update(result='DONE_PERSISTED',done_snapshot=True,latency_ms=(time.monotonic_ns()-t0)/1e6)
                        break
                time.sleep(.05)
            require(record['done_snapshot'],'PERSISTENT_CONFIRMATION_TIMEOUT')
            # Both event types are retained separately; no substitution for lost events in production.
            print('SEQ:',token,'ACK SNAPSHOT:',record['ack_snapshot'],'DONE SNAPSHOT:',record['done_snapshot'],'MS:',round(record['latency_ms'],1),flush=True)
            previous=token
        time.sleep(.5)
    except BaseException as exc:
        report['error']=repr(exc)
    finally:
        try: ctrl.fechar()
        except BaseException as exc: report['cleanup_error']=repr(exc)
        Connection.handle_message=old_handler
        for row in report['sequences']:
            row['ack_events']=sum(e['event_id']==100 and e['args']==[row['sequence']] for e in events)
            row['done_events']=sum(e['event_id']==101 and e['args']==[row['sequence']] for e in events)
        report['persistent_done_count']=sum(r['done_snapshot'] for r in report['sequences'])
        report['persistent_ack_observed_count']=sum(r['ack_snapshot'] for r in report['sequences'])
        report['complete_event_pairs']=sum(r['ack_events']==r['done_events']==1 for r in report['sequences'])
        report['result']='DIAGNOSTIC_PASS' if report['persistent_done_count']==count and report['error'] is None and not report.get('cleanup_error') else 'FAIL'
        path=folder/'summary.json';path.write_text(json.dumps(report,indent=2)); print(json.dumps({k:v for k,v in report.items() if k!='events'},indent=2)); print('REPORT:',path)
    return int(report['result']=='FAIL')


def main():
    p=argparse.ArgumentParser(description=__doc__);mode=p.add_mutually_exclusive_group(required=True)
    mode.add_argument('--check',action='store_true');mode.add_argument('--probe',action='store_true')
    p.add_argument('--pairs',type=int,default=12);p.add_argument('--label',choices=('wireless','usb','wireless_alt'),default='wireless')
    a=p.parse_args();require(1<=a.pairs<=60,'INVALID_PAIR_COUNT')
    if a.check:self_test();return 0
    return probe(a.pairs,a.label)

if __name__=='__main__':raise SystemExit(main())

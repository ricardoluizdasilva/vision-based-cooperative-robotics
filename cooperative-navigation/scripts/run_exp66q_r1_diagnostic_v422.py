#!/usr/bin/env python3
"""EXP66Q: stationary camera audit and isolated Aseba event delivery test.
No movement command is sent. Diagnostic firmware only writes zero motor targets.
Never use the result to authorize motion or to mark a missing ACK verified.
"""
import argparse
import hashlib
import json
import math
import queue
import sys
import time
from contextlib import ExitStack
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
EVIDENCE = ROOT / 'evidencias/seguranca/v422'
FAILED_SHA = '9c1a2ade86b3a889c3f683b81580ab2bf2e27174e69a222cdc3708ccc0b834a4'
P2_SHA = '16dcc90f0e3ebf308195705fa69b5e9b503882d644bb49f251850d155ce1415c'
PARENT_SHA = '312cb50ebf991404b3d27260868ad11aeb919f039e486a834be222546ed1cae5'
PAIRS = 12

# Isolated diagnostic program: alternating sequence-tagged events, no motion.
# ACK/DONE are probe labels here, not acknowledgements of motor commands.
ASM = '''
probe.seq: equ _userdata
probe.phase: equ _userdata+1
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
    store probe.seq
    push.s 0
    store probe.phase
    push.s 500
    store timer.period+1
    emit 103, probe.seq, 1
    stop
tick:
    push.s 0
    store motor.left.target
    push.s 0
    store motor.right.target
    load probe.phase
    push.s 0
    jump.if.not eq done
    load probe.seq
    push.s 1
    add
    store probe.seq
    push.s 1
    store probe.phase
    emit 100, probe.seq, 1
    stop
done:
    emit 101, probe.seq, 1
    push.s 0
    store probe.phase
    load probe.seq
    push.s 12
    jump.if.not eq keep_running
    push.s 0
    store timer.period+1
keep_running:
    stop
'''


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def verify_json(path, sha):
    raw = Path(path).read_bytes()
    require(hashlib.sha256(raw).hexdigest() == sha, 'REPORT_HASH_MISMATCH')
    return json.loads(raw)


def assess_events(events):
    expected = [(103, 0)] + [(eid, seq) for seq in range(1, PAIRS + 1) for eid in (100, 101)]
    actual = [(e['event_id'], e['args'][0]) for e in events if len(e['args']) == 1]
    missing = [list(x) for x in expected if actual.count(x) == 0]
    duplicates = [list(x) for x in expected if actual.count(x) > 1]
    extras = [list(x) for x in actual if x not in expected]
    malformed = len(events) - len(actual)
    complete = actual == expected and not malformed
    return {'expected_events': len(expected), 'received_events': len(events),
            'missing': missing, 'duplicates': duplicates, 'unexpected': extras,
            'malformed': malformed, 'ordered_complete': complete,
            'ack_received': sum(actual.count((100,s)) == 1 for s in range(1, PAIRS+1)),
            'done_received': sum(actual.count((101,s)) == 1 for s in range(1, PAIRS+1))}


def self_test():
    rows = [{'event_id':103,'args':[0]}] + [{'event_id':e,'args':[i]} for i in range(1,PAIRS+1) for e in (100,101)]
    assert assess_events(rows)['ordered_complete']
    assert assess_events(rows[0:1]+rows[2:])['missing']==[[100,1]]
    assert not assess_events(rows+[rows[-1]])['ordered_complete']
    rev = rows.copy(); rev[1],rev[2]=rev[2],rev[1]
    assert not assess_events(rev)['ordered_complete']
    assert not assess_events(rows+[{'event_id':100,'args':[]}])['ordered_complete']
    assert assess_events(rows+[{'event_id':102,'args':[12]}])['unexpected']==[[102,12]]
    # Every explicit motor-target store must be preceded by zero.
    lines = [x.strip() for x in ASM.splitlines() if x.strip()]
    assert all(lines[i-1]=='push.s 0' for i,x in enumerate(lines) if x.startswith('store motor.'))
    print('EXP66Q OFFLINE CONTRACTS: 7/7 PASS')


def folder(kind):
    prefix = 'exp64_exp66q_' if kind == 'observe' else 'exp66q_'
    f=EVIDENCE/(prefix+kind+'_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    f.mkdir(parents=True,exist_ok=False)
    return f


def observe(path, sha):
    import run_exp66p_r2_coordinator_v422 as p2
    import run_exp66l_r3_coordinator_v422 as r3
    from src.navigation.physical_feedback_exp65f_v422 import verify_post_stop_stability
    require(digest(p2.__file__)==P2_SHA,'R2_SOURCE_CHANGED');p2.verify_sources()
    require(sha==FAILED_SHA,'UNEXPECTED_FAILURE_SHA')
    failure=verify_json(path,sha)
    require(failure['script_sha256']==P2_SHA and failure['revision']=='P3' and failure['mode']=='EXECUTE' and failure['result']=='FAIL','UNEXPECTED_FAILED_REPORT')
    require(failure['previous_segment']['sha256']==PARENT_SHA and failure['physical_move_attempts']=={'0':1,'1':0} and failure['completed_pulses']=={'0':0,'1':0},'FAILURE_COUNTER_MISMATCH')
    require(failure['previous_verified_pulses']=={'0':4,'1':5} and failure['unverified_attempts']=={'0':2,'1':0},'HISTORY_MISMATCH')
    require(len(failure['actions'])==1 and failure['actions'][0]['result']=='UNVERIFIED','ACTION_MISMATCH')
    require([(e['event_id'],e['args']) for e in failure['actions'][0]['aseba_events']]==[(101,[1])],'EVENT_MISMATCH')
    parent=Path(failure['previous_segment']['path']);parent=parent if parent.is_absolute() else ROOT/parent
    hist,_=p2.continuation(parent,PARENT_SHA)
    require(hist['mission_id']==failure['mission_id'] and hist['previous_verified_pulses']==failure['previous_verified_pulses'] and hist['unverified_attempts']==failure['unverified_attempts'],'PARENT_MISMATCH')
    planner,base,_=r3.prepare_offline();p=r3.prepare_live(planner,base)
    require(failure['sources']==p['sources'],'FAILED_SOURCE_MISMATCH')
    require(input('Both robots stopped, motor supplies OFF, fixed scene unchanged, no physical server. Type READY: ')=='READY','CANCELLED')
    f=folder('observe');report={'experiment':'EXP66Q_CAMERA_ONLY','result':'FAIL','error':None,'rows':[], 'mission_id':failure['mission_id'],'previous_report_sha256':sha,'verified_history':{'0':4,'1':5},'unverified_attempts':{'0':3,'1':0},'navigation_authorized':False,'physical_commands_sent':0,'mission_goal_verified':False}
    c=p['c'];cam=r3.camera_class(p)(p['ipc'],f,4,report)
    try:
        with ExitStack() as stack:
            stack.callback(cam.close);cam.start();prev=None
            for _ in range(4):
                row=cam.read(c.clock());p2.validate_row(row)
                if prev is not None:verify_post_stop_stability(prev,row)
                prev=row
            cam.finish()
        report['current_poses']=r3.live_poses(row)
        report['thymio_gap_cm']=planner.model.clearance(row['robots']['0'])
        report['keyestudio_previous_operator_gap_cm']=10.0
        report['projections']={}
        for profile in p2.PROFILE:
            try:report['projections'][profile]=p2.project(p2.Approach(planner.model,profile),row)
            except RuntimeError as exc:report['projections'][profile]={'status':'BLOCKED','reason':str(exc)}
        report['result']='OBSERVED_ONLY'
    except BaseException as exc:report['error']=repr(exc)
    output=f/'summary.json';p['ipc'].publish(output,report)
    print(json.dumps({k:v for k,v in report.items() if k not in ('rows','startup')},indent=2));print('REPORT:',output)
    return int(report['result']=='FAIL')


def link_test():
    # Hardware diagnostic deliberately does not import the motion executor.
    require(input('Wheels clear of ground on a stable stand; arena motor tests stopped; only one Thymio connection; type PROBE: ')=='PROBE','CANCELLED')
    legacy=Path('/dados/projetos/mestrado_ai_estudos/robotica_visao/thymio_autonomo')
    sys.path[:0]=[str(legacy/'src/navegacao'),str(legacy)]
    from controlar_thymio import ControladorThymio
    from validar_comunicacao import validar_comunicacao
    from thymiodirect.assembler import Assembler
    f=folder('link');events=[];q=queue.Queue();report={'experiment':'EXP66Q_NO_MOTION_EVENT_PROBE','physical_motion_commands_sent':0,'navigation_authorized':False,'events':events,'error':None}
    ctrl=ControladorThymio(timeout=20.)
    async def on_event(node_id,event_id,args):
        if node_id==ctrl.node_id:
            q.put({'event_id':event_id,'args':list(args),'received_ns':time.monotonic_ns()})
    try:
        ctrl.ligar();ctrl.parar();validar_comunicacao(ctrl)
        with ctrl.conn.input_lock:
            node=ctrl.conn.remote_nodes[ctrl.node_id]
            bytecode=Assembler(node,ASM).assemble()
            require(bool(bytecode) and len(bytecode)<=node.bytecode_size,'PROBE_ASSEMBLY_INVALID')
        ctrl.conn.on_user_event=on_event
        ctrl.conn.set_bytecode(ctrl.node_id,bytecode);time.sleep(.3);validar_comunicacao(ctrl)
        ctrl.conn.reset(ctrl.node_id);time.sleep(.1);ctrl.conn.run(ctrl.node_id)
        deadline=time.monotonic()+15.
        while time.monotonic()<deadline:
            validar_comunicacao(ctrl)
            try:e=q.get(timeout=.1)
            except queue.Empty:continue
            events.append(e);print('PROBE EVENT:',e,flush=True)
        report.update(assess_events(events))
    except BaseException as exc:report['error']=repr(exc)
    finally:
        try:ctrl.fechar()
        except BaseException as exc:report['cleanup_error']=repr(exc)
        report['result']='PASS' if report.get('ordered_complete') and report['error'] is None and not report.get('cleanup_error') else 'FAIL'
        output=f/'summary.json';output.write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2));print('REPORT:',output)
    return int(report['result']!='PASS')


def main():
    a=argparse.ArgumentParser(description=__doc__);m=a.add_mutually_exclusive_group(required=True)
    m.add_argument('--check',action='store_true');m.add_argument('--observe',action='store_true');m.add_argument('--link-test',action='store_true')
    a.add_argument('--report',type=Path);a.add_argument('--sha256');v=a.parse_args()
    if v.check:self_test();return 0
    if v.link_test:return link_test()
    require(v.report is not None and v.sha256 is not None,'REPORT_REQUIRED');return observe(v.report,v.sha256)

if __name__=='__main__':raise SystemExit(main())

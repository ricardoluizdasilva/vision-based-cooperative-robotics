#!/usr/bin/env python3
"""Exercise the candidate server's actual ACTION/VERIFY dispatch with fake motors.
Only the isolated AST of dispatch is executed. No motor imports, sockets or GPIO.
--check additionally uses the installed authorization state machine on Pi4.
"""
import argparse
import ast
import hashlib
import json
import time
import threading
from pathlib import Path
from types import SimpleNamespace

HERE=Path(__file__).resolve().parent
ROOT=HERE.parent
SERVER=HERE/'run_exp66v_r4_keyestudio_server_v422.py'
EXPECTED={'FORWARD':(30,30,100),'TURN_LEFT':(-30,30,100),'TURN_RIGHT':(30,-30,100)}
BASELINES={'scripts/run_exp66l_server_v422.py':'4239013543e7819f33656f72c122b0cd964e83c763554f34f73eb53a51fa6281','src/communication/cooperative_authorization_v421.py':'8b99d1a31809bfe1d77d58b0d4de712ec82ae26a097c4189b892085c8c9a73df','src/control/cooperative_executor_v421.py':'f5736c940b7c5893b705a1580c9066205e8a0988bf017f5cea8802279ca1c0a2'}


def require(ok,reason):
    if not ok:raise RuntimeError(reason)


def digest(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def dispatch_factory():
    tree=ast.parse(SERVER.read_text());main=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='main')
    require(isinstance(main.body[0],ast.Raise) and ast.literal_eval(main.body[0].exc.args[0])=='R4_PHYSICAL_RELEASE_BLOCKED','RELEASE_LOCK_MISSING')
    actions=next(n.value for n in tree.body if isinstance(n,ast.Assign) and any(isinstance(x,ast.Name) and x.id=='ACTIONS' for x in n.targets));require(ast.literal_eval(actions)==EXPECTED,'ACTION_MAP_MISMATCH')
    dispatch=next(n for n in main.body if isinstance(n,ast.FunctionDef) and n.name=='dispatch')
    # Use the exact nested function, not a second hand-written server dispatch.
    wrapper=ast.parse('''def factory(policy,executor,maximum):
    args=SimpleNamespace(max_pulses=maximum)
    shutdown=threading.Event()
    trial_finished=threading.Event()
    terminal_stop=threading.Event()
    requests_seen=set()
    physical_attempts=0
    def health(executor):return {"state":executor.state,"stop_pending":False}
    def wait_stopped(executor,policy):require(executor.state=="READY","MOCK_NOT_STOPPED")
    return dispatch
''')
    wrapper.body[0].body.insert(-1,dispatch);ast.fix_missing_locations(wrapper)
    ns=dict(SimpleNamespace=SimpleNamespace,threading=threading,time=time,require=require,ACTIONS=EXPECTED)
    exec(compile(wrapper,str(SERVER),'exec'),ns);return ns['factory']


class FakeMotor:
    def __init__(self):self.state='DISARMED';self.calls=[]
    def heartbeat(self):return True
    def arm(self):self.state='READY';return True
    def move_authorized(self,left,right,duration,deadline_ns):
        require(self.state=='READY' and time.monotonic_ns()<deadline_ns,'MOCK_DEADLINE');self.calls.append((left,right,duration));return True
    def activation_status(self):return {'activation_valid':True}
    def stop(self):return True
    def disarm(self):self.state='DISARMED';return True
    def supervisor_fault(self):self.state='FAULT'


class MockPolicy:
    def __init__(self,mission_id,maximum_pulses):self.completed_pulses=0;self.state='READY';self.nonce=None;self.pending=None
    def start(self,**kwargs):pass
    def check_deadlines(self):pass
    def issue(self,**kwargs):self.nonce=str(self.completed_pulses);return {'nonce':self.nonce}
    def consume(self,**kwargs):
        require(self.nonce is not None and kwargs['nonce']==self.nonce and self.pending is None,'MOCK_NONCE');self.nonce=None;self.pending=(kwargs['command_id'],kwargs['frame_id']);return {'dispatch_deadline_ns':time.monotonic_ns()+500_000_000}
    def confirm_stop(self,**kwargs):
        require(self.pending is not None and kwargs['command_id']==self.pending[0] and kwargs['frame_id']>self.pending[1],'MOCK_VERIFY');self.pending=None;self.completed_pulses+=1


def exercise(policy_cls):
    factory=dispatch_factory();motor=FakeMotor();policy=policy_cls(mission_id='EXP66V-R4-OFFLINE',maximum_pulses=3);policy.start(operator_confirmed=True,healthy=True,disarmed=True)
    dispatch=factory(policy,motor,3);i=0
    def send(command,**kwargs):
        nonlocal i
        i+=1;return dispatch(dict(command=command,request_id=f'req-{i}',**kwargs))
    rows=[]
    hb=send('HEARTBEAT');require(hb['experiment']=='EXP66V_R4_SUPERVISED_SEGMENT' and hb['maximum_pulses']==3 and hb['software_stopped'] is True,'HEARTBEAT_MISMATCH')
    for index,label in enumerate(EXPECTED,1):
        grant=send('CHALLENGE');cid=f'test-{index}';frame=2*index-1
        reply=send('ACTION',nonce=grant['nonce'],command_id=cid,action=label,visual_session='exp64_exp66v_r4_offline',frame_id=frame,perception_valid=True)
        require(reply['action']==label and reply['motor_profile']==list(EXPECTED[label]) and reply['software_stopped'] and reply['disarmed'] and reply['physical_move_attempts']==index,'ACTION_BINDING_MISMATCH')
        require(motor.calls[-1]==EXPECTED[label],'MOTOR_MAPPING_MISMATCH')
        verification=send('VERIFY',command_id=cid,visual_session='exp64_exp66v_r4_offline',frame_id=frame+1,visual_stop_verified=True)
        require(verification['completed_pulses']==index,'COUNTER_MISMATCH');rows.append(dict(action=label,profile=list(motor.calls[-1]),verified=index))
    final=send('COMPLETE');require(final['trial_completed'] is True and final['physical_move_attempts']==3 and final['completed_pulses']==3,'COMPLETION_MISMATCH')
    require(motor.calls==list(EXPECTED.values()),'UNEXPECTED_MOCK_MOVE');return rows


def main():
    p=argparse.ArgumentParser(description=__doc__);mode=p.add_mutually_exclusive_group(required=True);mode.add_argument('--self-test',action='store_true');mode.add_argument('--check',action='store_true');a=p.parse_args()
    rows=exercise(MockPolicy);print('R4 SERVER DISPATCH: 3/3 PASS (mock policy and mock motors)',flush=True)
    if a.check:
        for path,sha in BASELINES.items():require(digest(ROOT/path)==sha,'SOURCE_CHANGED:'+path)
        from src.communication.cooperative_authorization_v421 import CooperativeAuthorization
        rows=exercise(CooperativeAuthorization);print('R4 AUTHORIZATION AND DISPATCH: 3/3 PASS (installed policy, mock motors)',flush=True)
    print(json.dumps(dict(result='SERVER_OFFLINE_PASS',actions=rows,physical_commands_sent=0,navigation_authorized=False,physical_release_blocked=True),indent=2));return 0

if __name__=='__main__':raise SystemExit(main())

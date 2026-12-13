#!/usr/bin/env python3
"""Pi4 offline authorization audit; no motor driver, socket or hardware access.
Does not modify the EXP66L server or authorize physical motion.
"""
import argparse
import ast
import hashlib
import json
from pathlib import Path
import uuid

ROOT=Path(__file__).resolve().parents[1]
BASELINES={
 'scripts/run_exp66l_server_v422.py':'4239013543e7819f33656f72c122b0cd964e83c763554f34f73eb53a51fa6281',
 'src/communication/cooperative_authorization_v421.py':'8b99d1a31809bfe1d77d58b0d4de712ec82ae26a097c4189b892085c8c9a73df',
 'src/control/cooperative_executor_v421.py':'f5736c940b7c5893b705a1580c9066205e8a0988bf017f5cea8802279ca1c0a2',
}
PROPOSED={'FORWARD':(30,30,100),'TURN_LEFT':(-30,30,100),'TURN_RIGHT':(30,-30,100)}


def require(ok,reason):
    if not ok:raise RuntimeError(reason)


def actions_from_source(source):
    tree=ast.parse(source)
    matches=[n.value for n in tree.body if isinstance(n,ast.Assign) and any(isinstance(t,ast.Name) and t.id=='ACTIONS' for t in n.targets)]
    require(len(matches)==1,'ACTIONS_NOT_UNIQUE')
    return ast.literal_eval(matches[0])


def main():
    p=argparse.ArgumentParser(description=__doc__);mode=p.add_mutually_exclusive_group(required=True);mode.add_argument('--check',action='store_true');mode.add_argument('--self-test',action='store_true');a=p.parse_args()
    assert actions_from_source('ACTIONS={"FORWARD":(30,30,100),"TURN_RIGHT":(30,-30,100)}')=={'FORWARD':PROPOSED['FORWARD'],'TURN_RIGHT':PROPOSED['TURN_RIGHT']}
    if a.self_test:
        print('ACTION MAP PARSER: PASS (synthetic only)');return 0
    for name,expected in BASELINES.items():
        require(hashlib.sha256((ROOT/name).read_bytes()).hexdigest()==expected,'SOURCE_CHANGED:'+name)
    current=actions_from_source((ROOT/'scripts/run_exp66l_server_v422.py').read_text())
    require(current=={'FORWARD':PROPOSED['FORWARD'],'TURN_RIGHT':PROPOSED['TURN_RIGHT']},'UNEXPECTED_SERVER_ACTIONS')
    # Pure authorization state machine only, as used in EXP66L. No executor.
    from src.communication.cooperative_authorization_v421 import CooperativeAuthorization
    rows=[]
    for action in PROPOSED:
        q=CooperativeAuthorization(mission_id='EXP66V-R3-offline-audit',maximum_pulses=1)
        q.start(operator_confirmed=True,healthy=True,disarmed=True)
        grant=q.issue(healthy=True,disarmed=True,stopped=True)
        args=dict(nonce=grant['nonce'],command_id=uuid.uuid4().hex,action=action,visual_session='exp64_exp66v_r3_offline',frame_id=1,perception_valid=True,healthy=True,disarmed=True)
        row=dict(action=action,server_available=action in current,proposed_motor_profile=PROPOSED[action],authorization_accepted=False,duplicate_rejected=None)
        try:
            auth=q.consume(**args)
            row['authorization_accepted']=True
            row['deadline_present']=isinstance(auth.get('dispatch_deadline_ns'),int)
            try:q.consume(**args)
            except Exception:row['duplicate_rejected']=True
            else:row['duplicate_rejected']=False
        except Exception as exc:row['error']=repr(exc)
        rows.append(row)
    passed=all(x['authorization_accepted'] and x.get('deadline_present') and x['duplicate_rejected'] for x in rows)
    print(json.dumps(dict(result='AUTHORIZATION_CONTRACTS_PASS' if passed else 'AUTHORIZATION_REVIEW_REQUIRED',actions=rows,physical_commands_sent=0,navigation_authorized=False),indent=2));return 0 if passed else 1

if __name__=='__main__':raise SystemExit(main())

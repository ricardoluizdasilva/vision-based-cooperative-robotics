"""Mission scheduler: independent goals, one current observation per decision cycle.
No hardware access. Physical execution remains the responsibility of the bounded
R3 dispatch callback. Model-estimated goals are not physical certifications.
"""
RIDS = ('0', '1')


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def schedule_mission(budget, next_row, choose, execute, blocks, history):
    """Refresh both goals on every current frame; execute at most one action.

    Return a segment disposition, NOT an autonomous navigation authorization.
    A goal or temporary local block on one robot never stops an eligible peer.
    A terminal stop from dispatch (e.g. revoked nonce) always ends the session.
    """
    previous_frame = 0
    session = None
    preferred = 0
    try:
        while True:
            require(not budget.fault and budget.pending is None
                    and budget.attempts == budget.completed, 'UNVERIFIED_ACTION')
            row = next_row()
            frame = row['frame_id']
            require(type(frame) is int and frame > previous_frame, 'MISSION_FRAME_REGRESSION')
            if session is None:
                session = row['session']
            require(bool(session) and row['session'] == session, 'MISSION_SESSION_CHANGED')
            previous_frame = frame
            decisions = {}
            snapshot = {'frame_id': frame, 'robots': {}, 'completed': dict(budget.completed)}
            for rid in RIDS:
                kind, decision = choose(row, rid, budget.attempts[rid])
                require(kind in ('GOAL', 'BLOCKED', 'ACTION'), 'INVALID_DECISION_KIND')
                decisions[rid] = (kind, decision)
                # Goal flags reflect this observation, never a historical latch.
                budget.goals[rid] = kind == 'GOAL'
                status = 'GOAL_ESTIMATED' if kind == 'GOAL' else 'BLOCKED' if kind == 'BLOCKED' else (
                    'SEGMENT_LIMIT' if budget.completed[rid] >= budget.maximum else 'ACTION_AVAILABLE')
                snapshot['robots'][rid] = {'status': status, 'reason': decision.get('reason'),
                                          'proposed_action': decision.get('proposed_action')}
                if kind == 'BLOCKED':
                    blocks.append({'robot_id': rid, 'reason': decision.get('reason'), 'frame_id': frame})
            history.append(snapshot)
            if all(budget.goals.values()):
                return 'BOTH_ESTIMATED_GOALS_REACHED'
            eligible = [r for r in RIDS if decisions[r][0] == 'ACTION'
                        and budget.completed[r] < budget.maximum]
            if not eligible:
                # The cap is a session boundary, not a goal or a hardware fault.
                if any(decisions[r][0] == 'ACTION' for r in RIDS):
                    return 'SEGMENT_COMPLETED'
                return 'BLOCKED_SAFE_SEGMENT'
            order = (RIDS[preferred], RIDS[1-preferred])
            rid = next(r for r in order if r in eligible)
            preferred = 1 - RIDS.index(rid)
            snapshot['selected_robot'] = rid
            expected = dict(budget.completed)
            expected[rid] += 1
            result = execute(row, rid, decisions[rid][1], budget)
            if result == 'TERMINAL_STOP':
                require(budget.pending is None and budget.attempts == budget.completed,
                        'UNVERIFIED_ACTION')
                snapshot['dispatch_status'] = 'TERMINAL_STOP'
                return 'BLOCKED_SAFE_SEGMENT'
            require(budget.pending is None and budget.attempts == budget.completed == expected,
                    'UNVERIFIED_ACTION')
            snapshot['dispatch_status'] = 'VERIFIED'
    except BaseException:
        budget.abort()
        raise


def mission_status(state, terminal_stop=False):
    if terminal_stop:
        return 'PAUSED_TERMINAL_SAFETY_STOP'
    return {'BOTH_ESTIMATED_GOALS_REACHED': 'BOTH_GOALS_ESTIMATED_NOT_PHYSICALLY_CERTIFIED',
            'SEGMENT_COMPLETED': 'IN_PROGRESS_SEGMENT_LIMIT',
            'BLOCKED_SAFE_SEGMENT': 'PAUSED_NO_ADMISSIBLE_ACTION'}[state]


def self_test():
    # Pure synthetic observations and verified callback; no camera/actuators.
    class Budget:
        def __init__(self, maximum):
            self.maximum=maximum; self.attempts=dict.fromkeys(RIDS,0); self.completed=dict(self.attempts)
            self.goals=dict.fromkeys(RIDS,False); self.pending=None; self.fault=False
        def claim(self,r,a):
            require(not self.fault and self.pending is None and not self.goals[r]
                    and self.attempts[r]<self.maximum,'BAD_CLAIM')
            self.attempts[r]+=1; self.pending=(r,a)
        def confirm(self,r,a):
            require(self.pending==(r,a),'BAD_CONFIRM'); self.completed[r]+=1; self.pending=None
        def abort(self): self.fault=True
    def scenario(policy, cap=5, terminal=False, broken=False, regression=False, session_change=False):
        b=Budget(cap); n=0; seen=[]; history=[]; blocks=[]
        def row():
            nonlocal n
            n+=1
            return {'session':'TEST2' if session_change and n>1 else 'TEST',
                    'frame_id':1 if regression else n}
        def choose(q,r,a):
            k=policy(q['frame_id'],r,b.completed)
            return k,{'proposed_action':'FORWARD' if k=='ACTION' else None,'reason':k}
        def execute(q,r,d,b):
            if terminal:return 'TERMINAL_STOP'
            b.claim(r,'FORWARD'); seen.append(r)
            if not broken:b.confirm(r,'FORWARD')
        try: state=schedule_mission(b,row,choose,execute,blocks,history)
        except RuntimeError as err:return str(err),seen,b,history
        return state,seen,b,history
    def test(name, ok):
        require(ok,'TEST_FAILED:'+name); print('PASS:',name)
    for first,peer in (('0','1'),('1','0')):
        s,a,b,h=scenario(lambda f,r,c:'GOAL' if r==first or c[r]>=3 else 'ACTION')
        test('goal_'+first+'_peer_continues',s=='BOTH_ESTIMATED_GOALS_REACHED' and a==[peer]*3 and all(b.goals.values()))
    s,a,b,h=scenario(lambda f,r,c:'BLOCKED' if r=='0' else 'GOAL' if c[r]>=2 else 'ACTION')
    test('blocked_peer_continues',s=='BLOCKED_SAFE_SEGMENT' and a==['1','1'])
    s,a,b,h=scenario(lambda f,r,c:'ACTION',cap=2)
    test('round_robin_and_cap',s=='SEGMENT_COMPLETED' and a==['0','1','0','1'] and mission_status(s)=='IN_PROGRESS_SEGMENT_LIMIT')
    s,a,b,h=scenario(lambda f,r,c:'BLOCKED' if r=='0' else 'ACTION',cap=2)
    test('cap_with_blocked_peer',s=='SEGMENT_COMPLETED' and a==['1','1'])
    s,a,b,h=scenario(lambda f,r,c:'GOAL')
    test('both_goals_same_frame',s=='BOTH_ESTIMATED_GOALS_REACHED' and not a and len(h)==1)
    s,a,b,h=scenario(lambda f,r,c:'BLOCKED')
    test('both_blocked',s=='BLOCKED_SAFE_SEGMENT' and not a)
    def lost(f,r,c):
        if r=='0':return 'GOAL' if f==1 or c[r]>=1 else 'ACTION'
        return 'GOAL' if c[r]>=1 else 'ACTION'
    s,a,b,h=scenario(lost)
    test('goal_loss_reopens_robot',s=='BOTH_ESTIMATED_GOALS_REACHED' and a==['1','0'])
    s,a,b,h=scenario(lambda f,r,c:'ACTION',terminal=True)
    test('terminal_stop_no_dispatch',s=='BLOCKED_SAFE_SEGMENT' and not a and not b.fault)
    s,a,b,h=scenario(lambda f,r,c:'ACTION',broken=True)
    test('unverified_motion_latches_fault',s=='UNVERIFIED_ACTION' and b.fault)
    s,a,b,h=scenario(lambda f,r,c:'ACTION',regression=True)
    test('frame_regression_latches_fault',s=='MISSION_FRAME_REGRESSION' and b.fault)
    s,a,b,h=scenario(lambda f,r,c:'ACTION',session_change=True)
    test('session_change_latches_fault',s=='MISSION_SESSION_CHANGED' and b.fault)
    print('EXP66O SCHEDULER CONTRACTS: 12/12 PASS; SYNTHETIC ONLY')


if __name__=='__main__':self_test()

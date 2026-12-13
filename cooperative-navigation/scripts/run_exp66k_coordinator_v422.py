"""EXP66K offline integrated scheduler. No physical execution mode."""
import argparse
import copy
import json
from pathlib import Path
from planner_exp66k_v422 import CandidatePlanner
from run_exp66k_server_simulated_v422 import SimulatedServer
from run_exp66h_coordinator_v422 import schedule_segment
from run_exp66j_offline import verified, BASE, BASE_SHA, INTEGRATED, INTEGRATED_SHA

class Budget:
    def __init__(self, maximum):
        self.maximum=maximum; self.attempts={'0':0,'1':0}; self.completed=dict(self.attempts); self.goals={'0':False,'1':False}; self.pending=None; self.fault=False
    def claim(self,r,a):
        if self.fault or self.pending or self.goals[r] or self.attempts[r]>=self.maximum: raise RuntimeError('BUDGET_REJECTED')
        self.attempts[r]+=1; self.pending=(r,a)
    def confirm(self,r,a):
        if self.fault or self.pending!=(r,a): raise RuntimeError('BUDGET_CONFIRMATION_REJECTED')
        self.completed[r]+=1; self.pending=None
    def set_goal(self,r): self.goals[r]=True
    def abort(self): self.fault=True

def run(root, integrated, initial, corrected=False, maximum=25):
    planner=CandidatePlanner(root,integrated,corrected); server=SimulatedServer(maximum); budget=Budget(maximum)
    row=copy.deepcopy(initial); trace=[]; blocks=[]
    def next_row():
        row['frame_id']+=1
        return copy.deepcopy(row)
    def choose(q,r,attempts):
        d=planner.evaluate(q,r,attempts)
        return ('GOAL' if d['estimated_goal'] else 'ACTION' if d['candidate_accepted'] and d['safety_accepted'] else 'BLOCKED'),d
    def execute(q,r,d,b):
        # Re-evaluate the newer synthetic frame; never reuse the preliminary action.
        fresh=next_row(); kind,d=choose(fresh,r,b.attempts[r])
        if kind!='ACTION': return 'TERMINAL_STOP'
        a=d['proposed_action']; b.claim(r,a)
        row['robots'][r].update(server.action(r,d,fresh['frame_id']))
        observed=next_row(); server.verify(r,a,observed['frame_id']); b.confirm(r,a)
        trace.append(dict(robot_id=r,action=a,margin_cm=d['candidate']['margin_cm'],frame_id=observed['frame_id'],simulated=True))
    state=schedule_segment(budget,next_row,choose,execute,blocks)
    remote=server.complete()
    if remote['completed']!=budget.completed: raise RuntimeError('COUNTER_MISMATCH')
    return dict(policy='PHYSICAL_CENTER_HYPOTHESIS' if corrected else 'ORIGINAL_S0',state=state,counts=budget.completed,goals_estimated=budget.goals,blocks=blocks,trace=trace,final=row['robots'],remote=remote,physical_commands_sent=0,navigation_authorized=False,goal_verified=False,dimensions_frozen=True)

def main():
    p=argparse.ArgumentParser(description=__doc__); p.add_argument('--check',action='store_true',required=True); p.add_argument('--root',type=Path,default=Path.cwd()); args=p.parse_args()
    e=args.root/'evidencias/seguranca/v422'; base=verified(e/BASE,BASE_SHA); integrated=verified(e/INTEGRATED,INTEGRATED_SHA)
    if base['result']!='PASS_ENDPOINTS_ONLY' or base['cleanup_completed'] is not True: raise RuntimeError('BASE_INVALID')
    for corrected in (False,True):
        result=run(args.root,integrated,base['rows'][-1],corrected)
        print(json.dumps(result,indent=2))
    print('OFFLINE ONLY; NO MOTOR ACCESS')
if __name__=='__main__': main()

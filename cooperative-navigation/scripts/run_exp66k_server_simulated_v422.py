"""In-process simulation of action/verify sequencing. No sockets or GPIO."""
from copy import deepcopy
from planner_exp66k_v422 import ACTIONS

class SimulatedServer:
    def __init__(self, maximum=25):
        if type(maximum) is not int or not 1<=maximum<=25: raise ValueError('INVALID_BUDGET')
        self.maximum=maximum; self.attempts={'0':0,'1':0}; self.completed=dict(self.attempts)
        self.pending=None; self.fault=False; self.closed=False; self.last_frame=0
    def action(self, rid, decision, frame):
        if self.fault or self.closed or self.pending is not None or rid not in self.attempts or self.attempts[rid]>=self.maximum or type(frame) is not int or frame<=self.last_frame:
            self.fault=True; raise RuntimeError('SIM_ACTION_REJECTED')
        if decision.get('robot_id')!=rid or decision.get('proposed_action') not in ACTIONS or decision.get('candidate_accepted') is not True or decision.get('safety_accepted') is not True or decision.get('physical_motion_authorized') is not False or decision.get('navigation_authorized') is not False:
            self.fault=True; raise RuntimeError('SIM_DECISION_REJECTED')
        self.attempts[rid]+=1; self.pending=(rid,decision['proposed_action'],frame); self.last_frame=frame
        return deepcopy(decision['candidate']['predicted_pose'])
    def verify(self,rid,action,frame):
        if self.fault or self.closed or self.pending is None or self.pending[:2]!=(rid,action) or type(frame) is not int or frame<=self.last_frame:
            self.fault=True; raise RuntimeError('SIM_VERIFY_REJECTED')
        self.completed[rid]+=1; self.pending=None; self.last_frame=frame
    def complete(self):
        if self.fault or self.pending is not None or self.attempts!=self.completed: raise RuntimeError('SIM_INCOMPLETE')
        self.closed=True
        return dict(simulated=True, completed=dict(self.completed), physical_commands_sent=0, navigation_authorized=False, goal_verified=False)

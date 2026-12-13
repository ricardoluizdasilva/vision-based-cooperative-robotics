import copy,json,sys
from pathlib import Path
from run_exp66k_coordinator_v422 import run
from planner_exp66k_v422 import CandidatePlanner
from run_exp66k_server_simulated_v422 import SimulatedServer
root=Path(sys.argv[1]); integrated=json.loads(Path(sys.argv[2]).read_text()); row=json.loads(Path(sys.argv[3]).read_text())
for corrected in (False,True):
    r=run(root,integrated,row,corrected)
    assert r['counts']=={'0':3 if corrected else 0,'1':13},r
    assert r['goals_estimated']=={'0':False,'1':True} and r['physical_commands_sent']==0
    print('INTEGRATED',r['policy'],r['counts'],'PASS')
p=CandidatePlanner(root,integrated,True); d=p.evaluate(row,'1'); s=SimulatedServer(); s.action('1',d,1)
try: s.action('1',d,2)
except RuntimeError: assert s.fault; print('DOUBLE_ACTION_REJECTED PASS')
else: raise AssertionError('DOUBLE_ACTION_ACCEPTED')
s=SimulatedServer(); s.action('1',d,1)
try: s.verify('0',d['proposed_action'],2)
except RuntimeError: assert s.fault; print('WRONG_VERIFY_REJECTED PASS')
else: raise AssertionError('WRONG_VERIFY_ACCEPTED')
q=copy.deepcopy(row); q['robots']['1']['marker_size_max_error_percent']=8.01
try: p.evaluate(q,'0')
except RuntimeError as e: assert 'LIVE_DIMENSIONAL_BLOCK' in str(e); print('LIVE_DIMENSIONAL_REJECTION PASS')
else: raise AssertionError('INVALID_DIMENSION_ACCEPTED')
print('5/5 PASS; SYNTHETIC EXECUTION ONLY')

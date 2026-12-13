"""Offline regression using the reported EXP66A2 frame 26. No camera or TCP."""
from copy import deepcopy
from pathlib import Path
import json
from src.navigation.geometry_safety_v42105 import Footprint
from rotation_envelope_exp66_v422 import evaluate_right

ROOT=Path(__file__).resolve().parents[1]
# In local tests this file is copied into ROOT/scripts.
config=json.loads((ROOT/'config/robots/physical_geometry_v42105.json').read_text())
bodies={r:Footprint(*(config['robots'][r][k+'_cm'] for k in ('front','rear','left','right'))) for r in ('0','1')}
centers={'MEASURED':[29,84.5],'OBSERVED_HISTORICAL':[28.299444685112896,81.38933141094462],'OBSERVED_CURRENT_M4':[28.449081801787457,80.50915604350928]}
scenes={n:{'coca_cola':{'measured_center_cm':v,'nominal_radius_cm':2.6}} for n,v in centers.items()}
def pose(x,y,h): return dict(x_cm=x,y_cm=y,robot_heading_deg=h)
poses={'0':pose(24.31221830552362,50.919688358798574,89.08867982450994),'1':pose(72.2531331478803,64.93549274233216,90.5924847756188)}
candidate=dict(action='TURN_RIGHT',predicted_pose=pose(72.27511473223504,65.01330106925552,89.0761969291324),amplified_pose=pose(72.2856658927253,65.05064906617874,89.0761969291324),physical_motion_authorized=False,navigation_authorized=False)
passed=0
def check(name,p,c,s,reason):
    global passed
    r=evaluate_right(p,c,bodies,s)
    assert r['reason']==reason, (name,r)
    assert r['action']=='STOP' and r['physical_motion_authorized'] is False and r['navigation_authorized'] is False
    assert r['conservative_pass']==(reason=='ROTATION_PREFLIGHT_ONLY')
    passed+=1
    print(name,'| PASS')
    return r
r=check('REPORTED_FRAME_26',poses,candidate,scenes,'ROTATION_PREFLIGHT_ONLY')
print(json.dumps(r,indent=2))
for name,field,value in [('WRONG_DIRECTION','robot_heading_deg',92.),('EXCESSIVE_ANGLE','robot_heading_deg',80.),('EXCESSIVE_TRANSLATION','x_cm',74.),('NONFINITE_ENDPOINT','x_cm',float('nan'))]:
    c=deepcopy(candidate);c['amplified_pose'][field]=value
    check(name,poses,c,scenes,'NONFINITE_CANDIDATE' if name=='NONFINITE_ENDPOINT' else 'ROTATION_ENDPOINT_OUTSIDE_EXPERIMENTAL_ENVELOPE')
c=deepcopy(candidate);c['action']='TURN_LEFT';check('UNSUPPORTED_ACTION',poses,c,scenes,'INVALID_ROTATION_CANDIDATE')
c=deepcopy(candidate);c['physical_motion_authorized']=True;check('UNEXPECTED_AUTHORIZATION',poses,c,scenes,'INVALID_ROTATION_CANDIDATE')
s=deepcopy(scenes);del s['OBSERVED_CURRENT_M4'];check('MISSING_SCENE',poses,candidate,s,'INVALID_SCENE_SET')
p=deepcopy(poses);p['0']['y_cm']=65.;check('UNSAFE_STATIONARY_THYMIO',p,candidate,scenes,'ROTATION_ENVELOPE_GEOMETRIC_MARGIN')
assert passed==9
print('ROTATION ENVELOPE TESTS: 9/9 PASS')
print('PHYSICAL COMMANDS SENT: 0')

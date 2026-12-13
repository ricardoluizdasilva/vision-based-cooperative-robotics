"""Offline regression. No actuator, camera or network access."""
from copy import deepcopy
from pathlib import Path
import hashlib
import json
from src.navigation.geometry_safety_v42105 import Footprint
from rotation_envelope_exp66_r3_v422 import evaluate_rotation, evaluate_right

ROOT = Path(__file__).resolve().parents[1]
SOURCES = {
    'src/navigation/conservative_supervisor_v422.py': '91974e04ceefa58ea86c4c64d3b2786a2d4aadc3cc720904786830f489a0b7e6',
    'src/navigation/conservative_supervisor_v42105.py': '69c8caf81ad1793c0a664ff7a12cd046f92062f41a22fde08a257c1d4593ea02',
    'src/navigation/geometry_safety_v42105.py': '3c0dbcc215a4cd0a5d6c3eb21cc403f94ee519178ff55d63a5ece576afdc3f54',
    'config/robots/physical_geometry_v42105.json': 'd28dfbe558f3786ffc17f030830cc5b808d757e9847b4f3acb229fe2f47cb8bf',
}
for name, sha in SOURCES.items():
    assert hashlib.sha256((ROOT/name).read_bytes()).hexdigest() == sha, name
config = json.loads((ROOT/'config/robots/physical_geometry_v42105.json').read_text())
bodies = {r: Footprint(*(config['robots'][r][k+'_cm'] for k in ('front','rear','left','right'))) for r in ('0','1')}
centers = {'MEASURED':[29,84.5], 'OBSERVED_HISTORICAL':[28.299444685112896,81.38933141094462], 'OBSERVED_CURRENT_M4':[28.449081801787457,80.50915604350928]}
scenes = {n:{'coca_cola':{'measured_center_cm':v,'nominal_radius_cm':2.6}} for n,v in centers.items()}
def pose(x,y,h): return dict(x_cm=x,y_cm=y,robot_heading_deg=h)
current = {'0':pose(24.31221830552362,50.919688358798574,89.08867982450994), '1':pose(72.2531331478803,64.93549274233216,90.5924847756188)}
right = dict(action='TURN_RIGHT',predicted_pose=pose(72.27511473223504,65.01330106925552,89.0761969291324),amplified_pose=pose(72.2856658927253,65.05064906617874,89.0761969291324),physical_motion_authorized=False,navigation_authorized=False)
passed=0

def check(name,rid,p,c,s,reason):
    global passed
    r=evaluate_rotation(rid,p,c,bodies,s)
    assert r['reason']==reason, (name,r)
    assert r['action']=='STOP' and r['physical_motion_authorized'] is False and r['navigation_authorized'] is False
    assert r['rotation_sweep_certified'] is False and r['uncertainty_bound_certified'] is False
    assert r['conservative_pass']==(reason=='ROTATION_PREFLIGHT_ONLY')
    passed+=1
    print(name,'| PASS', ' | MARGIN CM: '+str(round(r['minimum_margin_cm'],6)) if 'minimum_margin_cm' in r else '')
    return r

def candidate(p,rid,act,angle,dx,dy):
    a=p[rid]
    scale=1.04 if rid=='0' else 1.48
    return dict(robot_id=rid,action=act,predicted_pose=pose(a['x_cm']+dx,a['y_cm']+dy,(a['robot_heading_deg']+angle)%360),amplified_pose=pose(a['x_cm']+scale*dx,a['y_cm']+scale*dy,(a['robot_heading_deg']+angle)%360),physical_motion_authorized=False,navigation_authorized=False)

r=check('REPORTED_FRAME_26_RIGHT','1',current,right,scenes,'ROTATION_PREFLIGHT_ONLY')
assert r['minimum_margin_cm'] >= 1.9809518703418854
assert r==evaluate_right(current,right,bodies,scenes)
# Synthetic poses and endpoints. These test the geometry contract, not the physical model.
room={'0':pose(24,30,90),'1':pose(72,44,90)}
for rid, act, angle, dx in [('0','TURN_LEFT',16.825,.613),('0','TURN_RIGHT',-16.344,.598),('1','TURN_LEFT',2.772,.068),('1','TURN_RIGHT',-1.516,.081)]:
    cand=candidate(room,rid,act,angle,dx,0)
    check('SYNTHETIC_'+rid+'_'+act,rid,room,cand,scenes,'ROTATION_PREFLIGHT_ONLY')
    bad=deepcopy(cand);bad['amplified_pose']['robot_heading_deg']=(room[rid]['robot_heading_deg']-angle)%360
    check('WRONG_DIRECTION_'+rid+'_'+act,rid,room,bad,scenes,'ROTATION_ENDPOINT_OUTSIDE_EXPERIMENTAL_ENVELOPE')
    bad=deepcopy(cand);bad['amplified_pose']['robot_heading_deg']=(room[rid]['robot_heading_deg']+(30 if angle>0 else -30))%360
    check('EXCESSIVE_ANGLE_'+rid+'_'+act,rid,room,bad,scenes,'ROTATION_ENDPOINT_OUTSIDE_EXPERIMENTAL_ENVELOPE')
    bad=deepcopy(cand);bad['amplified_pose']['x_cm']+=2
    check('EXCESSIVE_TRANSLATION_'+rid+'_'+act,rid,room,bad,scenes,'ROTATION_ENDPOINT_OUTSIDE_EXPERIMENTAL_ENVELOPE')
# Test near current position for an example left rotation; not a planner decision.
check('SYNTHETIC_CURRENT_KEYESTUDIO_LEFT','1',current,candidate(current,'1','TURN_LEFT',2.772,.068,0),scenes,'ROTATION_PREFLIGHT_ONLY')
for name,field,value in [('NONFINITE_ENDPOINT','x_cm',float('nan')),('MISSING_VALUE','x_cm',None)]:
    bad=deepcopy(right);bad['amplified_pose'][field]=value
    check(name,'1',current,bad,scenes,'NONFINITE_CANDIDATE')
bad=deepcopy(right);bad['action']='FORWARD';check('UNSUPPORTED_ACTION','1',current,bad,scenes,'INVALID_ROTATION_CANDIDATE')
bad=deepcopy(right);bad['physical_motion_authorized']=True;check('UNEXPECTED_AUTHORIZATION','1',current,bad,scenes,'INVALID_ROTATION_CANDIDATE')
bad=deepcopy(right);bad['robot_id']='0';check('WRONG_ROBOT_BINDING','1',current,bad,scenes,'INVALID_ROTATION_CANDIDATE')
check('INVALID_ROBOT_ID','2',current,right,scenes,'INVALID_ROBOT_ID')
s=deepcopy(scenes);del s['OBSERVED_CURRENT_M4'];check('MISSING_SCENE','1',current,right,s,'INVALID_SCENE_SET')
p=deepcopy(current);p['0']['y_cm']=65.;check('UNSAFE_STATIONARY_THYMIO','1',p,right,scenes,'ROTATION_ENVELOPE_GEOMETRIC_MARGIN')
p=deepcopy(room);p['1']['x_cm']=95.;check('UNSAFE_STATIONARY_KEYESTUDIO','0',p,candidate(p,'0','TURN_LEFT',16.825,.613,0),scenes,'ROTATION_ENVELOPE_GEOMETRIC_MARGIN')
p=deepcopy(room);p['1']['robot_heading_deg']=359.;check('ANGLE_WRAPAROUND_LEFT','1',p,candidate(p,'1','TURN_LEFT',2.772,.068,0),scenes,'ROTATION_PREFLIGHT_ONLY')
p=deepcopy(room);p['1']['robot_heading_deg']=1.;check('ANGLE_WRAPAROUND_RIGHT','1',p,candidate(p,'1','TURN_RIGHT',-1.516,.081,0),scenes,'ROTATION_PREFLIGHT_ONLY')
# Reproduce actual frame 7, with recorded endpoints.
p={'0':pose(24.342877825636787,52.393116072857744,89.41105543792213),'1':pose(72.27037920528107,64.93668244835183,90.60173456555168)}
c=dict(action='TURN_RIGHT',predicted_pose=pose(72.2923482280284,65.01449432295259,89.08544671906527),amplified_pose=pose(72.30289335894712,65.05184402276095,89.08544671906527),physical_motion_authorized=False,navigation_authorized=False)
r=check('REPORTED_FRAME_7_RIGHT','1',p,c,scenes,'ROTATION_PREFLIGHT_ONLY')
for q in r['scenes'].values():
    assert q['deductions_cm']['0:OBJECT:coca_cola']==0
    assert q['deductions_cm']['0:BOUNDARY']==0
    assert q['deductions_cm']['0:ROBOT_SEPARATION']==r['envelope_allowance_cm']
    assert q['deductions_cm']['1:ROBOT_SEPARATION']==r['envelope_allowance_cm']
    assert q['deductions_cm']['1:BOUNDARY']==r['envelope_allowance_cm']
    assert q['deductions_cm']['1:OBJECT:coca_cola']==r['envelope_allowance_cm']
print('CONSTRAINT ATTRIBUTION: PASS')
assert passed==30,passed
print('ROTATION ENVELOPE R3 TESTS: 30/30 PASS')
print('PHYSICAL COMMANDS SENT: 0')

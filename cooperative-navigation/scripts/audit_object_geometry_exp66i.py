"""Offline geometry audit; no actuator, camera or network access."""
import copy
import hashlib
import json
import math
from pathlib import Path
from src.navigation.geometry_safety_v42105 import Footprint
from src.navigation import conservative_supervisor_v422 as s0

ROOT = Path.cwd()
BASE = ROOT / 'evidencias/seguranca/v422/exp64_exp66h_rotation_validation_20261213_091135_096105/summary.json'
SHA = '3191284e75d898e3664c43e9be9fb3f8f3c11c9eb9bce661c358a528cb8203aa'
GEOMETRY = dict(physical_center_cm=[29.,84.5], radius_cm=2.75, measured_clearance_cm=24., historical_reference_cm=[28.2994446851,81.3893314109], current_reference_cm=[28.449081801787457,80.50915604350928])

def audit(poses, bodies):
    g = GEOMETRY
    scenes = {name: {'coca_cola': {'measured_center_cm':center,'nominal_radius_cm':radius}} for name,center,radius in [('ORIGINAL_MEASURED',g['physical_center_cm'],2.6),('ORIGINAL_HISTORICAL',g['historical_reference_cm'],2.6),('ORIGINAL_CURRENT',g['current_reference_cm'],2.6),('PHYSICAL_CENTER_HYPOTHESIS',g['physical_center_cm'],g['radius_cm'])]}
    p=poses['0']; body=bodies['0']
    def clearance(p): return body.circle_clearance(p['x_cm'],p['y_cm'],p['robot_heading_deg'],g['physical_center_cm'],g['radius_cm'])
    print('OBJECT GEOMETRY:',json.dumps(g))
    print('EXACT RECTANGLE-CIRCLE CLEARANCE CM:',clearance(p))
    print('DIFFERENCE FROM MANUAL CM:',clearance(p)-g['measured_clearance_cm'])
    for name, scene in scenes.items():
        q=s0.evaluate_static(poses,bodies,scene)
        print(name, 'STATIC MIN:', q['minimum_margin_cm'], 'THYMIO OBJECT:',q['constraints_cm']['0:OBJECT:coca_cola'])
    # The next endpoints come from the already recorded EXP66H projection.
    for name, endpoint in [('NOMINAL', (24.38695935371538,53.805963894421836,89.01384749300607)),('AMPLIFIED',(24.389561091067172,53.862903088888444,89.01384749300607))]:
        for scene_name, scene in scenes.items():
            decision=dict(robot_id='0',action='FORWARD',candidate_accepted=True,predicted_pose=dict(zip(('x_cm','y_cm','robot_heading_deg'),endpoint)))
            q=s0.evaluate_candidate('0',poses,decision,bodies,scene)
            print(name, scene_name, 'MARGIN:',q['conservative_margin_cm'],'PASS:',q['conservative_pass'])
    q=s0.evaluate_static(poses,bodies,scenes['PHYSICAL_CENTER_HYPOTHESIS'])
    required=clearance(p)-q['constraints_cm']['0:OBJECT:coca_cola']+0.5
    print('S0 MINIMUM OBJECT CLEARANCE CM:', required)
    print('ORIGINAL GOAL CLEARANCE INTERVAL CM: 8..12')
    print('GOAL COMPATIBLE WITH UNCHANGED S0:',required<=12)
    print('OFFLINE HYPOTHESIS ONLY; ORIGINAL SUPERVISOR UNCHANGED')
    print('PHYSICAL COMMANDS SENT: 0; NAVIGATION AUTHORIZED: FALSE')

def main():
    raw=BASE.read_bytes()
    if hashlib.sha256(raw).hexdigest()!=SHA: raise RuntimeError('BASE_HASH_MISMATCH')
    r=json.loads(raw)
    assert r['result']=='PASS_ENDPOINTS_ONLY' and r['completed_pulses']=={'0':0,'1':1}
    config=json.loads((ROOT/'config/robots/physical_geometry_v42105.json').read_text())
    bodies={rid:Footprint(*(config['robots'][rid][k+'_cm'] for k in ('front','rear','left','right'))) for rid in ('0','1')}
    audit(r['rows'][-1]['robots'],bodies)

if __name__=='__main__': main()

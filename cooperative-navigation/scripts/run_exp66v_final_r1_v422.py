#!/usr/bin/env python3
"""FINAL-R1: local, supervised experimental approach candidate.
No physical release: this implementation reuses the approved feedback/decision
interfaces, binds the local witness, and prepares one-step trials. Endpoint
observations and local ruler measurements do not certify continuous bounds.
The physical command path is deliberately not exposed by this program.
"""
import argparse
import copy
import hashlib
import json
import math
from datetime import datetime
from pathlib import Path
from types import SimpleNamespace

ROOT=Path(__file__).resolve().parents[1]
EVIDENCE=ROOT/'evidencias/seguranca/v422'
RIDS=('0','1')
ASSIGN={'0':'coca_cola','1':'cup'}
KEYS=('x_cm','y_cm','robot_heading_deg')
R21_SHA='a6a4c5b6007c0e4286e16f2ab6426403d967dfcc5ab0421f73e2ed446f2fd70b'
FINAL_SHA='4f26ab28b7fd0bdf848390be815b330dce91b38aecf32823a6cda6fdf9492c2d'
LOCAL_SHA='548ae76f0ea189f2382f60d1801f8c4e62261e9627e907d9b1ee985c56d75568'
AUDIT_SHA='f696929e19833f0316473b773b23182c166bc568057fc422ddc4fb91c5d0de78'
LAST_SHA='32ca704424fac43911c5d035c10b2eb99628e923b81fc865617d431a00712f4b'
LAST='exp64_exp66v_r2_1_execute_20261213_173814_786059'
AUDIT='exp64_exp66v_final_offline_20261213_180159_472306'
# Limits inherited from the earlier experiment, NOT certified continuous bounds.
STEP=2.5
TURN=5.
MIN_CLEARANCE=10.
RESIDUAL=.5
EXTRA_BUFFER=5.
GOAL=(15.,20.)


def require(ok, reason):
    if not ok: raise RuntimeError(reason)


def sha(path): return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def verified(path, expected):
    require(sha(path)==expected,'HASH_MISMATCH:'+str(path))
    return json.loads(Path(path).read_text())


def dist(a,b): return math.hypot(a['x_cm']-b['x_cm'],a['y_cm']-b['y_cm'])


def turn(a,b): return (b-a+180)%360-180


def motion_ok(a,b):
    if not all(math.isfinite(p[k]) for p in (a,b) for k in KEYS):return False
    dx,dy=b['x_cm']-a['x_cm'],b['y_cm']-a['y_cm']
    h=math.radians(a['robot_heading_deg'])
    return (80<=a['robot_heading_deg']<=100 and 80<=b['robot_heading_deg']<=100
            and dy>0 and .3<=dx*math.cos(h)+dy*math.sin(h)<=STEP
            and math.hypot(dx,dy)<=STEP and abs(-dx*math.sin(h)+dy*math.cos(h))<=.75
            and abs(turn(a['robot_heading_deg'],b['robot_heading_deg']))<=TURN)


def validate_local(local, last):
    require(local['source_report_sha256']==LAST_SHA and local['source_final_audit_sha256']==AUDIT_SHA,
            'LOCAL_SOURCE_MISMATCH')
    require(local['result']=='OPERATOR_REFERENCE_COMPARISON_ONLY' and local['physical_release_blocked'] is True
            and local['navigation_authorized'] is False and local['physical_commands_sent']==0,
            'INVALID_LOCAL_EVIDENCE')
    require(last['result']=='INDEPENDENT_CAPS_VERIFIED' and last['cleanup_completed'] is True
            and last['error'] is None and last['attempts']==last['verified']=={'0':3,'1':0},
            'LAST_SEGMENT_NOT_VERIFIED')
    poses=last['final_observation']['robots']
    require(set(poses)==set(local['robots'])==set(RIDS),'ROBOT_SET_MISMATCH')
    for r in RIDS:
        q=local['robots'][r];p=q['estimated_pose'];ref=q['operator_reference']
        require(all(p[k]==poses[r][k] for k in KEYS),'LOCAL_POSE_MISMATCH:'+r)
        require(all(math.isfinite(ref[k]) for k in ('x_cm','y_cm','measured_gap_cm'))
                and ref['measured_gap_cm']>0,'INVALID_OPERATOR_REFERENCE:'+r)
        require(math.isclose(dist(p,ref),q['position_error_observed_cm'],abs_tol=1e-8),
                'LOCAL_ERROR_MISMATCH:'+r)
    return poses


def clearance_reach(body):
    return STEP+2*body.bounding_radius*math.sin(math.radians(TURN)/2)


def physical_witness_requirement(body):
    # Direct physical clearance is separate from the camera's position error.
    # A *verified lower bound*, not a point ruler reading, would have to cover
    # the whole-step reach, original extra+buffer, residual and 10 cm floor.
    return MIN_CLEARANCE+EXTRA_BUFFER+RESIDUAL+clearance_reach(body)


class LocalCandidate:
    """One-step experimental planner. S0 static constraints other than each
    assigned target are preserved in all original/new scenes. The target gate
    computes nominal progress and a physical-witness requirement, not an
    authorization. No assumed replacement position uncertainty is installed.
    """
    def __init__(self, bodies, s0, original, nominal):
        self.bodies=bodies;self.s0=s0;self.original=original;self.nominal=nominal
        require(set(bodies)==set(RIDS) and len(original)==2 and len(nominal)==2,'BAD_SCENES')
        require(s0.POSITION_UNCERTAINTY_CM==5. and s0.ADDITIONAL_MARGIN_CM==3.
                and s0.MINIMUM_RESIDUAL_CM==RESIDUAL and s0.SUBDIVISIONS==20
                and s0.HEADING_UNCERTAINTY_DEG=={'0':5.,'1':8.},'S0_CHANGED')
        self.exclude={f'{r}:OBJECT:{ASSIGN[r]}' for r in RIDS}
        self.expected={f'{r}:{k}' for r in RIDS for k in ('BOUNDARY','ROBOT_SEPARATION','OBJECT:coca_cola','OBJECT:cup')}
    def gaps(self,r,p):
        g={}
        for name,scene in self.nominal.items():
            o=scene[ASSIGN[r]]
            g[name]=self.bodies[r].circle_clearance(*(p[k] for k in KEYS),o['measured_center_cm'],o['nominal_radius_cm'])
        require(all(math.isfinite(x) for x in g.values()),'NONFINITE_GAP')
        return g
    def non_target(self,poses):
        out={}
        for name,scene in {**self.original,**self.nominal}.items():
            z=self.s0.evaluate_static(poses,self.bodies,scene)
            require(z['physical_motion_authorized'] is False,'UNEXPECTED_AUTHORIZATION')
            v=z['constraints_cm'];require(set(v)==self.expected and all(math.isfinite(x) for x in v.values()),'INVALID_S0_CONSTRAINTS')
            out.update({name+':'+k:x for k,x in v.items() if k not in self.exclude})
        return out
    def decision(self,model,scales,action,poses,r):
        start=poses[r];before=self.gaps(r,start)
        if all(GOAL[0]<=x<=GOAL[1] for x in before.values()):return None,'NOMINAL_BAND_REACHED_UNVERIFIED'
        if min(before.values())<GOAL[0]:return None,'NOMINAL_GAP_BELOW_BAND'
        if min(self.non_target(poses).values())<RESIDUAL:return None,'ORIGINAL_S0_NON_TARGET_STATIC'
        ends=[model.endpoint(r,start,action,k) for k in (1.,scales[r])];margins=[]
        for end in ends:
            if not motion_ok(start,end):return None,'ORIGINAL_MOTION_LIMIT'
            after=self.gaps(r,end)
            if min(after.values())<GOAL[0] or min(before[k]-after[k] for k in before)<.2:
                return None,'NOMINAL_PROGRESS_OR_FLOOR'
            dx,dy=end['x_cm']-start['x_cm'],end['y_cm']-start['y_cm'];rot=turn(start['robot_heading_deg'],end['robot_heading_deg'])
            n=self.s0.SUBDIVISIONS;allowance=(math.hypot(dx,dy)+self.bodies[r].bounding_radius*abs(math.radians(rot)))/n
            for i in range(n+1):
                p=copy.deepcopy(poses);p[r].update(x_cm=start['x_cm']+dx*i/n,y_cm=start['y_cm']+dy*i/n,robot_heading_deg=(start['robot_heading_deg']+rot*i/n)%360)
                margin=min(self.non_target(p).values())-allowance
                if margin<RESIDUAL:return None,'ORIGINAL_S0_NON_TARGET_SWEEP'
                margins.append(margin)
        return dict(robot_id=r,action='FORWARD',endpoint=ends[0],amplified_endpoint=ends[1],nominal_gaps_before_cm=before,
                    nominal_gaps_after_cm=[self.gaps(r,e) for e in ends],minimum_non_target_margin_cm=min(margins),
                    required_independent_initial_gap_lower_bound_cm=physical_witness_requirement(self.bodies[r]),
                    assumed_whole_step_reach_cm=clearance_reach(self.bodies[r]),physical_motion_authorized=False), 'CANDIDATE_ONLY'


def release_status(local):
    # Neither a small observed point error nor a declared operator reading can
    # convert the experiment into an approved continuous-motion bound.
    reasons=[]
    if local.get('reference_measurement_uncertainty_cm') is None:reasons.append('REFERENCE_MEASUREMENT_UNCERTAINTY_NOT_ESTABLISHED')
    if local.get('continuous_corridor_validated') is not True:reasons.append('CONTINUOUS_CORRIDOR_NOT_VALIDATED')
    if local.get('continuous_motion_bound_validated') is not True:reasons.append('CONTINUOUS_MOTION_BOUND_NOT_VALIDATED')
    if not local.get('heading_reference_measured'):reasons.append('ABSOLUTE_HEADING_NOT_VALIDATED')
    reasons.append('RIM_GEOMETRY_BOTTLE_AMBIGUITY_NOT_INDEPENDENTLY_RESOLVED')
    reasons.append('PHYSICAL_INTEGRATION_NOT_RELEASED')
    return reasons


def prepare():
    import run_exp66v_r2_1_coordinator_v422 as r
    import run_exp66v_final_v422 as f
    require(sha(r.__file__)==R21_SHA and sha(f.__file__)==FINAL_SHA,'BASELINE_CHANGED')
    local=verified(EVIDENCE/'EXP66V_FINAL_local_validation.json',LOCAL_SHA)
    last=verified(EVIDENCE/LAST/'summary.json',LAST_SHA)
    audit=verified(EVIDENCE/AUDIT/'summary.json',AUDIT_SHA)
    poses=validate_local(local,last)
    require(audit['result']=='FINAL_PREVIEW_ONLY_RELEASE_BLOCKED' and audit['physical_release_blocked'] is True
            and audit['script_sha256']==FINAL_SHA and audit['evidence']['all_links_match'] is True,'AUDIT_NOT_BOUND')
    _,_,scene,_,_,model,old,s0,scales,action=r.load_context(SimpleNamespace(session=EVIDENCE/f.SOURCE[0],sha256=f.SOURCE[1]))
    require(last['source_sha256']==f.SOURCE[1] and not any(scene['unresolved_counts']),'INVALID_SCENE')
    geo=f.read_verified(*f.GEO);require(geo['source_sha256']==f.SOURCE[1],'RIM_SOURCE_MISMATCH')
    corrected=copy.deepcopy(old.scenes[r.HYP[1]]);rim=copy.deepcopy(corrected)
    for name in ASSIGN.values():
        q=geo['targets'][name];require(q['nominal_occupancy_radius_cm']==corrected[name]['nominal_radius_cm'],'OCCUPANCY_CHANGED')
        rim[name]['measured_center_cm']=q['options'][0]['center_cm']
    sup=LocalCandidate(model.bodies,s0,{'ORIGINAL_'+k:v for k,v in old.scenes.items()},
                       {'RIM_REVIEWED_HYPOTHESIS':rim,'CORRECTED_CENTER_HYPOTHESIS':corrected})
    decisions={};reference_points={};witness={}
    for rid in RIDS:
        q,reason=sup.decision(model,scales,action,poses,rid)
        measured=local['robots'][rid]['operator_reference']['measured_gap_cm']
        required=physical_witness_requirement(model.bodies[rid])
        witness[rid]={'observed_gap_cm':measured,'required_verified_initial_gap_lower_bound_cm':required,
                      'observed_minus_requirement_cm':measured-required,'verified_lower_bound_cm':None,
                      'conditional_only':True,'continuous_motion_bound_validated':False}
        decisions[rid]={'reason':reason,'candidate':q}
        # Independent check positions, *not* commands or navigation waypoints.
        points=[dict(label='CURRENT',**{k:poses[rid][k] for k in KEYS})]
        if q:
            for k,e in [('MIDPOINT',q['amplified_endpoint']),('AMPLIFIED_ENDPOINT',q['amplified_endpoint'])]:
                ratio=.5 if k=='MIDPOINT' else 1.
                p=poses[rid];points.append(dict(label=k,x_cm=p['x_cm']+ratio*(e['x_cm']-p['x_cm']),
                    y_cm=p['y_cm']+ratio*(e['y_cm']-p['y_cm']),robot_heading_deg=(p['robot_heading_deg']+ratio*turn(p['robot_heading_deg'],e['robot_heading_deg']))%360))
        reference_points[rid]={'marker_height_cm':5.0 if rid=='0' else 19.45,'points':points}
        print('ROBOT:',rid,'DECISION:',json.dumps(decisions[rid],allow_nan=False),flush=True)
        print('INDEPENDENT WITNESS:',rid,json.dumps(witness[rid],allow_nan=False),flush=True)
        print('REFERENCE POINTS:',rid,json.dumps(reference_points[rid],allow_nan=False),flush=True)
    blockers=release_status(local)
    report=dict(experiment='EXP66V_FINAL_R1_LOCAL_INTEGRATION_CANDIDATE',result='LOCAL_CANDIDATE_ONLY_RELEASE_BLOCKED',
                source_sha256=f.SOURCE[1],last_report_sha256=LAST_SHA,final_audit_sha256=AUDIT_SHA,local_validation_sha256=LOCAL_SHA,
                script_sha256=sha(__file__),decisions=decisions,reference_points=reference_points,independent_witness=witness,
                release_blockers=blockers,physical_commands_sent=0,navigation_authorized=False,mission_goal_verified=False,
                continuous_bounds_certified=False,physical_release_blocked=True,notes=['Physical witness requirements are conditional on inherited assumed continuous motion bounds.','No physical executor is invoked.','Reference points are for validation only.'])
    out=EVIDENCE/('exp64_exp66v_final_r1_prepare_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'));out.mkdir(mode=0o700)
    p=out/'summary.json';p.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print('RELEASE BLOCKERS:',json.dumps(blockers),flush=True)
    print('RESULT:',report['result'],'REPORT:',p,'SHA256:',sha(p),flush=True)


def check():
    class Body:
        bounding_radius=8.
        def circle_clearance(self,x,y,h,c,r):return math.dist((x,y),c)-5-r
    class S0:
        POSITION_UNCERTAINTY_CM=5.;ADDITIONAL_MARGIN_CM=3.;MINIMUM_RESIDUAL_CM=.5;SUBDIVISIONS=20;HEADING_UNCERTAINTY_DEG={'0':5.,'1':8.}
        def evaluate_static(self,poses,bodies,scene):
            v={f'{r}:{k}':20. for r in RIDS for k in ('BOUNDARY','ROBOT_SEPARATION','OBJECT:coca_cola','OBJECT:cup')}
            v['0:OBJECT:coca_cola']=-1.;v['1:OBJECT:cup']=-1.
            return dict(constraints_cm=v,physical_motion_authorized=False)
    class Model:
        def endpoint(self,r,p,a,k):return dict(p,y_cm=p['y_cm']+1.4*k)
    b={r:Body() for r in RIDS};s0=S0();m=Model();scales=dict.fromkeys(RIDS,1.1)
    scene={'coca_cola':{'measured_center_cm':[20,50],'nominal_radius_cm':3},'cup':{'measured_center_cm':[70,50],'nominal_radius_cm':5}}
    s=LocalCandidate(b,s0,{'raw':scene,'old_corrected':scene},{'rim':scene,'corrected':scene})
    p={'0':dict(x_cm=20.,y_cm=10.,robot_heading_deg=90.),'1':dict(x_cm=70.,y_cm=10.,robot_heading_deg=90.)}
    d,reason=s.decision(m,scales,'FORWARD',p,'0');assert reason=='CANDIDATE_ONLY' and d['physical_motion_authorized'] is False
    assert p['0']['y_cm']==10.
    assert len(s.non_target(p))==24
    assert all(v==20. for v in s.non_target(p).values())
    assert physical_witness_requirement(b['0'])>18.
    assert motion_ok(p['0'],m.endpoint('0',p['0'],'FORWARD',1.))
    assert not motion_ok(p['0'],dict(p['0'],y_cm=13.))
    q=copy.deepcopy(p);q['0']['y_cm']=24.;assert s.decision(m,scales,'FORWARD',q,'0')[1]=='NOMINAL_BAND_REACHED_UNVERIFIED'
    q['0']['y_cm']=31.;assert s.decision(m,scales,'FORWARD',q,'0')[1]=='NOMINAL_GAP_BELOW_BAND'
    old=s0.evaluate_static
    for key in ('0:BOUNDARY','1:ROBOT_SEPARATION','0:OBJECT:cup','1:OBJECT:coca_cola'):
        def bad(*a,key=key):
            z=old(*a);z['constraints_cm'][key]=0.;return z
        s0.evaluate_static=bad;assert s.decision(m,scales,'FORWARD',p,'0')[1]=='ORIGINAL_S0_NON_TARGET_STATIC'
    s0.evaluate_static=old
    assert 'CONTINUOUS_MOTION_BOUND_NOT_VALIDATED' in release_status({})
    assert 'PHYSICAL_INTEGRATION_NOT_RELEASED' in release_status(dict(continuous_motion_bound_validated=True,continuous_corridor_validated=True,heading_reference_measured=True,reference_measurement_uncertainty_cm=.1))
    print('FINAL-R1 CONTRACTS: 15/15 PASS (synthetic only)',flush=True)


def main():
    ap=argparse.ArgumentParser(description=__doc__);g=ap.add_mutually_exclusive_group(required=True)
    g.add_argument('--check',action='store_true');g.add_argument('--prepare',action='store_true');g.add_argument('--execute',action='store_true')
    a=ap.parse_args()
    if a.execute:raise SystemExit('FINAL_R1_PHYSICAL_RELEASE_BLOCKED: independent continuous evidence required; no motor connection made')
    check()
    if a.prepare:prepare()

if __name__=='__main__':main()

#!/usr/bin/env python3
"""EXP66V-FINAL: evidence audit and assigned-target approach preview.
No physical mode, motor calls, network or camera acquisition. A new model, not
an amendment to R2.1 or permission to move. All proposed bounds are assumptions.
"""
import argparse
import copy
import hashlib
import json
import math
import statistics
from datetime import datetime
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
EVIDENCE = ROOT / 'evidencias/seguranca/v422'
RIDS = ('0', '1')
KEYS = ('x_cm', 'y_cm', 'robot_heading_deg')
ASSIGN = {'0': 'coca_cola', '1': 'cup'}
R21_SHA = 'a6a4c5b6007c0e4286e16f2ab6426403d967dfcc5ab0421f73e2ed446f2fd70b'
SOURCE = ('exp64_exp66t_preflight_20261213_173446_469179', '0e1936b8e7e8c46948e1341727c38eb4f2f54347ed2c9b14f26056654ccd5884')
GEO = ('exp64_exp66v_rim_geometry_20261213_174609_314686', '3a689dd1de8f528d39c8f41ed13678c32cb56ebbccf58a2bbbf1da65adccbbde')
REPORTS = (
 ('exp64_exp66v_r1_execute_20261213_171027_794354', '6360f6978183ffd97507f8d3e0a71ddcb51df77d1a509aa8fa188103a70acb6c', (1,1)),
 ('exp64_exp66v_r2_execute_20261213_171709_376884', 'a997211624ba3d8bf7b271368ded9d2afacaee4ac0294a91d9c1eb7cdba69069', (5,5)),
 ('exp64_exp66v_r2_execute_20261213_172144_168583', '3795daf7df4a20e943acb206e2984398fd5e0f1fdc9dc22d03ce9b731852aa3c', (5,5)),
 ('exp64_exp66v_r2_1_execute_20261213_173122_299094', '7a431dd837a7ee556cdda970350b3bd51198cd6e8ecaf400ca91875c71d9d943', (5,0)),
 ('exp64_exp66v_r2_1_execute_20261213_173814_786059', '32ca704424fac43911c5d035c10b2eb99628e923b81fc865617d431a00712f4b', (3,0)),
)
# User's independent local readings; used only for a comparison, never planning.
MEASURED = {'0': 23., '1': 24.}
GOAL = (15.,20.)
ROBOT_U = 5.
MAX_STEP = 2.5
MAX_TURN = 5.
MIN_CLEARANCE = 10.
MIN_MARGIN = .5
EXTRA = 2.
BUFFER = 3.


def require(ok, msg):
    if not ok: raise RuntimeError(msg)


def digest(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def read_verified(name, expected):
    p = EVIDENCE/name/'summary.json'
    require(digest(p)==expected, 'HASH_MISMATCH:'+name)
    return json.loads(p.read_text())


def angle(a,b):
    return (b-a+180)%360-180


def motion(a,b):
    require(all(math.isfinite(p[k]) for p in (a,b) for k in KEYS), 'NONFINITE_POSE')
    dx,dy=b['x_cm']-a['x_cm'],b['y_cm']-a['y_cm']
    h=math.radians(a['robot_heading_deg'])
    return dict(distance_cm=math.hypot(dx,dy),longitudinal_cm=dx*math.cos(h)+dy*math.sin(h),lateral_cm=-dx*math.sin(h)+dy*math.cos(h),rotation_deg=angle(a['robot_heading_deg'],b['robot_heading_deg']))


def motion_ok(a,b):
    q=motion(a,b)
    return (.3<=q['longitudinal_cm']<=MAX_STEP and q['distance_cm']<=MAX_STEP and abs(q['lateral_cm'])<=.75 and abs(q['rotation_deg'])<=MAX_TURN and b['y_cm']>a['y_cm'] and 80<=a['robot_heading_deg']<=100 and 80<=b['robot_heading_deg']<=100)


def extent(radius, degrees):
    return 2*radius*math.sin(math.radians(abs(degrees))/2)


def summarize(values):
    return dict(n=len(values),minimum=min(values),maximum=max(values),mean=statistics.mean(values),stdev=statistics.stdev(values) if len(values)>1 else None)


def empirical(r, model, action):
    data=[]; links=[]; samples={i:[] for i in RIDS}; missed={'ack':0,'done':0}; previous=None
    for n,(name,sha,caps) in enumerate(REPORTS):
        q=read_verified(name,sha)
        if n==0: r.validate_r1(q)
        else: r.validate_previous(q,REPORTS[0][1],q['final_observation']['robots'],R21_SHA)
        counts=dict(zip(RIDS,caps))
        require(q['attempts']==q['verified']==counts and len(q['actions'])==sum(caps),'COUNT_MISMATCH:'+name)
        if n>=3: require(q['previous_sha256']==REPORTS[n-1][1],'CHAIN_MISMATCH:'+name)
        if previous is not None:
            close=r.pose_close(previous,q['initial_observation']['robots'])
            links.append(dict(previous=REPORTS[n-1][0],current=name,poses_match=close))
        previous=q['final_observation']['robots']
        for a in q['actions']:
            rid=a['robot_id']; require(a['action']=='FORWARD' and a['result']=='PASS','ACTION_NOT_VERIFIED')
            b=a['before']['robots']; x=a['after1']['robots']; y=a['after2']['robots']
            m=motion(b[rid],y[rid]); predicted=model.endpoint(rid,b[rid],action,1.)
            m['endpoint_error_cm']=math.hypot(predicted['x_cm']-y[rid]['x_cm'],predicted['y_cm']-y[rid]['y_cm'])
            m['heading_error_deg']=abs(angle(predicted['robot_heading_deg'],y[rid]['robot_heading_deg']))
            m['post_stop_jitter_cm']=motion(x[rid],y[rid])['distance_cm']
            other='1' if rid=='0' else '0'
            m['peer_drift_cm']=motion(b[other],y[other])['distance_cm']
            m['within_original_motion_envelope']=motion_ok(b[rid],y[rid])
            m['segment']=name; samples[rid].append(m)
            if rid=='0':
                require(a['movement']['ack_persisted'] is True and a['movement']['done_persisted'] is True,'PERSISTENT_CONFIRMATION_MISSING')
                # Event presence keys differ between versions. Do not infer missing keys.
                for event in ('ack','done'):
                    key=event+'_event_received'
                    if a['movement'].get(key) is False:missed[event]+=1
        data.append(q)
    require([len(samples[i]) for i in RIDS]==[19,11],'EXPECTED_30_ACTIONS')
    stats={i:{k:summarize([a[k] for a in samples[i]]) for k in ('distance_cm','longitudinal_cm','lateral_cm','rotation_deg','endpoint_error_cm','heading_error_deg','post_stop_jitter_cm','peer_drift_cm')} for i in RIDS}
    return dict(samples=samples,statistics=stats,links=links,all_links_match=all(x['poses_match'] for x in links),all_observed_endpoints_within_original_limits=all(a['within_original_motion_envelope'] for v in samples.values() for a in v),observations_only=True),data[-1]


class FinalSupervisor:
    """Experimental: retain raw/corrected S0 for boundary, pair and nonassigned objects.
    For assigned objects only, evaluate explicit conditional uncertainty envelopes.
    The rim selection is a reviewed research hypothesis; it is not certified.
    """
    def __init__(self, bodies, s0, original, nominal, object_u):
        self.bodies=bodies;self.s0=s0;self.original=original;self.nominal=nominal
        require(set(bodies)==set(RIDS) and len(original)==2 and len(nominal)==2,'BAD_SCENES')
        require(math.isfinite(object_u) and object_u>=0,'INVALID_OBJECT_UNCERTAINTY')
        require(s0.POSITION_UNCERTAINTY_CM==5. and s0.ADDITIONAL_MARGIN_CM==3. and s0.MINIMUM_RESIDUAL_CM==.5 and s0.SUBDIVISIONS==20 and s0.HEADING_UNCERTAINTY_DEG=={'0':5.,'1':8.},'S0_CHANGED')
        self.object_u=object_u
        self.angular={i:extent(bodies[i].bounding_radius,s0.HEADING_UNCERTAINTY_DEG[i]) for i in RIDS}
        self.err={i:ROBOT_U+object_u+self.angular[i] for i in RIDS}

    def gaps(self, rid, pose):
        out={}
        for name,scene in self.nominal.items():
            q=scene[ASSIGN[rid]]
            out[name]=self.bodies[rid].circle_clearance(*(pose[k] for k in KEYS),q['measured_center_cm'],q['nominal_radius_cm'])
        require(all(math.isfinite(v) for v in out.values()),'NONFINITE_GAP')
        return out

    def goal(self,rid,pose):
        g=list(self.gaps(rid,pose).values());e=self.err[rid]
        # Uninflated estimated gaps for goal; robust interval is separate.
        lo,hi=min(g),max(g)
        return dict(nominal_gaps_cm=self.gaps(rid,pose),conditional_interval_cm=[lo-e,hi+e],nominal_in_band=GOAL[0]<=lo and hi<=GOAL[1],conditional_interval_in_band=GOAL[0]<=lo-e and hi+e<=GOAL[1],mission_goal_verified=False)

    def non_target(self,poses):
        result={}
        exclude={f'{r}:OBJECT:{ASSIGN[r]}' for r in RIDS}
        expected={f'{r}:BOUNDARY' for r in RIDS}|{f'{r}:ROBOT_SEPARATION' for r in RIDS}|{f'{r}:OBJECT:{name}' for r in RIDS for name in ASSIGN.values()}
        # Preserve original constraints and add alternative scene checks.
        for name,scene in {**self.original,**self.nominal}.items():
            q=self.s0.evaluate_static(poses,self.bodies,scene)
            require(q['physical_motion_authorized'] is False,'UNEXPECTED_AUTHORIZATION')
            v=q['constraints_cm'];require(set(v)==expected and all(math.isfinite(x) for x in v.values()),'INVALID_S0_CONSTRAINTS')
            result.update({name+':'+k:x for k,x in v.items() if k not in exclude})
        return result

    def target_static(self,poses):
        # Assigned target: 5 cm robot error + conditional target error +
        # heading error, 2 cm extra, 3 cm buffer. Whole-step displacement
        # is evaluated separately at the start; no double-counting claimed.
        return {r:min(self.gaps(r,poses[r]).values())-self.err[r]-max(MIN_CLEARANCE,EXTRA+BUFFER+MIN_MARGIN) for r in RIDS}

    def candidate(self,model,scales,action,poses,rid):
        start=poses[rid]
        if self.goal(rid,start)['nominal_in_band']:return None,'NOMINAL_BAND_REACHED_UNVERIFIED'
        if min(self.target_static(poses).values())<0:return None,'TARGET_STATIC_CLEARANCE'
        if min(self.non_target(poses).values())<MIN_MARGIN:return None,'ORIGINAL_S0_NON_TARGET_STATIC'
        # Conditional whole-step reach: applies to every possible intermediate
        # pose only IF the assumed 2.5 cm/5 deg bounds hold throughout the action.
        # The 30 endpoint observations do NOT establish that continuous bound.
        reach=MAX_STEP+extent(self.bodies[rid].bounding_radius,MAX_TURN)
        before=self.gaps(rid,start)
        lower=min(before.values())-self.err[rid]-reach
        if lower<MIN_CLEARANCE:return None,'CONDITIONAL_WHOLE_STEP_CLEARANCE'
        ends=[model.endpoint(rid,start,action,k) for k in (1.,scales[rid])]
        margins=[]
        for end in ends:
            if not motion_ok(start,end):return None,'ORIGINAL_MOTION_LIMIT'
            after=self.gaps(rid,end)
            if min(after.values())<GOAL[0] or min(before[k]-after[k] for k in before)<.2:return None,'GOAL_FLOOR_OR_PROGRESS'
            dx,dy=end['x_cm']-start['x_cm'],end['y_cm']-start['y_cm'];rot=angle(start['robot_heading_deg'],end['robot_heading_deg'])
            n=self.s0.SUBDIVISIONS
            allowance=(math.hypot(dx,dy)+self.bodies[rid].bounding_radius*abs(math.radians(rot)))/n
            for i in range(n+1):
                p=copy.deepcopy(poses);p[rid].update(x_cm=start['x_cm']+dx*i/n,y_cm=start['y_cm']+dy*i/n,robot_heading_deg=(start['robot_heading_deg']+rot*i/n)%360)
                margin=min(self.non_target(p).values())-allowance
                if margin<MIN_MARGIN:return None,'ORIGINAL_S0_NON_TARGET_SWEEP'
                margins.append(margin)
                if min(self.target_static(p).values())<0:return None,'TARGET_STATIC_CLEARANCE'
        return dict(robot_id=rid,action='FORWARD',endpoint=ends[0],amplified_endpoint=ends[1],conditional_minimum_target_gap_cm=lower,minimum_non_target_margin_cm=min(margins),physical_motion_authorized=False),'EXPERIMENTAL_PREVIEW_ONLY'


def plan(sup,model,scales,action,initial,cap=5):
    poses=copy.deepcopy(initial);counts=dict.fromkeys(RIDS,0);steps=[];blocks={}
    for _ in range(cap*2):
        progressed=False
        for rid in RIDS:
            if counts[rid]>=cap:continue
            d,reason=sup.candidate(model,scales,action,poses,rid)
            if d is None:blocks[rid]=reason;continue
            blocks.pop(rid,None);steps.append(d);poses[rid].update(d['endpoint']);counts[rid]+=1;progressed=True
        if not progressed:break
    return dict(counts=counts,steps=steps,blocks=blocks,final_poses=poses,initial_goals={r:sup.goal(r,initial[r]) for r in RIDS},final_goals={r:sup.goal(r,poses[r]) for r in RIDS},navigation_authorized=False,mission_goal_verified=False)


def audit():
    import run_exp66v_r2_1_coordinator_v422 as r
    require(digest(r.__file__)==R21_SHA,'R2_1_BASELINE_CHANGED')
    _,_,scene,_,_,model,old,s0,scales,action=r.load_context(SimpleNamespace(session=EVIDENCE/SOURCE[0],sha256=SOURCE[1]))
    require(not any(scene['unresolved_counts']),'UNRESOLVED_OBJECTS_IN_SOURCE')
    evidence,last=empirical(r,model,action)
    require(last['source_sha256']==SOURCE[1],'LAST_SOURCE_MISMATCH')
    geo=read_verified(*GEO)
    require(geo['source_sha256']==SOURCE[1] and geo['source_session']==SOURCE[0] and geo['result']=='OFFLINE_RIM_HYPOTHESES_ONLY' and geo['navigation_authorized'] is False and geo['physical_commands_sent']==0,'GEO_SOURCE_MISMATCH')
    # Explicit reviewed candidate index; no automatic ambiguity suppression.
    require(geo['targets']['coca_cola']['status']=='AMBIGUOUS_OR_UNSTABLE' and geo['targets']['cup']['status']=='UNIQUE_REPEATABLE_HYPOTHESIS','UNEXPECTED_RIM_STATUS')
    corrected=copy.deepcopy(old.scenes[r.HYP[1]]);rim=copy.deepcopy(corrected)
    for name in ASSIGN.values():
        q=geo['targets'][name];o=q['options'][0]
        require(q['nominal_occupancy_radius_cm']==corrected[name]['nominal_radius_cm'],'OCCUPANCY_RADIUS_CHANGED')
        rim[name]['measured_center_cm']=o['center_cm']
    poses=last['final_observation']['robots']; nominal={'RIM_REVIEWED_HYPOTHESIS':rim,'CORRECTED_CENTER_HYPOTHESIS':corrected}
    # Avoid key collisions so original raw AND corrected constraints are retained.
    original={'ORIGINAL_'+k:v for k,v in old.scenes.items()}
    sup=FinalSupervisor(model.bodies,s0,original,nominal,2.)
    comparison={r:{'measured_cm':MEASURED[r],'nominal':sup.gaps(r,poses[r]),'original':old.gaps(r,poses[r])} for r in RIDS}
    for rid in RIDS:
        print('OBSERVED MOTION:',rid,json.dumps(evidence['statistics'][rid],allow_nan=False),flush=True)
        print('LOCAL DISTANCE CHECK:',rid,json.dumps(comparison[rid]),flush=True)
    print('CONTINUITY:',json.dumps(evidence['links']),flush=True)
    # Explicit stress case, not a measured/certified object-position bound.
    scenarios=[]
    for u in (5.,2.,1.):
        q=plan(FinalSupervisor(model.bodies,s0,original,nominal,u),model,scales,action,poses)
        q['assumed_target_error_cm']=u;scenarios.append(q)
        print('FINAL PREVIEW:',json.dumps({k:v for k,v in q.items() if k not in ('steps','final_poses')},allow_nan=False),flush=True)
    report=dict(experiment='EXP66V_FINAL_OFFLINE',result='FINAL_PREVIEW_ONLY_RELEASE_BLOCKED',source_sha256=SOURCE[1],geometry_sha256=GEO[1],script_sha256=digest(__file__),source_reports=[dict(name=n,sha256=s,caps=c) for n,s,c in REPORTS],evidence=evidence,local_distance_comparison=comparison,scenarios=scenarios,assumptions=dict(robot_position_cm=ROBOT_U,whole_step_translation_cm=MAX_STEP,whole_step_rotation_deg=MAX_TURN,minimum_actual_clearance_cm=MIN_CLEARANCE,nominal_goal_band_cm=list(GOAL),rim_selection='reviewed option 0; bottle ambiguity remains; not an automatic selection'),physical_commands_sent=0,navigation_authorized=False,mission_goal_verified=False,continuous_bounds_certified=False,physical_release_blocked=True,release_blockers=['Object center error not independently bounded; bottle rim ambiguous','Robot pose and continuous motion error bounds not certified by endpoint samples','No live target tracking or physical integration of this experimental supervisor','Physical goal requires independent verification; nominal goal is not physical arrival'])
    folder=EVIDENCE/('exp64_exp66v_final_offline_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'));folder.mkdir(mode=0o700)
    path=folder/'summary.json';path.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print('RESULT:',report['result'],'REPORT:',path,'SHA256:',digest(path),flush=True)


def check():
    class Body:
        bounding_radius=8.
        def circle_clearance(self,x,y,h,c,r):return math.dist((x,y),c)-5-r
    class S0:
        POSITION_UNCERTAINTY_CM=5.;ADDITIONAL_MARGIN_CM=3.;MINIMUM_RESIDUAL_CM=.5;SUBDIVISIONS=20;HEADING_UNCERTAINTY_DEG={'0':5.,'1':8.}
        def evaluate_static(self,poses,bodies,scene):
            v={f'{r}:{k}':20. for r in RIDS for k in ('BOUNDARY','ROBOT_SEPARATION','OBJECT:coca_cola','OBJECT:cup')}
            # Original assigned target blocks, but other constraints are preserved.
            v['0:OBJECT:coca_cola']=-1.;v['1:OBJECT:cup']=-1.
            return dict(constraints_cm=v,physical_motion_authorized=False)
    class Model:
        def endpoint(self,r,p,a,k):return dict(p,y_cm=p['y_cm']+1.4*k)
    s0=S0();bodies={r:Body() for r in RIDS};m=Model();scales=dict.fromkeys(RIDS,1.1)
    scenes={'a':{'coca_cola':{'measured_center_cm':[20,50],'nominal_radius_cm':3},'cup':{'measured_center_cm':[70,50],'nominal_radius_cm':5}},'b':{'coca_cola':{'measured_center_cm':[20,50.2],'nominal_radius_cm':3},'cup':{'measured_center_cm':[70,50.2],'nominal_radius_cm':5}}}
    original={'old_'+k:v for k,v in scenes.items()};p={'0':dict(x_cm=20.,y_cm=10.,robot_heading_deg=90.),'1':dict(x_cm=70.,y_cm=10.,robot_heading_deg=90.)}
    s=FinalSupervisor(bodies,s0,original,scenes,2.)
    assert motion_ok(p['0'],m.endpoint('0',p['0'],'FORWARD',1.))
    assert not motion_ok(p['0'],dict(p['0'],y_cm=13.))
    assert not motion_ok(p['0'],dict(p['0'],robot_heading_deg=96.,y_cm=11.))
    assert extent(8.,0)==0
    assert len(s.non_target(p))==24
    assert all(v==20 for v in s.non_target(p).values())
    q=plan(s,m,scales,'FORWARD',p,2);assert q['counts']=={'0':2,'1':2}
    assert p['0']['y_cm']==10 and all(a['physical_motion_authorized'] is False for a in q['steps'])
    close=copy.deepcopy(p);close['0']['y_cm']=22.;g=s.goal('0',close['0']);assert g['nominal_in_band'] is False
    # Increasing assumed uncertainty must not change nominal arrival.
    s2=FinalSupervisor(bodies,s0,original,scenes,5.)
    assert s.goal('0',close['0'])['nominal_gaps_cm']==s2.goal('0',close['0'])['nominal_gaps_cm']
    assert s2.goal('0',close['0'])['conditional_interval_cm'][0]<g['conditional_interval_cm'][0]
    near=copy.deepcopy(p);near['0']['y_cm']=26.;assert s.candidate(m,scales,'FORWARD',near,'0')[0] is None
    old=s0.evaluate_static
    def blocked(*a):
        v=old(*a);v['constraints_cm']['0:BOUNDARY']=-1.;return v
    s0.evaluate_static=blocked;assert s.candidate(m,scales,'FORWARD',p,'0')[1]=='ORIGINAL_S0_NON_TARGET_STATIC'
    assert not q['navigation_authorized'] and not q['mission_goal_verified']
    print('EXP66V-FINAL CONTRACTS: 14/14 PASS (synthetic only)')


def main():
    ap=argparse.ArgumentParser(description=__doc__);g=ap.add_mutually_exclusive_group(required=True);g.add_argument('--check',action='store_true');g.add_argument('--audit',action='store_true');a=ap.parse_args()
    check()
    if a.audit:audit()


if __name__=='__main__':main()

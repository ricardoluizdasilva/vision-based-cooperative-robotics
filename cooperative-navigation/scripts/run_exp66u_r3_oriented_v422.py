#!/usr/bin/env python3
"""EXP66U-R3: offline oriented-footprint comparison. Never controls hardware.
Replace only the robot separation model in a NEW hypothetical supervisor.
Keep the original S0 boundary/object constraints, numerical buffers and R3
rotation envelopes. This is NOT a physical authorization or certified bound.
"""
import argparse
import copy
import json
import math
from functools import lru_cache
from pathlib import Path
from datetime import datetime

RIDS = ('0', '1')
KEYS = ('x_cm', 'y_cm', 'robot_heading_deg')
ASSIGN = {'0': 'coca_cola', '1': 'cup'}


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def dot(a,b):
    return a[0]*b[0]+a[1]*b[1]


def sub(a,b):
    return a[0]-b[0], a[1]-b[1]


def point_segment(p,a,b):
    d=sub(b,a); n=dot(d,d)
    require(n>0, 'DEGENERATE_EDGE')
    t=max(0.,min(1.,dot(sub(p,a),d)/n))
    return math.dist(p,(a[0]+t*d[0],a[1]+t*d[1]))


def rectangle_gap(a,b):
    """Euclidean boundary distance for disjoint convex rectangles; 0 on overlap."""
    require(len(a)==len(b)==4 and all(math.isfinite(x) for p in (*a,*b) for x in p),'INVALID_RECTANGLE')
    disjoint=False
    for poly in (a,b):
        for i in range(4):
            e=sub(poly[(i+1)%4],poly[i]); axis=(-e[1],e[0])
            require(dot(axis,axis)>0,'DEGENERATE_RECTANGLE')
            x=[dot(v,axis) for v in a]; y=[dot(v,axis) for v in b]
            if max(x)<min(y) or max(y)<min(x):disjoint=True
    if not disjoint:return 0.
    return min(point_segment(p,q[i],q[(i+1)%4]) for pp,q in ((a,b),(b,a)) for p in pp for i in range(4))


def angular(body, degrees):
    return 2*body.bounding_radius*math.sin(math.radians(degrees)/2)


def state_values(poses):
    return tuple(float(poses[r][k]) for r in RIDS for k in KEYS)


def state_from(values):
    return {r:dict(zip(KEYS,values[3*i:3*i+3])) for i,r in enumerate(RIDS)}


class OrientedSupervisor:
    def __init__(self, bodies, scenes, s0, rotation_limits):
        self.bodies=bodies; self.scenes=scenes; self.s0=s0; self.rotation_limits=rotation_limits
        require(set(bodies)==set(RIDS) and len(scenes)==2,'INVALID_MODEL')
        require(s0.POSITION_UNCERTAINTY_CM==5. and s0.ADDITIONAL_MARGIN_CM==3. and s0.MINIMUM_RESIDUAL_CM==.5 and s0.SUBDIVISIONS==20,'S0_PARAMETERS_CHANGED')
        require(s0.HEADING_UNCERTAINTY_DEG=={'0':5.,'1':8.},'S0_HEADING_CHANGED')
        self.minimum=s0.MINIMUM_RESIDUAL_CM
        self.angular={r:angular(bodies[r],s0.HEADING_UNCERTAINTY_DEG[r]) for r in RIDS}
        # Original pair buffer excluding circumscribed radii: 2*5+2+2.5+2*3.
        # Add BOTH angular allowances now that orientation matters.
        self.pair_buffer=2*s0.POSITION_UNCERTAINTY_CM+2.+2.5+2*s0.ADDITIONAL_MARGIN_CM+sum(self.angular.values())

    def compare(self, poses):
        return copy.deepcopy(self._compare(state_values(poses)))

    @lru_cache(maxsize=40000)
    def _compare(self, values):
        poses=state_from(values)
        corners={r:self.bodies[r].corners(*(poses[r][k] for k in KEYS)) for r in RIDS}
        gap=rectangle_gap(corners['0'],corners['1'])
        separation=gap-self.pair_buffer
        old={}; new={}
        for name,targets in self.scenes.items():
            old[name]=self.s0.evaluate_static(poses,self.bodies,targets)['constraints_cm']
            expected={f'{r}:BOUNDARY' for r in RIDS}|{f'{r}:ROBOT_SEPARATION' for r in RIDS}|{f'{r}:OBJECT:{obj}' for r in RIDS for obj in targets}
            require(set(old[name])==expected and all(math.isfinite(v) for v in old[name].values()),'INVALID_S0_CONSTRAINTS')
            new[name]=dict(old[name])
            for r in RIDS:new[name][f'{r}:ROBOT_SEPARATION']=separation
        minimum=min(v for c in new.values() for v in c.values())
        return dict(original=old,oriented=new,nominal_polygon_gap_cm=gap,pair_buffer_cm=self.pair_buffer,
                    minimum_margin_cm=minimum,original_minimum_margin_cm=min(v for c in old.values() for v in c.values()),
                    dominant_constraint=min(((n,k) for n,c in new.items() for k in c),key=lambda nk:new[nk[0]][nk[1]]))

    def static(self, poses):
        m=self._compare(state_values(poses))['minimum_margin_cm']
        return m>=self.minimum,m

    def sweep(self, rid, poses, label, ends):
        """Use legacy forward envelope/corridor and R3 bounds without old pair circles."""
        start=poses[rid]; body=self.bodies[rid]; margins=[]
        for end in ends:
            dx,dy=end['x_cm']-start['x_cm'],end['y_cm']-start['y_cm']
            rot=(end['robot_heading_deg']-start['robot_heading_deg']+180)%360-180
            d=math.hypot(dx,dy)
            if label=='FORWARD':
                h=math.radians(start['robot_heading_deg']); longitudinal=dx*math.cos(h)+dy*math.sin(h); lateral=-dx*math.sin(h)+dy*math.cos(h)
                if not (.3<=longitudinal<=2.5 and d<=2.5 and abs(lateral)<=.75 and abs(rot)<=5 and dy>0 and 80<=start['robot_heading_deg']<=100 and 80<=end['robot_heading_deg']<=100):return None,'LEGACY_MOTION_LIMIT'
                n=self.s0.SUBDIVISIONS
                allowance=(d+body.bounding_radius*abs(math.radians(rot)))/n
                for i in range(n+1):
                    p=dict(poses);p[rid]=dict(x_cm=start['x_cm']+dx*i/n,y_cm=start['y_cm']+dy*i/n,robot_heading_deg=(start['robot_heading_deg']+rot*i/n)%360)
                    margins.append(self.static(p)[1]-allowance)
            else:
                lo,hi,translation=self.rotation_limits[(rid,label)]
                if not (lo<=rot<=hi and d<=translation):return None,'ROTATION_ENDPOINT_LIMIT'
                allowance=translation+2*body.bounding_radius*math.sin(math.radians(max(abs(lo),abs(hi)))/2)
                q=self._compare(state_values(poses))['oriented']
                margins.extend(v-(allowance if k.startswith(rid+':') or k.endswith(':ROBOT_SEPARATION') else 0.) for c in q.values() for k,v in c.items())
            p=dict(poses);p[rid]=end
            margins.append(self.static(p)[1])
        m=min(margins)
        return (m,'ACCEPTED_HYPOTHESIS') if m>=self.minimum else (None,'ORIENTED_S0_MARGIN')

    def target_floors(self):
        # S0 target clearance = 2*5 + 2 + 2.5 + angular + 3 + .5.
        # These are lower bounds under the V422 term; legacy may be stricter.
        return {r:2*self.s0.POSITION_UNCERTAINTY_CM+2.+2.5+self.angular[r]+self.s0.ADDITIONAL_MARGIN_CM+self.minimum for r in RIDS}


def self_test():
    from types import SimpleNamespace
    from dataclasses import dataclass
    @dataclass(frozen=True)
    class Body:
        front:float; rear:float; left:float; right:float
        @property
        def bounding_radius(self):return math.hypot(max(self.front,self.rear),max(self.left,self.right))
        def corners(self,x,y,h):
            c=math.cos(math.radians(h));s=math.sin(math.radians(h))
            return [(x+f*c-l*s,y+f*s+l*c) for f,l in ((self.front,self.left),(self.front,-self.right),(-self.rear,-self.right),(-self.rear,self.left))]
    a=Body(5.6,5.2,5.5,5.5);b=Body(10.8,12.7,8.,8.)
    p=a.corners(0,0,90);q=b.corners(43,0,90)
    assert math.isclose(rectangle_gap(p,q),29.5)
    assert rectangle_gap(p,b.corners(0,0,90))==0
    assert math.isclose(rectangle_gap(p,q),rectangle_gap(q,p))
    assert math.isclose(rectangle_gap(p,b.corners(13.5,0,90)),0,abs_tol=1e-10)
    assert math.isclose(point_segment((2,2),(0,0),(1,0)),math.sqrt(5))
    scenes={'a':{'cup':{},'coca_cola':{}},'b':{'cup':{},'coca_cola':{}}}
    def static(poses,bodies,targets):
        return {'constraints_cm':{f'{r}:{k}':v for r in RIDS for k,v in [('BOUNDARY',10.),('ROBOT_SEPARATION',.1),('OBJECT:cup',7.),('OBJECT:coca_cola',6.)]}}
    s0=SimpleNamespace(POSITION_UNCERTAINTY_CM=5.,ADDITIONAL_MARGIN_CM=3.,MINIMUM_RESIDUAL_CM=.5,SUBDIVISIONS=20,HEADING_UNCERTAINTY_DEG={'0':5.,'1':8.},evaluate_static=static)
    sup=OrientedSupervisor({'0':a,'1':b},scenes,s0,{})
    poses={'0':dict(x_cm=0.,y_cm=0.,robot_heading_deg=90.),'1':dict(x_cm=43.,y_cm=0.,robot_heading_deg=90.)}
    audit=sup.compare(poses)
    assert audit['minimum_margin_cm']>.5 and audit['original_minimum_margin_cm']==.1
    assert audit['oriented']['a']['0:OBJECT:cup']==7. and audit['oriented']['a']['1:BOUNDARY']==10.
    assert all(v>12. for v in sup.target_floors().values())
    assert sup.pair_buffer>20.5
    assert not sup.static({'0':poses['0'],'1':poses['0']})[0]
    assert sup.sweep('0',poses,'FORWARD',[dict(x_cm=0.,y_cm=1.4,robot_heading_deg=90.)])[0]>.5
    assert sup.sweep('0',poses,'FORWARD',[dict(x_cm=0.,y_cm=-1.4,robot_heading_deg=90.)])[0] is None
    print('EXP66U-R3 ORIENTED GEOMETRY CONTRACTS: 12/12 PASS (synthetic only)')


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--check',action='store_true');ap.add_argument('--session',type=Path);ap.add_argument('--sha256')
    ap.add_argument('--previous',type=Path);ap.add_argument('--previous-sha256');ap.add_argument('--max-per-robot',type=int,default=80);ap.add_argument('--width',type=int,default=8);ap.add_argument('--depth',type=int,default=100)
    a=ap.parse_args();self_test()
    if a.check:return 0
    require(a.session is not None and a.sha256 and 1<=a.max_per_robot<=100 and 1<=a.width<=32 and 1<=a.depth<=200,'INVALID_ARGUMENTS')
    import run_exp66u_catalog_plan_v422 as u
    import run_exp66u_r2_search_v422 as r2
    import run_exp66l_r3_coordinator_v422 as r3
    from run_exp66j_offline import SCALES
    from src.navigation.incremental_controller import Action
    from src.navigation import conservative_supervisor_v422 as s0
    from rotation_envelope_exp66_r3_v422 import LIMITS,evaluate_rotation
    scene=u.read_scene(a.session.resolve(),a.sha256)
    planner,_,_=r3.prepare_offline();model=planner.model
    sup=OrientedSupervisor(model.bodies,scene['scenes'],s0,LIMITS)
    print('MINIMUM TARGET GAPS UNDER S0:',json.dumps(sup.target_floors()),flush=True)
    print('INITIAL GEOMETRY:',json.dumps(sup.compare(scene['poses'])),flush=True)
    prior=None
    if a.previous:
        require(a.previous_sha256,'PREVIOUS_SHA_REQUIRED')
        p=u.verified(a.previous,a.previous_sha256)
        require(p['source_sha256']==a.sha256 and p['simulation_only'] is True and p['physical_commands_sent']==0 and p['navigation_authorized'] is False,'INVALID_PREVIOUS_REPORT')
        prior=sup.compare(p['final_poses'])
        print('PREVIOUS BLOCKED ENDPOINT COMPARISON:',json.dumps(prior),flush=True)
    class Geometry(r2.Geometry):
        def static(self,poses):return sup.static(poses)
        def expand(self,n,maximum):
            ok,static_margin=self.static(n.poses)
            if not ok:self.rejections['STATIC_ORIENTED']+=1;return
            for rid in RIDS:
                if n.counts[rid]>=maximum or self.goal(rid,n.poses[rid]):continue
                if min(self.gaps(rid,n.poses[rid]).values())<=12:continue
                for label in ('FORWARD','TURN_LEFT','TURN_RIGHT'):
                    action=Action[label];ends=[self.model.endpoint(rid,n.poses[rid],action,k) for k in (1.,SCALES[rid])]
                    require(all(all(math.isfinite(z[k]) for k in KEYS) for z in ends),'INVALID_ENDPOINT')
                    if any(min(self.gaps(rid,z).values())<10 for z in ends):self.reject(rid,label,'GAP_FLOOR');continue
                    margin,reason=sup.sweep(rid,n.poses,label,ends)
                    if margin is None:self.reject(rid,label,reason);continue
                    poses=copy.deepcopy(n.poses);poses[rid].update(ends[0]);counts=dict(n.counts);counts[rid]+=1
                    yield r2.Node(poses,counts,n,dict(robot_id=rid,action=label,margin_cm=margin,endpoint=ends[0],amplified_endpoint=ends[1],after_gaps_cm=self.gaps(rid,poses[rid]),simulated=True,navigation_authorized=False,physical_motion_authorized=False),min(n.margin,static_margin,margin))
    g=Geometry(model,scene['scenes'],s0,evaluate_rotation,SCALES,Action)
    best,status,examined,levels=r2.search(scene['poses'],g.assess,g.expand,a.max_per_robot,a.depth,a.width)
    report=dict(experiment='EXP66U_R3_ORIENTED_SEPARATION',result=status,source_sha256=a.sha256,previous_report_sha256=a.previous_sha256,previous_endpoint_comparison=prior,initial_comparison=sup.compare(scene['poses']),final_comparison=sup.compare(best.poses),counts=best.counts,final_poses=best.poses,final_gaps_cm={r:g.gaps(r,best.poses[r]) for r in RIDS},goals_estimated={r:g.goal(r,best.poses[r]) for r in RIDS},minimum_margin_cm=best.margin if best.parent else None,actions=r2.trace(best),examined=examined,levels=levels,rejections=dict(g.rejections),minimum_target_gaps_s0_cm=sup.target_floors(),s0_goal_incompatible=all(x>12 for x in sup.target_floors().values()),original_pair_model_replaced=True,original_boundary_and_object_terms_retained=True,unknown_obstacles_not_modelled=True,unresolved_counts=scene['unresolved_counts'],continuous_bounds_certified=False,physical_commands_sent=0,navigation_authorized=False,mission_goal_verified=False,simulation_only=True)
    folder=u.EVIDENCE/('exp64_exp66u_r3_oriented_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'));folder.mkdir(mode=0o700)
    path=folder/'summary.json';path.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print(json.dumps({k:v for k,v in report.items() if k not in ('actions','initial_comparison','previous_endpoint_comparison')},indent=2))
    print('REPORT:',path,'SHA256:',u.digest(path),flush=True)
    return 0

if __name__=='__main__':raise SystemExit(main())

#!/usr/bin/env python3
"""EXP66U-R4.2: staged cooperative simulation and target-location sensitivity.
No motors, network or camera. Experimental target margins are NOT certified.
Keep both scene hypotheses for non-target obstacles and all R3 pair/boundary
constraints. Experimental simulation replaces the old absolute forward-heading
restriction by a body-frame displacement check. Never use as physical authorization.
"""
import argparse
import copy
import json
import math
from datetime import datetime
from functools import lru_cache
from pathlib import Path

import run_exp66u_r3_oriented_v422 as r3

RIDS = r3.RIDS
KEYS = r3.KEYS
RAW = 'RAW_CONTACT_HYPOTHESIS'
CORRECTED = 'CORRECTED_CENTER_HYPOTHESIS'


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def target_margin(gap, robot_u, angular):
    # EXP66N: target uncertainty 1 cm, extra 2 cm, additional 3 cm.
    # Generic 2.5 cm step deduction omitted ONLY for assigned target; R3
    # sweep still applies. These assumptions are for simulation only.
    return gap - robot_u - 1.0 - angular - 2.0 - 3.0


class ApproachSupervisor(r3.OrientedSupervisor):
    def __init__(self, bodies, scenes, s0, rotation_limits, robot_u, hypotheses):
        super().__init__(bodies, scenes, s0, rotation_limits)
        require(robot_u in (5., 2.), 'INVALID_EXPERIMENTAL_PROFILE')
        require(hypotheses and set(hypotheses) <= set(scenes), 'INVALID_HYPOTHESES')
        self.robot_u = robot_u
        self.hypotheses = tuple(hypotheses)

    def gaps(self, rid, pose):
        return {name: self.bodies[rid].circle_clearance(
            *(pose[k] for k in KEYS), scene[r3.ASSIGN[rid]]['measured_center_cm'],
            scene[r3.ASSIGN[rid]]['nominal_radius_cm'])
            for name, scene in self.scenes.items()}

    @lru_cache(maxsize=40000)
    def _compare(self, values):
        # Base class computes original S0 and oriented-pair terms. Do not
        # mutate its cached results. Replace only assigned target constraints.
        audit = copy.deepcopy(super()._compare(values))
        poses = r3.state_from(values)
        for rid in RIDS:
            gaps = self.gaps(rid, poses[rid])
            key = f'{rid}:OBJECT:{r3.ASSIGN[rid]}'
            active = min(target_margin(gaps[h], self.robot_u, self.angular[rid])
                         for h in self.hypotheses)
            # In single-hypothesis sensitivity runs the other estimate is
            # explicitly NOT a second physical target. Nonassigned objects
            # remain constrained in both scene hypotheses.
            for constraints in audit['oriented'].values():
                require(key in constraints, 'TARGET_CONSTRAINT_MISSING')
                constraints[key] = active
        audit['minimum_margin_cm'] = min(v for c in audit['oriented'].values() for v in c.values())
        audit['dominant_constraint'] = min(((n,k) for n,c in audit['oriented'].items() for k in c),
                                          key=lambda nk: audit['oriented'][nk[0]][nk[1]])
        return audit

    def sweep(self, rid, poses, label, ends):
        if label != 'FORWARD':
            return super().sweep(rid, poses, label, ends)
        # Simulation sensitivity only: the legacy 80..100 degree corridor
        # belonged to a specific trial. Keep the local displacement/rotation
        # envelope and all sampled geometry checks for every endpoint.
        start = poses[rid]
        body = self.bodies[rid]
        margins = []
        require(bool(ends), 'EMPTY_ENDPOINT_SET')
        for end in ends:
            if not all(math.isfinite(z[k]) for z in (start, end) for k in KEYS):
                return None, 'NONFINITE_FORWARD'
            dx, dy = end['x_cm']-start['x_cm'], end['y_cm']-start['y_cm']
            rot = (end['robot_heading_deg']-start['robot_heading_deg']+180)%360-180
            d = math.hypot(dx, dy)
            h = math.radians(start['robot_heading_deg'])
            longitudinal = dx*math.cos(h)+dy*math.sin(h)
            lateral = -dx*math.sin(h)+dy*math.cos(h)
            if not .3 <= longitudinal <= 2.5:
                return None, 'FORWARD_LONGITUDINAL_LIMIT'
            if d > 2.5:
                return None, 'FORWARD_DISTANCE_LIMIT'
            if abs(lateral) > .75:
                return None, 'FORWARD_LATERAL_LIMIT'
            if abs(rot) > 5:
                return None, 'FORWARD_ROTATION_LIMIT'
            n = self.s0.SUBDIVISIONS
            allowance = (d+body.bounding_radius*abs(math.radians(rot)))/n
            for i in range(n+1):
                p = dict(poses)
                p[rid] = dict(x_cm=start['x_cm']+dx*i/n,
                              y_cm=start['y_cm']+dy*i/n,
                              robot_heading_deg=(start['robot_heading_deg']+rot*i/n)%360)
                margins.append(self.static(p)[1]-allowance)
            p = dict(poses); p[rid] = end
            margins.append(self.static(p)[1])
        m = min(margins)
        return (m, 'ACCEPTED_BODY_FRAME_SIMULATION') if m>=self.minimum else (None, 'ORIENTED_S0_MARGIN')

    def target_floors(self):
        return {r: self.robot_u + 1. + self.angular[r] + 2. + 3. + self.minimum for r in RIDS}


def in_band(values, low, high):
    return min(values) >= low and max(values) <= high


def run_stage(scene, model, s0, limits, rotation, scales, action_enum, initial,
              hypotheses, robot_u, low, high, maximum, depth, width):
    import run_exp66u_r2_search_v422 as search
    sup = ApproachSupervisor(model.bodies, scene['scenes'], s0, limits, robot_u, hypotheses)

    class Geometry(search.Geometry):
        def static(self, poses):
            return sup.static(poses)

        def active_gaps(self, rid, pose):
            g = self.gaps(rid, pose)
            return [g[h] for h in hypotheses]

        def goal(self, rid, pose):
            return in_band(self.active_gaps(rid, pose), low, high)

        def assess(self, n):
            gaps = [self.active_gaps(r, n.poses[r]) for r in RIDS]
            costs = [max(0.,max(g)-high)+max(0.,low-min(g)) for g in gaps]
            goals = [self.goal(r,n.poses[r]) for r in RIDS]
            heading = sum(self.heading_error(r,n.poses[r]) for r in RIDS if not self.goal(r,n.poses[r]))
            return (sum(costs)+.25*max(costs)+.025*heading,-sum(goals),sum(n.counts.values()),-n.margin), all(goals) and self.static(n.poses)[0]

        def expand(self,n,maximum):
            ok,static_margin=self.static(n.poses)
            if not ok:
                self.rejections['STATIC_APPROACH']+=1
                return
            for rid in RIDS:
                p=n.poses[rid]
                if n.counts[rid]>=maximum or self.goal(rid,p):continue
                if min(self.active_gaps(rid,p)) < low:
                    self.rejections[f'{rid}:GAP_BELOW_STAGE_FLOOR']+=1
                    continue
                for label in ('FORWARD','TURN_LEFT','TURN_RIGHT'):
                    ends=[self.model.endpoint(rid,p,action_enum[label],k) for k in (1.,scales[rid])]
                    require(all(all(math.isfinite(z[k]) for k in KEYS) for z in ends),'INVALID_ENDPOINT')
                    if any(min(self.active_gaps(rid,z))<low for z in ends):
                        self.reject(rid,label,'STAGE_GAP_FLOOR');continue
                    margin,reason=sup.sweep(rid,n.poses,label,ends)
                    if margin is None:
                        self.reject(rid,label,reason);continue
                    poses=copy.deepcopy(n.poses);poses[rid].update(ends[0]);counts=dict(n.counts);counts[rid]+=1
                    yield search.Node(poses,counts,n,dict(robot_id=rid,action=label,margin_cm=margin,endpoint=ends[0],amplified_endpoint=ends[1],after_gaps_cm=self.gaps(rid,poses[rid]),simulated=True,navigation_authorized=False,physical_motion_authorized=False),min(n.margin,static_margin,margin))

    g=Geometry(model,scene['scenes'],s0,rotation,scales,action_enum)
    best,status,examined,levels=search.search(initial,g.assess,g.expand,maximum,depth,width)
    report=dict(result=status,active_target_hypotheses=list(hypotheses),robot_error_assumption_cm=robot_u,
                target_error_assumption_cm=1.,goal_band_cm=[low,high],minimum_target_gaps_cm=sup.target_floors(),counts=best.counts,
                final_poses=best.poses,final_gaps_cm={r:g.gaps(r,best.poses[r]) for r in RIDS},
                goals_estimated={r:g.goal(r,best.poses[r]) for r in RIDS},minimum_margin_cm=best.margin if best.parent else None,
                actions=search.trace(best),examined=examined,levels=levels,rejections=dict(g.rejections),
                final_geometry=sup.compare(best.poses),physical_commands_sent=0,navigation_authorized=False,simulation_only=True)
    print('STAGE:', json.dumps({k:v for k,v in report.items() if k not in ('actions','final_geometry','final_poses')},allow_nan=False),flush=True)
    sup._compare.cache_clear()
    r3.OrientedSupervisor._compare.cache_clear()
    return report


def self_test():
    from types import SimpleNamespace
    class Body:
        bounding_radius=8.
        def corners(self,x,y,h):return [(x-5,y-5),(x+5,y-5),(x+5,y+5),(x-5,y+5)]
        def circle_clearance(self,x,y,h,center,r):return math.dist((x,y),center)-5-r
    bodies={r:Body() for r in RIDS}
    scenes={h:{'coca_cola':{'measured_center_cm':[0,y],'nominal_radius_cm':2.75},'cup':{'measured_center_cm':[50,y],'nominal_radius_cm':5.75}} for h,y in ((RAW,30),(CORRECTED,34))}
    def static(poses,bodies,targets):
        return {'constraints_cm':{f'{r}:{k}':v for r in RIDS for k,v in [('BOUNDARY',10.),('ROBOT_SEPARATION',.1),('OBJECT:cup',7.),('OBJECT:coca_cola',6.)]}}
    s0=SimpleNamespace(POSITION_UNCERTAINTY_CM=5.,ADDITIONAL_MARGIN_CM=3.,MINIMUM_RESIDUAL_CM=.5,SUBDIVISIONS=20,HEADING_UNCERTAINTY_DEG={'0':5.,'1':8.},evaluate_static=static)
    poses={'0':dict(x_cm=0.,y_cm=0.,robot_heading_deg=90.),'1':dict(x_cm=50.,y_cm=0.,robot_heading_deg=90.)}
    both=ApproachSupervisor(bodies,scenes,s0,{},5.,(RAW,CORRECTED))
    one=ApproachSupervisor(bodies,scenes,s0,{},2.,(CORRECTED,))
    a=both.compare(poses); b=one.compare(poses)
    assert math.isclose(target_margin(15,5,0.7),3.3)
    assert math.isclose(target_margin(10,2,0.7),1.3)
    assert a['oriented'][RAW]['0:OBJECT:cup']==7.
    assert a['oriented'][RAW]['1:OBJECT:coca_cola']==6.
    assert a['oriented'][RAW]['0:BOUNDARY']==10.
    assert a['oriented'][RAW]['0:ROBOT_SEPARATION']==b['oriented'][RAW]['0:ROBOT_SEPARATION']
    assert a['original'][RAW]['0:OBJECT:coca_cola']==6.
    assert b['oriented'][RAW]['0:OBJECT:coca_cola']>a['oriented'][RAW]['0:OBJECT:coca_cola']
    assert math.isclose(a['oriented'][RAW]['0:OBJECT:coca_cola'],target_margin(22.25,5.,both.angular['0']))
    assert not in_band([10,14],10,12)
    assert in_band([15,19],15,20)
    assert not in_band([9.99,11],10,12)
    assert all(v>10. for v in both.target_floors().values())
    print('EXP66U-R4.2 GEOMETRY CONTRACTS: 13/13 PASS (synthetic only)')
    # Direction-invariant tests, including negative Y, plus fail-closed
    # tests for all retained local motion limits and collision checks.
    for heading in (0., 75., 90., 110., 270.):
        trial=copy.deepcopy(poses); trial['0']['robot_heading_deg']=heading
        h=math.radians(heading)
        q=dict(x_cm=1.4*math.cos(h),y_cm=1.4*math.sin(h),robot_heading_deg=heading)
        assert both.sweep('0',trial,'FORWARD',[q])[0] is not None
    for dx,dy,rot,reason in ((0.,-.5,0.,'FORWARD_LONGITUDINAL_LIMIT'),
                              (0.,2.6,0.,'FORWARD_LONGITUDINAL_LIMIT'),
                              (1.,1.,0.,'FORWARD_LATERAL_LIMIT'),
                              (0.,1.,6.,'FORWARD_ROTATION_LIMIT'),
                              (.7,2.49,0.,'FORWARD_DISTANCE_LIMIT')):
        q=dict(x_cm=dx,y_cm=dy,robot_heading_deg=90.+rot)
        assert both.sweep('0',poses,'FORWARD',[q])[1]==reason
    close=copy.deepcopy(poses); close['1']['x_cm']=20.
    assert both.sweep('0',close,'FORWARD',[dict(x_cm=0.,y_cm=1.4,robot_heading_deg=90.)])[0] is None
    bad=dict(x_cm=float('nan'),y_cm=1.,robot_heading_deg=90.)
    assert both.sweep('0',poses,'FORWARD',[bad])[1]=='NONFINITE_FORWARD'
    print('EXP66U-R4.2 BODY FRAME CONTRACTS: 12/12 PASS (synthetic only)')


    # Regression: exercise the actual run_stage -> search -> Geometry.expand
    # path for both robots, all action labels, and both approach phases.
    class Model:
        def __init__(self):
            self.bodies = bodies
            self.calls = set()
        def endpoint(self, rid, pose, action, scale):
            self.calls.add((rid, action))
            q = dict(pose)
            if action == 'FORWARD':
                h = math.radians(pose['robot_heading_deg'])
                q['x_cm'] += math.cos(h)*scale
                q['y_cm'] += math.sin(h)*scale
            else:
                q['robot_heading_deg'] += (2 if action=='TURN_LEFT' else -2)*scale
            return q
    model=Model()
    limits={(r,a):bounds for r in RIDS for a,bounds in (
        ('TURN_LEFT',(1.,3.,.5)),('TURN_RIGHT',(-3.,-1.,.5)))}
    actions={a:a for a in ('FORWARD','TURN_LEFT','TURN_RIGHT')}
    args=({'scenes':scenes},model,s0,limits,None,dict.fromkeys(RIDS,1.1),actions)
    stage=run_stage(*args,poses,(RAW,CORRECTED),5.,15.,20.,20,30,4)
    assert stage['result']=='BOTH_ESTIMATED_GOALS_REACHED'
    assert all(stage['counts'][r]>0 for r in RIDS)
    assert model.calls=={(r,a) for r in RIDS for a in actions}
    assert all(in_band(q.values(),15.,20.) for q in stage['final_gaps_cm'].values())
    for h in (RAW,CORRECTED):
        final=run_stage(*args,stage['final_poses'],(h,),2.,10.,12.,20,30,4)
        assert final['result']=='BOTH_ESTIMATED_GOALS_REACHED'
        assert all(final['counts'][r]>0 for r in RIDS)
        assert all(10.<=q[h]<=12. for q in final['final_gaps_cm'].values())
        assert final['physical_commands_sent']==0 and final['navigation_authorized'] is False
    print('EXP66U-R4.2 SEARCH REGRESSION: 12/12 PASS (synthetic; actual expand path)')


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--check',action='store_true');ap.add_argument('--session',type=Path);ap.add_argument('--sha256');ap.add_argument('--max-per-robot',type=int,default=80);ap.add_argument('--width',type=int,default=8);ap.add_argument('--depth',type=int,default=100)
    a=ap.parse_args();self_test()
    if a.check:return 0
    require(a.session is not None and a.sha256 and 1<=a.max_per_robot<=100 and 1<=a.width<=32 and 1<=a.depth<=200,'INVALID_ARGUMENTS')
    import run_exp66u_catalog_plan_v422 as u
    import run_exp66l_r3_coordinator_v422 as legacy
    from run_exp66j_offline import SCALES
    from src.navigation.incremental_controller import Action
    from src.navigation import conservative_supervisor_v422 as s0
    from rotation_envelope_exp66_r3_v422 import LIMITS,evaluate_rotation
    scene=u.read_scene(a.session.resolve(),a.sha256)
    planner,_,_=legacy.prepare_offline();model=planner.model
    args=(scene,model,s0,LIMITS,evaluate_rotation,SCALES,Action)
    kw=dict(maximum=a.max_per_robot,depth=a.depth,width=a.width)
    # Shared staging band requires both hypotheses to stay above 15 cm.
    stage=run_stage(*args,scene['poses'],(RAW,CORRECTED),5.,15.,20.,**kw)
    final={}
    if all(stage['goals_estimated'].values()) and stage['result']=='BOTH_ESTIMATED_GOALS_REACHED':
        for h in (RAW,CORRECTED):
            final[h]=run_stage(*args,stage['final_poses'],(h,),2.,10.,12.,**kw)
    # Each sensitivity path is hypothetical; agreement is not a physical bound.
    result='STAGING_PARTIAL'
    if final:result='SENSITIVITY_COMPLETED' if all(q['result']=='BOTH_ESTIMATED_GOALS_REACHED' for q in final.values()) else 'SENSITIVITY_PARTIAL'
    report=dict(experiment='EXP66U_R4_2_STAGED_APPROACH_SENSITIVITY',result=result,legacy_absolute_heading_guard_replaced_in_simulation=True,local_forward_limits_retained=True,source_sha256=a.sha256,stage=stage,final_sensitivity=final,unresolved_counts=scene['unresolved_counts'],unknown_obstacles_not_modelled=True,target_uncertainty_certified=False,continuous_bounds_certified=False,simulation_only=True,physical_commands_sent=0,navigation_authorized=False,mission_goal_verified=False)
    folder=u.EVIDENCE/('exp64_exp66u_r4_2_approach_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'));folder.mkdir(mode=0o700)
    path=folder/'summary.json';path.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print('RESULT:',result,'REPORT:',path,'SHA256:',u.digest(path),flush=True)
    return 0


if __name__=='__main__':raise SystemExit(main())

#!/usr/bin/env python3
"""Bounded cooperative path search on saved EXP66T evidence. SIMULATION ONLY.
No camera, network, motor dispatch, source/config mutation or safety relaxation.
"""
import argparse
import copy
import json
import math
from collections import Counter
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
import run_exp66u_catalog_plan_v422 as u

RIDS = u.RIDS
KEYS = u.KEYS

@dataclass
class Node:
    poses: dict
    counts: dict
    parent: object = None
    action: dict = None
    margin: float = math.inf


def state_key(node):
    # Exact state only: never round a pose used for safety checks.
    return tuple(node.poses[r][k] for r in RIDS for k in KEYS)


def trace(node):
    out = []
    while node.parent is not None:
        out.append(node.action)
        node = node.parent
    return list(reversed(out))


def search(initial, assess, expand, maximum, depth, width):
    """Finite beam search; may miss a feasible route. No physical commands."""
    root = Node(copy.deepcopy(initial), dict.fromkeys(RIDS, 0))
    best = root
    best_rank = assess(root)[0]
    frontier = [root]
    seen = {state_key(root): [tuple(root.counts[r] for r in RIDS)]}
    examined = 0
    status = 'DEPTH_LIMIT'
    for level in range(depth):
        children = []
        for node in frontier:
            if assess(node)[1]:
                return node, 'BOTH_ESTIMATED_GOALS_REACHED', examined, level
            for child in expand(node, maximum):
                examined += 1
                key = state_key(child)
                counts = tuple(child.counts[r] for r in RIDS)
                old = seen.get(key, [])
                if any(all(a <= b for a,b in zip(prior, counts)) for prior in old):
                    continue
                seen[key] = [prior for prior in old if not all(a <= b for a,b in zip(counts, prior))] + [counts]
                rank, goal = assess(child)
                if rank < best_rank:
                    best, best_rank = child, rank
                if goal:
                    return child, 'BOTH_ESTIMATED_GOALS_REACHED', examined, level+1
                children.append((rank, child))
        if not children:
            status = 'SEARCH_FRONTIER_EXHAUSTED'
            break
        children.sort(key=lambda pair: pair[0])
        frontier = [n for _, n in children[:width]]
        if level % 10 == 0:
            print('SEARCH DEPTH:', level+1, 'EXPANDED:', examined,
                  'BEST SCORE:', best_rank, flush=True)
    return best, status, examined, level+1


class Geometry:
    def __init__(self, model, scenes, s0, rotation, scales, action_enum):
        self.model, self.scenes, self.s0 = model, scenes, s0
        self.rotation, self.scales, self.action_enum = rotation, scales, action_enum
        self.corrected = scenes['CORRECTED_CENTER_HYPOTHESIS']
        self.rot_scenes = {'MEASURED':self.corrected,
                           'OBSERVED_HISTORICAL':scenes['RAW_CONTACT_HYPOTHESIS'],
                           'OBSERVED_CURRENT_M4':self.corrected}
        self.rejections = Counter()
        self.minimum = max(.5, s0.MINIMUM_RESIDUAL_CM)

    def gaps(self, r, p):
        return {name:self.model.bodies[r].circle_clearance(*(p[k] for k in KEYS),
                 g[u.ASSIGN[r][1]]['measured_center_cm'],g[u.ASSIGN[r][1]]['nominal_radius_cm'])
                for name,g in self.scenes.items()}

    def heading_error(self, r, p):
        x,y = self.corrected[u.ASSIGN[r][1]]['measured_center_cm']
        return abs((math.degrees(math.atan2(y-p['y_cm'],x-p['x_cm']))-p['robot_heading_deg']+180)%360-180)

    def static(self, poses):
        results=[self.s0.evaluate_static(poses,self.model.bodies,g) for g in self.scenes.values()]
        return (all(q['conservative_pass'] is True for q in results),
                min(q['minimum_margin_cm'] for q in results))

    def goal(self, r, p):
        gaps=self.gaps(r,p).values()
        return min(gaps)>=10 and max(gaps)<=12

    def assess(self, n):
        # Same goal criterion as EXP66U, not a physical guarantee. Use a
        # continuous heuristic to rank partial paths, not to waive S0/R3.
        excess=[max(0.,max(self.gaps(r,n.poses[r]).values())-12.) for r in RIDS]
        goals=[self.goal(r,n.poses[r]) for r in RIDS]
        # Encourage balanced progress and allow temporary turns away.
        heading=sum(self.heading_error(r,n.poses[r]) for r in RIDS if not self.goal(r,n.poses[r]))
        score=sum(excess)+.25*max(excess)+.025*heading
        return (score, -sum(goals), sum(n.counts.values()), -n.margin), all(goals)

    def reject(self,r,a,reason):
        self.rejections[f'{r}:{a}:{reason}']+=1

    def expand(self,n,maximum):
        ok, static_margin=self.static(n.poses)
        if not ok:
            self.rejections['STATIC_S0']+=1
            return
        for r in RIDS:
            p=n.poses[r]
            if n.counts[r]>=maximum or self.goal(r,p):continue
            gs=self.gaps(r,p)
            # Never keep approaching when one hypothesis is already <=12 cm.
            if min(gs.values())<=12:
                self.rejections[f'{r}:GOAL_OR_CLEARANCE_DISAGREEMENT']+=1
                continue
            for label in ('FORWARD','TURN_LEFT','TURN_RIGHT'):
                action=self.action_enum[label]
                ends=[self.model.endpoint(r,p,action,k) for k in (1.,self.scales[r])]
                if not all(all(math.isfinite(z[k]) for k in KEYS) for z in ends):
                    raise RuntimeError('INVALID_ENDPOINT')
                if any(min(self.gaps(r,z).values())<10 for z in ends):
                    self.reject(r,label,'GAP_FLOOR');continue
                # Explicitly permit a temporary detour in the simulation.
                # Preserve all geometric checks and the endpoint gap floor.
                c=dict(robot_id=r,action=label,candidate_accepted=True,predicted_pose=ends[0],amplified_pose=ends[1],physical_motion_authorized=False,navigation_authorized=False)
                if label=='FORWARD':
                    try:
                        checks=[self.s0.evaluate_candidate(r,n.poses,dict(c,predicted_pose=z),self.model.bodies,g) for g in self.scenes.values() for z in ends]
                    except RuntimeError as e:
                        if str(e)!='INVALID_CANDIDATE_MOTION':raise
                        self.reject(r,label,str(e));continue
                    passed=all(q['conservative_pass'] is True and q['candidate_accepted'] is True for q in checks)
                    margin=min(q['conservative_margin_cm'] for q in checks)
                else:
                    q=self.rotation(r,n.poses,c,self.model.bodies,self.rot_scenes)
                    passed=q['conservative_pass'] is True
                    margin=q.get('minimum_margin_cm')
                if not passed or margin is None or not math.isfinite(margin) or margin<self.minimum:
                    self.reject(r,label,'S0_R3_MARGIN');continue
                # Recheck both endpoints explicitly, in every scene.
                endpoint_pass=True
                for z in ends:
                    pp=copy.deepcopy(n.poses);pp[r].update(z)
                    good, m=self.static(pp)
                    endpoint_pass &= good and m>=self.minimum
                    margin=min(margin,m)
                if not endpoint_pass:
                    self.reject(r,label,'ENDPOINT_STATIC');continue
                poses=copy.deepcopy(n.poses);poses[r].update(ends[0])
                counts=dict(n.counts);counts[r]+=1
                d=dict(robot_id=r,action=label,margin_cm=margin,endpoint=ends[0],amplified_endpoint=ends[1],
                       after_gaps_cm=self.gaps(r,poses[r]),simulated=True,navigation_authorized=False,
                       physical_motion_authorized=False)
                yield Node(poses,counts,n,d,min(n.margin,static_margin,margin))


def self_test():
    p={r:dict(x_cm=0.,y_cm=0.,robot_heading_deg=0.) for r in RIDS}
    # A toy graph needs a temporary move away before progress is possible.
    edges={0:[-1],-1:[2],2:[]}
    def assess(n):return ((abs(2-n.poses['0']['x_cm']),),n.poses['0']['x_cm']==2)
    def expand(n,maximum):
        if n.counts['0']>=maximum:return
        for x in edges[n.poses['0']['x_cm']]:
            q=copy.deepcopy(n.poses);q['0']['x_cm']=x
            yield Node(q,{'0':n.counts['0']+1,'1':0},n,{'x':x},.7)
    b,s,e,d=search(p,assess,expand,4,4,2)
    assert s=='BOTH_ESTIMATED_GOALS_REACHED'
    assert trace(b)==[{'x':-1},{'x':2}]
    assert b.counts=={'0':2,'1':0}
    assert p['0']['x_cm']==0
    assert search(p,assess,expand,1,4,2)[1]=='SEARCH_FRONTIER_EXHAUSTED'
    assert search(p,assess,expand,4,1,2)[1]=='DEPTH_LIMIT'
    q=copy.deepcopy(p);q['0']['x_cm']=.00001
    assert state_key(Node(p,{}))!=state_key(Node(q,{}))
    print('EXP66U-R2 SEARCH CONTRACTS: PASS (7 synthetic assertions; no hardware)',flush=True)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--check',action='store_true');ap.add_argument('--session',type=Path);ap.add_argument('--sha256')
    ap.add_argument('--max-per-robot',type=int,default=80);ap.add_argument('--width',type=int,default=8);ap.add_argument('--depth',type=int,default=100)
    a=ap.parse_args();self_test()
    if a.check:return 0
    u.require(a.session is not None and a.sha256 and 1<=a.max_per_robot<=100 and 1<=a.width<=32 and 1<=a.depth<=200,'INVALID_ARGUMENTS')
    scene=u.read_scene(a.session.resolve(),a.sha256)
    import run_exp66l_r3_coordinator_v422 as r3
    from run_exp66j_offline import SCALES
    from src.navigation.incremental_controller import Action
    from src.navigation import conservative_supervisor_v422 as s0
    from rotation_envelope_exp66_r3_v422 import evaluate_rotation
    planner,_,_=r3.prepare_offline()
    g=Geometry(planner.model,scene['scenes'],s0,evaluate_rotation,SCALES,Action)
    best,status,examined,levels=search(scene['poses'],g.assess,g.expand,a.max_per_robot,a.depth,a.width)
    report=dict(experiment='EXP66U_R2_BOUNDED_JOINT_SEARCH',result=status,source_sha256=a.sha256,
                counts=best.counts,final_poses=best.poses,final_gaps_cm={r:g.gaps(r,best.poses[r]) for r in RIDS},
                goals_estimated={r:g.goal(r,best.poses[r]) for r in RIDS},minimum_margin_cm=best.margin if best.parent else None,
                actions=trace(best),examined=examined,levels=levels,width=a.width,depth_limit=a.depth,rejections=dict(g.rejections),
                unresolved_detections=[{'frame_id':f['frame_id'],'objects':f['unresolved']} for f in scene['frame_audit']],
                unknown_obstacles_not_modelled=True,original_S0_retained=True,continuous_bounds_certified=False,
                physical_commands_sent=0,navigation_authorized=False,mission_goal_verified=False,simulation_only=True)
    folder=u.EVIDENCE/('exp64_exp66u_r2_search_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'));folder.mkdir(mode=0o700)
    path=folder/'summary.json';path.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print(json.dumps({k:v for k,v in report.items() if k not in ('actions','unresolved_detections')},indent=2))
    print('REPORT:',path,'SHA256:',u.digest(path),flush=True)
    return 0

if __name__=='__main__':raise SystemExit(main())

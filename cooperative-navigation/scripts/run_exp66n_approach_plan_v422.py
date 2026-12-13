"""EXP66N: read-only continuation from a verified EXP66L-R3 report.

Print the real last recorded poses, waypoint errors and the current S0
candidate. Compute an experimental target-specific Thymio trajectory.
Never import a motor adapter, contact a server or authorize movement.
The target-specific uncertainty assumptions are NOT certified bounds.
"""
import argparse
import copy
import hashlib
import json
import math
from pathlib import Path

RIDS = ('0', '1')
GOAL = (8.0, 12.0)
KEYS = ('x_cm', 'y_cm', 'robot_heading_deg')


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def angle(a):
    return (a + 180.0) % 360.0 - 180.0


def read_report(path, sha):
    raw = path.read_bytes()
    require(hashlib.sha256(raw).hexdigest() == sha, 'REPORT_HASH_MISMATCH')
    r = json.loads(raw)
    require(r['revision'] == 'R3' and r['mode'] == 'EXECUTE'
            and r['result'] in ('PARTIAL_SAFE_STOP', 'SEGMENT_VERIFIED')
            and r['error'] is None and r['cleanup_completed'] is True
            and r['navigation_authorized'] is False, 'UNVERIFIED_REPORT')
    require(r['completed_pulses'] == r['physical_move_attempts'], 'UNVERIFIED_MOTION')
    require(r['remote_final']['trial_completed'] is True
            and r['remote_final']['completed_pulses'] == r['completed_pulses']['1'], 'REMOTE_MISMATCH')
    row = r['final_observation']
    require(row['feedback_checks_pass'] is True and row['experimental_geometry_pass'] is True
            and row['navigation_authorized'] is False and row['localization_valid'] is False, 'INVALID_FINAL_FRAME')
    return r, row


def target_margin(clearance, robot_uncertainty, target_uncertainty, angular_allowance):
    # Target-specific candidate model. Full motion sweep is checked separately;
    # no second generic maximum-step allowance in this target term.
    return clearance - robot_uncertainty - target_uncertainty - angular_allowance - 2.0 - 3.0


def self_test():
    assert angle(350) == -10 and angle(-350) == 10
    assert target_margin(10,2,1,.7) >= .5
    assert target_margin(8,2,1,.7) < .5
    assert target_margin(10,5,1,.7) < .5
    print('EXP66N ARITHMETIC CONTRACTS: 4/4 PASS')


def approach(model, initial, robot_u, target_u, maximum=30):
    from src.navigation import conservative_supervisor_v422 as s0
    from src.navigation.incremental_controller import Action
    from run_exp66j_offline import SCALES
    from rotation_envelope_exp66_r3_v422 import LIMITS
    body = model.bodies['0']
    angular = 2*body.bounding_radius*math.sin(math.radians(s0.HEADING_UNCERTAINTY_DEG['0'])/2)
    minimum = s0.MINIMUM_RESIDUAL_CM
    target_key = '0:OBJECT:coca_cola'
    poses = copy.deepcopy(initial)
    trace = []

    def constraints(scene):
        # Preserve every existing constraint except the one explicitly replaced
        # in this hypothesis. Historical target estimates remain in K constraints.
        values = []
        for targets in model.scenes.values():
            q = s0.evaluate_static(scene, model.bodies, targets)['constraints_cm']
            require(target_key in q, 'TARGET_CONSTRAINT_MISSING')
            values += [v for k,v in q.items() if k != target_key]
        values.append(target_margin(model.clearance(scene['0']), robot_u, target_u, angular))
        return min(values)

    def candidate(action):
        p = poses['0']
        ends = [model.endpoint('0', p, action, s) for s in (1., SCALES['0'])]
        if constraints(poses) < minimum:
            return None
        margins = []
        for end in ends:
            dx,dy = end['x_cm']-p['x_cm'],end['y_cm']-p['y_cm']
            rotation = angle(end['robot_heading_deg']-p['robot_heading_deg'])
            dist = math.hypot(dx,dy)
            if action == Action.FORWARD:
                h = math.radians(p['robot_heading_deg'])
                longitudinal = dx*math.cos(h)+dy*math.sin(h)
                lateral = -dx*math.sin(h)+dy*math.cos(h)
                if not (.3 <= longitudinal <= 2.5 and dist <= 2.5 and abs(lateral)<=.75
                        and abs(rotation)<=5 and dy>0 and 80<=p['robot_heading_deg']<=100
                        and 80<=end['robot_heading_deg']<=100):
                    return None
                if model.distance('0',p)-model.distance('0',end)<.2:
                    return None
                # Conservative per-sample interpolation deduction.
                n = s0.SUBDIVISIONS
                allowance = (dist+body.bounding_radius*abs(math.radians(rotation)))/n
                for i in range(n+1):
                    scene = copy.deepcopy(poses)
                    scene['0'].update(x_cm=p['x_cm']+dx*i/n,y_cm=p['y_cm']+dy*i/n,
                                      robot_heading_deg=(p['robot_heading_deg']+rotation*i/n)%360)
                    margins.append(constraints(scene)-allowance)
            else:
                lo,hi,translation = LIMITS[('0',action.value)]
                if not (lo<=rotation<=hi and dist<=translation):
                    return None
                if abs(model.error('0',end))>=abs(model.error('0',p)):
                    return None
                allowance = translation+2*body.bounding_radius*math.sin(math.radians(max(abs(lo),abs(hi)))/2)
                margins.append(constraints(poses)-allowance)
                scene=copy.deepcopy(poses);scene['0'].update(end)
                margins.append(constraints(scene))
            if model.clearance(end)<GOAL[0]:
                return None
        if min(margins)<minimum:
            return None
        return ends[0], min(margins)

    for _ in range(maximum+1):
        p = poses['0']; clearance=model.clearance(p); error=model.error('0',p)
        if GOAL[0]<=clearance<=GOAL[1] and abs(error)<=12 and constraints(poses)>=minimum:
            state='GOAL_ESTIMATED_HYPOTHESIS'; break
        if len(trace)==maximum:
            state='BUDGET_EXHAUSTED'; break
        # Never force a rotation based on human-estimated number of pulses.
        rotation=Action.TURN_LEFT if error>0 else Action.TURN_RIGHT
        actions=[rotation,Action.FORWARD] if abs(error)>9 else [Action.FORWARD,rotation]
        selected=None
        for action in actions:
            if action != Action.FORWARD and abs(error)<=7:
                continue
            q=candidate(action)
            if q is not None:
                selected=(action,*q);break
        if selected is None:
            state='NO_ADMISSIBLE_HYPOTHETICAL_ACTION';break
        action,end,margin=selected
        poses['0'].update(end)
        trace.append(dict(step=len(trace)+1,action=action.value,clearance_cm=model.clearance(poses['0']),
                          heading_error_deg=model.error('0',poses['0']),minimum_margin_cm=margin,
                          predicted_pose=end))
    return dict(state=state,goal_interval_cm=GOAL,assumed_robot_error_cm=robot_u,
                assumed_target_center_error_cm=target_u,angular_allowance_cm=angular,
                hypothetical_minimum_target_clearance_cm=robot_u+target_u+angular+2+3+minimum,
                final_clearance_cm=model.clearance(poses['0']),final_heading_error_deg=model.error('0',poses['0']),
                trace=trace,continuous_bounds_certified=False,physical_motion_authorized=False,
                navigation_authorized=False,physical_commands_sent=0)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--report',type=Path);ap.add_argument('--sha256');ap.add_argument('--self-test',action='store_true')
    args=ap.parse_args();self_test()
    if args.self_test:return
    require(args.report is not None and args.sha256 is not None,'REPORT_AND_SHA_REQUIRED')
    from run_exp66l_r3_coordinator_v422 import prepare_offline, live_poses, select
    report,row=read_report(args.report,args.sha256)
    planner,_,_=prepare_offline();model=planner.model
    print('FINAL RECORDED POSES:',json.dumps(live_poses(row)))
    for rid in RIDS:
        kind,d=select(planner,row,rid,0,[])
        print('ROBOT:',rid,'WAYPOINT:',model.goal[rid],'CENTER DISTANCE CM:',round(model.distance(rid,row['robots'][rid]),3),
              'HEADING ERROR DEG:',round(model.error(rid,row['robots'][rid]),3),
              'S0 DECISION:',kind,d.get('proposed_action'),d['reason'])
    print('THYMIO ACTUAL TARGET MODEL CLEARANCE CM:',round(model.clearance(row['robots']['0']),3))
    # 2 cm is a historical sampled maximum rounded upward, not a certified bound.
    # 1 cm target error is an unvalidated scenario. Preserve 5 cm case for comparison.
    print(json.dumps({'comparison':[approach(model,row['robots'],5.,1.),approach(model,row['robots'],2.,1.)]},indent=2))
    print('OFFLINE CANDIDATES ONLY. NO PHYSICAL AUTHORIZATION.')

if __name__=='__main__':main()

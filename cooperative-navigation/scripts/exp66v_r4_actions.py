"""Shared action binding and endpoint checks for the R4 candidate. No I/O."""
import math
from types import MappingProxyType

RIDS = ('0', '1')
LABELS = ('FORWARD', 'TURN_LEFT', 'TURN_RIGHT')
PROFILES = MappingProxyType({
    ('0', 'FORWARD'): (100, 100, 500),
    ('0', 'TURN_LEFT'): (-100, 100, 500),
    ('0', 'TURN_RIGHT'): (100, -100, 500),
    ('1', 'FORWARD'): (30, 30, 100),
    ('1', 'TURN_LEFT'): (-30, 30, 100),
    ('1', 'TURN_RIGHT'): (30, -30, 100),
})
COMMANDS = MappingProxyType({'FORWARD': 5, 'TURN_LEFT': 2, 'TURN_RIGHT': 3})


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def profile(rid, label):
    require((rid, label) in PROFILES, 'UNKNOWN_ACTION_BINDING')
    return PROFILES[rid, label]


def motion_metrics(before, after, rid, label, limits):
    """Additional endpoint checks; does not establish a continuous envelope."""
    profile(rid, label)
    require(set(before) == set(after) == set(RIDS), 'INVALID_POSE_SET')
    for p in list(before.values()) + list(after.values()):
        require(all(type(p.get(k)) in (int,float) and math.isfinite(p[k]) for k in ('x_cm','y_cm','robot_heading_deg')), 'INVALID_POSE')
    def delta(r):
        p,q=before[r],after[r]
        return q['x_cm']-p['x_cm'], q['y_cm']-p['y_cm'], (q['robot_heading_deg']-p['robot_heading_deg']+180)%360-180
    dx,dy,rot=delta(rid)
    peer='1' if rid=='0' else '0'; px,py,pr=delta(peer)
    require(math.hypot(px,py)<=.5 and abs(pr)<=3, 'PEER_MOVEMENT')
    h=math.radians(before[rid]['robot_heading_deg'])
    longitudinal=dx*math.cos(h)+dy*math.sin(h)
    lateral=-dx*math.sin(h)+dy*math.cos(h)
    distance=math.hypot(dx,dy)
    if label=='FORWARD':
        require(80<=before[rid]['robot_heading_deg']<=100 and 80<=after[rid]['robot_heading_deg']<=100 and dy>0 and .3<=longitudinal<=2.5 and distance<=2.5 and abs(lateral)<=.75 and abs(rot)<=5, 'FORWARD_ENDPOINT_REJECTED')
    else:
        lo,hi,maximum=limits[rid,label]
        require(lo<=rot<=hi and distance<=maximum, 'ROTATION_ENDPOINT_REJECTED')
    return dict(translation_cm=distance,rotation_deg=rot,longitudinal_cm=longitudinal,lateral_cm=lateral,peer_translation_cm=math.hypot(px,py),peer_rotation_deg=pr)


def persistent_proof(proof,label):
    require(proof.get('command')==COMMANDS[label] and proof.get('motor_profile')==list(profile('0',label)) and proof.get('ack_persisted') is True and proof.get('done_persisted') is True and proof.get('confirmation_method')=='PERSISTENT_FIRMWARE_STATE','PERSISTENT_ACTION_PROOF_MISMATCH')


def post_geometry(sup,s0,model,rid,label,before,after):
    require(sup.static(after)[0], 'POST_ORIENTED_STATIC_REJECTED')
    for scene in sup.scenes.values():
        q=s0.evaluate_static(after,model.bodies,scene)
        require(q['conservative_pass'] is True and q['physical_motion_authorized'] is False, 'POST_S0_REJECTED')
    gs=sup.gaps(rid,after[rid]);bs=sup.gaps(rid,before[rid])
    require(set(gs)==set(bs)=={'RAW_CONTACT_HYPOTHESIS','CORRECTED_CENTER_HYPOTHESIS'} and all(math.isfinite(v) for v in gs.values()) and min(gs.values())>=15,'POST_STAGE_FLOOR')
    if label=='FORWARD':
        require(min(bs[k]-gs[k] for k in gs)>=.2,'POST_FORWARD_PROGRESS')
    return gs

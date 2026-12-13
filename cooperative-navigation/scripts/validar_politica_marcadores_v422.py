"""Offline-only V422 dimensional policy audit. Never authorizes actuation."""
import argparse
import hashlib
import json
import math
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
POLICY = ROOT / 'config/robots/marker_acceptance_v422.json'
POLICY_SHA = 'dfdb0ea7c93f5d44759f6e103938efae31759371190d3c3e0a5a1521c3b06a76'
RIDS = ('0', '1')


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def verified(path, expected):
    require(digest(path) == expected, 'HASH_MISMATCH:' + str(path))
    return json.loads(Path(path).read_text())


def evaluate_size(rid, value, limits):
    require(rid in RIDS, 'UNKNOWN_ROBOT')
    valid = (type(value) in (float, int) and math.isfinite(value) and value >= 0)
    old = bool(valid and value <= 5.0)
    new = bool(valid and value <= limits[rid])
    return {'historical_pass': old, 'candidate_pass': new,
            'warning': new and not old,
            'status': 'INVALID' if not valid else 'WARN' if new and not old else 'PASS' if new else 'FAIL'}


def self_test():
    limits = {'0': 5.0, '1': 8.0}
    for rid in RIDS:
        for value in (0, 5, 5.000001, 5.958601240779493, 8, 8.000001, 11.323, -1, float('nan'), float('inf'), None, True, '5'):
            r = evaluate_size(rid, value, limits)
            valid = type(value) in (int, float) and math.isfinite(value) and value >= 0
            assert r['historical_pass'] == (valid and value <= 5)
            assert r['candidate_pass'] == (valid and value <= limits[rid])
            assert r['warning'] == (r['candidate_pass'] and not r['historical_pass'])
    try:
        evaluate_size('2', 0, limits)
    except ValueError:
        pass
    else:
        raise AssertionError('UNKNOWN_ROBOT_ACCEPTED')
    print('BOUNDARY AND INVALID INPUT TESTS: 27/27 PASS')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--self-test', action='store_true')
    args = p.parse_args()
    self_test()
    if args.self_test:
        return
    import numpy as np
    from src.navigation.localization_v422 import FrozenLocalization, drift
    from recuperar_calibracao_v422 import estimate, fixed, load_capture

    policy = verified(POLICY, POLICY_SHA)
    require(policy['navigation_authorized'] is False and policy['physical_validation_completed'] is False, 'UNEXPECTED_POLICY_AUTHORIZATION')
    require(policy['policy_requires_integration'] is True, 'POLICY_NOT_CANDIDATE')
    limits = {rid: policy['robots'][rid]['maximum_size_error_percent'] for rid in RIDS}
    require(limits == {'0': 5.0, '1': 8.0}, 'POLICY_LIMIT_MISMATCH')
    require(policy['historical_threshold_percent'] == 5 and policy['geometry'] == {'maximum_rms_px': 3.0, 'maximum_corner_error_px': 6.0, 'maximum_sensor_age_ms': 500}, 'UNEXPECTED_GEOMETRY_POLICY')
    loc = FrozenLocalization.load(ROOT)
    require(loc.heights == {rid: policy['robots'][rid]['marker_height_cm'] for rid in RIDS}, 'HEIGHT_MISMATCH')
    require(loc.sizes == {rid: policy['robots'][rid]['marker_size_cm'] for rid in RIDS}, 'SIZE_MISMATCH')
    shadow = ROOT / 'evidencias/localizacao/v422/shadow/20261211_222123_947848'
    target = ROOT / 'evidencias/calibracao/v422/elevated_planes_revalidation/A01_20261211_224528_168845'
    far = ROOT / 'evidencias/calibracao/v422/elevated_planes_revalidation/A03_20261211_153140_966949'
    rp = shadow / 'recovery_diagnostic_20261211_222325_685216.json'
    tp = target / 'target_session_recovery_20261211_224804_681723.json'
    fp = far / 'm4_validation_20261211_153208_153639.json'
    r = verified(rp, 'efc5a1829f9f167f4d66128bfa212ff6c1334ff106d48703d05d8b89b204f5e3')
    t = verified(tp, 'e30c9a296241ad2c654fd525b714cc7222b2d26dd5fe23767fbb21b146b48459')
    f = verified(fp, '4021d1f543ac83aa3993ab5ed1a8c27eba0055a4633cdbfcf236efeb5e9bdc9e')
    obs = shadow / 'observations.jsonl'
    require(digest(obs) == r['observations_sha256'], 'OBSERVATION_HASH_MISMATCH')
    rows = [json.loads(line) for line in obs.read_text().splitlines()]
    require(len(rows) == 60 and all(x['estimate_available'] and not x['navigation_authorized'] for x in rows), 'INVALID_SHADOW_ROWS')
    ta = target / 'acquisition.json'
    fa = far / 'acquisition.json'
    require(digest(ta) == t['acquisition_sha256'] and digest(fa) == f['acquisition_sha256'], 'ACQUISITION_HASH_MISMATCH')
    shadow_file = ROOT / 'evidencias/localizacao/v422/shadow/20261211_150802_792930/observations.jsonl'
    require(digest(shadow_file) == f['shadow_sha256'], 'FAR_REFERENCE_HASH_MISMATCH')
    far_reference = np.mean([fixed(json.loads(x)) for x in shadow_file.read_text().splitlines()], axis=0)
    datasets = {
        'SHADOW_RECOVERED': (rows[10:], r['results']['RECOVERED_CURRENT']['homography'], r['recovered_fixed_reference_px'], r['results']['RECOVERED_CURRENT']['robots'], [50,-45,105]),
        'TARGET_RECOVERED': (load_capture(ta)[5:], t['homography'], t['fixed_reference_px'], t['robots'], t['camera_xyz_cm']),
        'FAR_ZONE_P3_P4': (load_capture(fa), f['homography'], far_reference, f['results'], [50,-45,105]),
    }
    results = {}
    for name, (frames, H, ref, expected, camera) in datasets.items():
        H, ref, camera = (np.asarray(x, dtype=float) for x in (H, ref, camera))
        quality = [drift(fixed(row), ref) for row in frames]
        entries = []
        for row, q in zip(frames, quality):
            poses = {rid: estimate(rid, row, H, loc, camera) for rid in RIDS}
            metrics = {rid: evaluate_size(rid, poses[rid]['size_error_percent'], limits) for rid in RIDS}
            entries.append({'geometry_pass': q['pass'], 'poses': poses, 'dimensional_policy': metrics})
        summary = {'frames': len(entries), 'geometry_pass_frames': sum(e['geometry_pass'] for e in entries), 'robots': {}}
        for rid in RIDS:
            errors = [e['poses'][rid]['size_error_percent'] for e in entries]
            require(math.isclose(max(errors), expected[rid]['marker_size_max_error_percent'], abs_tol=1e-8, rel_tol=0), 'REPRODUCTION_FAILED:' + name + ':' + rid)
            decisions = [e['dimensional_policy'][rid] for e in entries]
            summary['robots'][rid] = {'max_error_percent': max(errors), 'historical_pass_frames': sum(d['historical_pass'] for d in decisions), 'candidate_pass_frames': sum(d['candidate_pass'] for d in decisions), 'warning_frames': sum(d['warning'] for d in decisions)}
        results[name] = {'summary': summary, 'frames': entries}
        print('\n' + name, json.dumps(summary, indent=2))
    require(results['FAR_ZONE_P3_P4']['summary']['robots']['1']['candidate_pass_frames'] == 0, 'FAR_ZONE_NEGATIVE_CONTROL_FAILED')
    print('HISTORICAL REPRODUCTION: PASS')
    print('FAR ZONE NEGATIVE CONTROL: PASS')
    report = {'experiment': 'V422_OFFLINE_MARKER_POLICY_AUDIT', 'policy_sha256': digest(POLICY), 'sources': {str(x.relative_to(ROOT)): digest(x) for x in (rp,tp,fp,obs,ta,fa,shadow_file)}, 'results': results, 'policy_active': False, 'physical_validation_completed': False, 'continuous_corridor_validated': False, 'active_models_modified': False, 'historical_evidence_modified': False, 'physical_commands_sent': 0, 'navigation_authorized': False}
    out = ROOT / 'evidencias/seguranca/v422' / ('marker_policy_audit_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f') + '.json')
    with out.open('x') as h:
        json.dump(report, h, indent=2, allow_nan=False)
        h.write('\n')
    print('REPORT:', out)
    print('SHA256:', digest(out))
    print('POLICY ACTIVE: False')
    print('PHYSICAL COMMANDS SENT: 0')
    print('NAVIGATION AUTHORIZED: False')


if __name__ == '__main__':
    main()

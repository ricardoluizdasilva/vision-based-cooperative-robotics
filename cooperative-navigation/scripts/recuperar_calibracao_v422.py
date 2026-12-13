"""Offline M4 session candidate. No motor interfaces or runtime publication."""
import argparse
import json
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

from src.navigation.localization_v422 import (
    FrozenLocalization, IDS, CROP, center, corners, matrix, project, drift, sha256,
)

ROOT = Path(__file__).resolve().parents[1]
CAMERA_SIZE = (4056, 3040)
RIDS = ('0', '1')


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def load_capture(path):
    data = json.loads(path.read_text())
    rows = data['records']
    require(data['capture_checks_passed'] is True, 'CAPTURE_FAILED')
    require(len(rows) == 10, 'EXPECTED_TEN_FRAMES')
    for r in rows:
        require(r['valid'] is True and r['scaler_crop'] == CROP, 'INVALID_CAPTURE')
        require(sorted(r['detected_ids']) == [0, 1, 10, 11, 12, 13], 'INVALID_IDS')
        for rid in (0, 1, *IDS):
            c = corners(r['marker_corners_px'][str(rid)])
            require(np.all(c >= 0) and np.all(c < CAMERA_SIZE), 'PIXEL_OUTSIDE_IMAGE')
    return rows


def fixed(row):
    return np.array([corners(row['marker_corners_px'][str(i)]) for i in IDS])


def recover(rows, world):
    refs = np.array([fixed(r) for r in rows])
    ref = refs.mean(axis=0)
    quality = [drift(r, ref) for r in refs]
    pixels = np.array([np.mean([center(r[i]) for r in refs], axis=0)
                       for i in range(len(IDS))], dtype=np.float32)
    require(cv2.isContourConvex(pixels), 'INVALID_MARKER_LAYOUT')
    require(cv2.isContourConvex(world), 'INVALID_WORLD_LAYOUT')
    H = matrix(cv2.getPerspectiveTransform(pixels, world))
    # Reject projective poles on the image rectangle.
    project([[0, 0], [4055, 0], [4055, 3039], [0, 3039]], H)
    return H, ref, quality


def estimate(rid, row, H, loc, camera):
    raw = corners(row['marker_corners_px'][rid])
    ground = project(raw, H)
    scale = 1 - loc.heights[rid] / camera[2]
    plane = camera[:2] + scale * (ground - camera[:2])
    xy = center(plane)
    edges = np.roll(plane, -1, axis=0) - plane
    direction = (edges[0] - edges[2]) / 2
    require(np.linalg.norm(direction) > 1e-12, 'INVALID_HEADING')
    heading = float((np.degrees(np.arctan2(direction[1], direction[0])) + loc.offsets[rid]) % 360)
    sides = np.linalg.norm(edges, axis=1)
    error = float(np.max(np.abs(100 * (sides / loc.sizes[rid] - 1))))
    return {'xy_cm': xy.tolist(), 'heading_deg': heading, 'sides_cm': sides.tolist(),
            'size_error_percent': error, 'inside_arena': bool(0 <= xy[0] <= 100 and 0 <= xy[1] <= 130)}


def assess(rows, H, reference, loc, camera, specifications):
    quality = [drift(fixed(r), reference) for r in rows]
    historical = [drift(fixed(r), loc.fixed['ORIGINAL']) for r in rows]
    session_pass = all(q['pass'] for q in quality)
    robots = {}
    for rid in RIDS:
        poses = [estimate(rid, r, H, loc, camera) for r in rows]
        xy = np.array([p['xy_cm'] for p in poses])
        h = np.array([p['heading_deg'] for p in poses])
        sizes = np.array([p['size_error_percent'] for p in poses])
        s = specifications.get(rid)
        result = {'mean_xy_cm': xy.mean(axis=0).tolist(), 'marker_size_max_error_percent': float(sizes.max()),
                  'marker_size_pass': bool(sizes.max() <= 5), 'inside_arena': all(p['inside_arena'] for p in poses),
                  'position_reference': 'marker_center', 'frames': poses, 'reference': s,
                  'point_validation_pass': False}
        if s is not None:
            errors = np.linalg.norm(xy - s['xy_cm'], axis=1)
            angles = np.abs((h - s['heading_deg'] + 180) % 360 - 180)
            result.update(position_rmse_cm=float(np.sqrt(np.mean(errors**2))), position_max_cm=float(errors.max()),
                          heading_max_error_deg=float(angles.max()), position_pass=bool(errors.max() <= 2),
                          heading_pass=bool(angles.max() <= 5))
            result['point_validation_pass'] = bool(session_pass and result['inside_arena'] and result['marker_size_pass']
                                                   and result['position_pass'] and result['heading_pass'])
        robots[rid] = result
    return {'session_pass': session_pass, 'session_geometry': quality, 'historical_geometry': historical,
            'historical_alert': any(not q['pass'] for q in historical), 'robots': robots}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--reference', type=Path, required=True)
    p.add_argument('--validate', type=Path, required=True)
    p.add_argument('--camera', nargs=3, type=float, required=True, metavar=('X','Y','Z'))
    p.add_argument('--thymio', nargs=3, type=float, metavar=('X','Y','HEADING'))
    p.add_argument('--keyestudio', nargs=3, type=float, metavar=('X','Y','HEADING'))
    p.add_argument('--thymio-reference', choices=['nominal','manual'], default='nominal')
    p.add_argument('--keyestudio-reference', choices=['nominal','manual'], default='nominal')
    p.add_argument('--reproduce', type=Path, help='Optional prior final corridor report; compare matrices and source hashes')
    a = p.parse_args()
    require(a.reference.resolve() != a.validate.resolve(), 'VALIDATION_MUST_BE_SEPARATE')
    require(sha256(a.reference) != sha256(a.validate), 'DUPLICATE_CAPTURE')
    loc = FrozenLocalization.load(ROOT)
    require(loc.heights == {'0': 5.0, '1': 19.45}, 'HEIGHT_MISMATCH')
    camera = np.array(a.camera, dtype=float)
    require(np.isfinite(camera).all() and camera[2] > max(loc.heights.values()), 'INVALID_CAMERA_POSITION')
    geo_path = ROOT / 'config/geometry_v422_100x130.json'
    geo = json.loads(geo_path.read_text())
    world = np.array([geo['aruco']['fixed_markers'][str(i)][:2] for i in IDS], dtype=np.float32)
    ref_rows, val_rows = load_capture(a.reference), load_capture(a.validate)
    # Prevent reuse of frame timestamps even if file names differ.
    rt = {r['sensor_timestamp_ns'] for r in ref_rows}
    vt = {r['sensor_timestamp_ns'] for r in val_rows}
    require(len(rt) == len(vt) == 10 and not rt & vt, 'REUSED_SENSOR_TIMESTAMPS')
    H, ref, fit_quality = recover(ref_rows, world)
    fit_pass = all(q['pass'] for q in fit_quality)
    specs = {}
    for rid, v, kind in [('0', a.thymio, a.thymio_reference), ('1', a.keyestudio, a.keyestudio_reference)]:
        if v is not None:
            require(np.isfinite(v).all() and 0 <= v[0] <= 100 and 0 <= v[1] <= 130, 'INVALID_EXPECTED_POSE')
            specs[rid] = {'xy_cm': v[:2], 'heading_deg': v[2], 'kind': kind,
                          'measurement_uncertainty_certified': False, 'heading_reference': 'nominal'}
    check = assess(val_rows, H, ref, loc, camera, specs)
    reproduction = None
    if a.reproduce:
        old = json.loads(a.reproduce.read_text())
        require(sha256(a.reference) == old['recovery_acquisition_sha256'], 'WRONG_REPRODUCTION_REFERENCE')
        old_model = old['results']['M4_RECOVERED']
        old_scenario = next(s for s in old_model['scenarios'].values() if s['acquisition_sha256'] == sha256(a.validate))
        reproduction = {'report_sha256': sha256(a.reproduce),
                        'matrix_matches': bool(np.allclose(H, old_model['homography'], rtol=0, atol=1e-10)),
                        'mean_poses_match': all(np.allclose(check['robots'][rid]['mean_xy_cm'], old_scenario['robots'][rid]['mean_xy_cm'], rtol=0, atol=1e-6) for rid in RIDS)}
        require(all(reproduction[k] for k in ('matrix_matches','mean_poses_match')), 'REPRODUCTION_FAILED')
    report = {'experiment': 'V422_M4_SESSION_RECOVERY', 'model': 'M4_DIRECT_RAW_HEIGHT',
              'reference': str(a.reference), 'reference_sha256': sha256(a.reference),
              'validation': str(a.validate), 'validation_sha256': sha256(a.validate),
              'geometry_sha256': sha256(geo_path), 'script_sha256': sha256(__file__),
              'camera_xyz_cm': camera.tolist(), 'marker_heights_cm': loc.heights, 'marker_sizes_cm': loc.sizes,
              'heading_offsets_deg': loc.offsets, 'crop': CROP, 'resolution': list(CAMERA_SIZE),
              'homography': H.tolist(), 'fixed_reference_px': ref.tolist(), 'reference_stability': fit_quality,
              'reference_stability_pass': fit_pass, 'independent_validation': check, 'reproduction': reproduction,
              'candidate_point_checks_pass': bool(fit_pass and all(r['point_validation_pass'] for r in check['robots'].values())),
              'robot_positions_used_for_fitting': False, 'candidate_only': True, 'ground_metric_validation_pending': True,
              'continuous_corridor_validated': False, 'localization_valid': False, 'navigation_authorized': False,
              'active_models_modified': False, 'safety_limits_modified': False, 'physical_commands_sent': 0}
    folder = ROOT / 'evidencias/calibracao/v422/session_recovery'
    folder.mkdir(parents=True, exist_ok=True)
    out = folder / ('candidate_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f') + '.json')
    with out.open('x') as f:
        json.dump(report, f, indent=2, allow_nan=False)
        f.write('\n')
    print('========== V422 REUSABLE SESSION RECOVERY ==========')
    print('REFERENCE STABILITY PASS:', fit_pass)
    print('INDEPENDENT SESSION PASS:', check['session_pass'])
    print('HISTORICAL ALERT:', check['historical_alert'])
    if reproduction: print('REPRODUCTION:', reproduction)
    for rid, r in check['robots'].items():
        print('ROBOT:', rid, json.dumps({k:v for k,v in r.items() if k != 'frames'}, indent=2))
    print('CANDIDATE POINT CHECKS PASS:', report['candidate_point_checks_pass'])
    print('REPORT:', out)
    print('SHA256:', sha256(out))
    print('GROUND METRIC VALIDATION PENDING: True')
    print('CONTINUOUS CORRIDOR VALIDATED: False')
    print('PHYSICAL COMMANDS SENT: 0')
    print('NAVIGATION AUTHORIZED: False')


if __name__ == '__main__':
    main()

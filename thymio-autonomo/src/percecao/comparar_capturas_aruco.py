#!/usr/bin/env python3
"""Diagnóstico de quatro capturas ArUco do ponto direita-frente.

Não altera a calibração. Requer imagens JPG e JSON de pose na pasta da sessão.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_DIR = ROOT / 'evidencias/localizacao_3d/sessao_controlada'
DEFAULT_EXTRINSICS = ROOT / 'config/camera/imx500_extrinsics_sessao_controlada.json'
STEMS = ['aruco_direita_frente', 'aruco_direita_frente_rep1',
         'aruco_direita_frente_rep2', 'aruco_direita_frente_rep3']
EXPECTED_M = np.array([0.35, 0.20, 0.073], dtype=float)


def angle_deg(a, b):
    a, b = np.asarray(a), np.asarray(b)
    return float(np.degrees(np.arccos(np.clip(np.dot(a, b) /
        (np.linalg.norm(a) * np.linalg.norm(b)), -1.0, 1.0))))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dir', type=Path, default=DEFAULT_DIR)
    parser.add_argument('--extrinsics', type=Path, default=DEFAULT_EXTRINSICS)
    args = parser.parse_args()
    folder = args.dir.resolve()
    with args.extrinsics.open(encoding='utf-8') as f:
        ext = json.load(f)
    R = np.asarray(ext['rotation_camera_to_arena'], dtype=float)
    t = np.asarray(ext['translation_camera_to_arena_m'], dtype=float)
    if R.shape != (3, 3) or t.shape != (3,):
        raise ValueError('Matriz R ou vetor t inválido')

    detector = cv2.aruco.ArucoDetector(
        cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50),
        cv2.aruco.DetectorParameters())
    records, thumbs = [], []
    for stem in STEMS:
        jpg, posefile = folder / (stem + '.jpg'), folder / (stem + '_pose.json')
        if not jpg.is_file() or not posefile.is_file():
            raise FileNotFoundError(f'Falta imagem ou JSON: {jpg} / {posefile}')
        image = cv2.imread(str(jpg))
        if image is None:
            raise RuntimeError(f'Imagem ilegível: {jpg}')
        with posefile.open(encoding='utf-8') as f:
            pose = json.load(f)
        if pose.get('marker_id') != 0 or not np.isclose(pose.get('marker_size_m', -1), .04):
            raise ValueError(f'ID ou dimensão ArUco inesperada em {posefile}')
        corners, ids, _ = detector.detectMarkers(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY))
        if ids is None or 0 not in ids.flatten():
            raise RuntimeError(f'ArUco ID 0 não detetado: {jpg}')
        idx = int(np.where(ids.flatten() == 0)[0][0])
        pts = np.asarray(corners[idx]).reshape(4, 2).astype(float)
        center = pts.mean(axis=0)
        sides = np.linalg.norm(np.roll(pts, -1, axis=0) - pts, axis=1)
        area = abs(float(cv2.contourArea(pts.astype(np.float32))))
        camera = np.asarray(pose['translation_camera_m'], dtype=float)
        rotation = np.asarray(pose['rotation_matrix'], dtype=float)
        estimated = R @ camera + t
        delta = (estimated - EXPECTED_M) * 100
        digest = hashlib.sha256(jpg.read_bytes()).hexdigest()
        rec = {
            'image': jpg.name, 'sha256': digest,
            'center_px': center.tolist(), 'side_lengths_px': sides.tolist(),
            'mean_side_px': float(sides.mean()), 'area_px2': area,
            'camera_xyz_cm': (camera * 100).tolist(),
            'arena_xyz_cm': (estimated * 100).tolist(),
            'error_xyz_cm': delta.tolist(),
            'error_xy_cm': float(np.linalg.norm(delta[:2])),
            'marker_normal_camera': rotation[:, 2].tolist(),
            'rms_reprojection_px': float(pose['rms_reprojection_px'])
        }
        records.append(rec)
        display = image.copy()
        cv2.polylines(display, [np.rint(pts).astype(np.int32)], True, (0, 255, 0), 3)
        cv2.circle(display, tuple(np.rint(center).astype(int)), 9, (0, 0, 255), -1)
        scale = min(680 / image.shape[1], 390 / image.shape[0])
        display = cv2.resize(display, None, fx=scale, fy=scale)
        cv2.putText(display, f'{stem}  erro XY={rec["error_xy_cm"]:.2f}cm',
                    (12, 30), cv2.FONT_HERSHEY_SIMPLEX, .55, (0, 255, 255), 2)
        thumbs.append(display)

    ref = records[0]
    print('\n=== COMPARAÇÃO DAS CAPTURAS — DIREITA/FRENTE ===')
    print('Posição real: X=35, Y=20, Z=7.3 cm')
    print(f'{"Imagem":32} {"dCentro(px)":>12} {"lado(px)":>10} {"dLado(%)":>10} {"dCam(cm)":>10} {"dNormal(°)":>11} {"erroXY(cm)":>11}')
    for rec in records:
        dc = np.linalg.norm(np.array(rec['center_px']) - ref['center_px'])
        dl = 100 * (rec['mean_side_px'] / ref['mean_side_px'] - 1)
        dcam = np.linalg.norm(np.array(rec['camera_xyz_cm']) - ref['camera_xyz_cm'])
        dn = angle_deg(rec['marker_normal_camera'], ref['marker_normal_camera'])
        rec['difference_vs_original'] = {
            'center_shift_px': float(dc), 'side_change_percent': float(dl),
            'camera_translation_distance_cm': float(dcam),
            'normal_angle_deg': float(dn)
        }
        print(f'{rec["image"]:32} {dc:12.2f} {rec["mean_side_px"]:10.2f} {dl:+10.2f} {dcam:10.2f} {dn:11.2f} {rec["error_xy_cm"]:11.2f}')
    print('\nDiferenças entre repetições (não confundir com precisão absoluta):')
    for i in range(1, len(records)):
        for j in range(i+1, len(records)):
            a, b = records[i], records[j]
            dist = np.linalg.norm(np.array(a['camera_xyz_cm']) - np.array(b['camera_xyz_cm']))
            print(f'  rep{i} vs rep{j}: {dist:.3f} cm (referencial da câmara)')
    print('\nSHA-256 idêntico?', len({r['sha256'] for r in records}) != len(records))
    print('Nota: imagens diferentes podem produzir exatamente os mesmos cantos/poses.')

    # Grelha 2x2 com painéis uniformes.
    height = max(x.shape[0] for x in thumbs)
    width = max(x.shape[1] for x in thumbs)
    panels = []
    for img in thumbs:
        panel = np.zeros((height, width, 3), dtype=np.uint8)
        panel[:img.shape[0], :img.shape[1]] = img
        panels.append(panel)
    montage = np.vstack([np.hstack(panels[:2]), np.hstack(panels[2:])])
    out_image = folder / 'comparacao_capturas_aruco.jpg'
    out_json = folder / 'comparacao_capturas_aruco.json'
    if not cv2.imwrite(str(out_image), montage):
        raise RuntimeError('Falha ao escrever imagem comparativa')
    with out_json.open('w', encoding='utf-8') as f:
        json.dump({'status': 'diagnostico', 'expected_xyz_cm': (EXPECTED_M*100).tolist(),
                   'extrinsics_file': str(args.extrinsics), 'records': records},
                  f, indent=2, ensure_ascii=False)
    print('\nImagem:', out_image)
    print('Relatório:', out_json)


if __name__ == '__main__':
    main()

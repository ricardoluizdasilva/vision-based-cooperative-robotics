#!/usr/bin/env python3
"""Localização planar experimental, sem controlo de motores."""
import argparse
import json
from pathlib import Path
import numpy as np
import cv2

ROOT = Path(__file__).resolve().parents[2]
INTRINSICS = ROOT / 'config/camera/imx500_intrinsics_modelo_simples.json'
EXTRINSICS = ROOT / 'config/camera/imx500_extrinsics_20261123.json'
ALTURA_M = 0.0725
OFFSET_CM = 2.8
MARKER_ID = 0


def intersectar(raio, R, C, altura):
    d = R @ np.asarray(raio, dtype=float)
    if not np.all(np.isfinite(d)) or abs(d[2]) < 1e-9:
        raise ValueError('Raio inválido ou paralelo ao plano')
    t = (altura - C[2]) / d[2]
    if not np.isfinite(t) or t <= 0:
        raise ValueError('Interseção atrás da câmara')
    return C + t*d


def localizar(image_path, altura):
    intr = json.loads(INTRINSICS.read_text())
    ext = json.loads(EXTRINSICS.read_text())
    K = np.asarray(intr['camera_matrix'], dtype=float)
    D = np.asarray(intr['distortion_coefficients'], dtype=float)
    R = np.asarray(ext['rotation_camera_to_arena'], dtype=float)
    C = np.asarray(ext['translation_camera_to_arena_m'], dtype=float)
    image = cv2.imread(str(image_path))
    if image is None or image.shape[1::-1] != (intr['image_width'], intr['image_height']):
        raise ValueError('Imagem ausente ou resolução incorreta')
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), cv2.aruco.DetectorParameters())
    corners, ids, _ = detector.detectMarkers(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY))
    matches = [] if ids is None else np.flatnonzero(ids.ravel() == MARKER_ID)
    if len(matches) != 1:
        raise ValueError('Esperado exatamente um marcador ID 0')
    p = np.asarray(corners[int(matches[0])], dtype=float).reshape(4,2)
    q = cv2.undistortPoints(p.reshape(-1,1,2), K, D).reshape(4,2)
    # Centro projetivo: interseção das diagonais no plano normalizado.
    h = np.column_stack((q, np.ones(4)))
    c = np.cross(np.cross(h[0],h[2]), np.cross(h[1],h[3]))
    if abs(c[2]) < 1e-12:
        raise ValueError('Centro projetivo degenerado')
    marker = intersectar(c/c[2], R, C, altura)
    # Manter a orientação 3D original para comparação controlada.
    a = 0.02
    obj = np.array([[-a,a,0],[a,a,0],[a,-a,0],[-a,-a,0]], dtype=float)
    ok, rv, tv = cv2.solvePnP(obj,p,K,D,flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        raise ValueError('Falha na orientação IPPE')
    normal = R @ cv2.Rodrigues(rv)[0][:,2]
    front = -normal[:2]
    if not np.all(np.isfinite(front)) or np.linalg.norm(front)<0.1:
        raise ValueError('Orientação inválida')
    front /= np.linalg.norm(front)
    center = marker[:2]*100 + OFFSET_CM*front
    return dict(status='experimental_not_navigation_validated', detected=True, aruco_id=0,
                marker_height_cm=altura*100, marker_arena_xyz_cm=(marker*100).tolist(),
                robot_center_xy_cm=center.tolist(), robot_heading_deg=float(np.degrees(np.arctan2(front[1],front[0]))),
                heading_method='IPPE_SQUARE', autorizacao_fisica=False)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--image',type=Path,required=True)
    p.add_argument('--output',type=Path)
    p.add_argument('--altura-cm',type=float,default=ALTURA_M*100)
    a=p.parse_args()
    if not np.isfinite(a.altura_cm) or a.altura_cm<=0:
        p.error('Altura inválida')
    result=localizar(a.image,a.altura_cm/100)
    out=a.output or a.image.with_name(a.image.stem+'_planar.json')
    out.write_text(json.dumps(result,indent=2,ensure_ascii=False,allow_nan=False),encoding='utf-8')
    print(json.dumps(result,indent=2,ensure_ascii=False))

if __name__=='__main__':
    main()

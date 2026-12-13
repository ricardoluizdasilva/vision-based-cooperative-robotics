#!/usr/bin/env python3
"""Localização experimental do Thymio a partir da pose do ArUco ID 0.

Reutiliza estimar_pose_aruco.py (sem duplicar o solvePnP).
Não envia comandos aos motores. O ângulo só é fornecido se for configurado
explicitamente o alinhamento entre a normal do marcador e a frente do robô.
"""
from pathlib import Path
import argparse
import json
import math
import subprocess
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_EXTRINSICS = ROOT / 'config/camera/imx500_extrinsics_20261123.json'
POSE_SCRIPT = ROOT / 'src/percecao/estimar_pose_aruco.py'


def load_json(path):
    with path.open(encoding='utf-8') as f:
        return json.load(f)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--image', type=Path, help='Imagem IMX500; gera _pose.json')
    source.add_argument('--pose-json', type=Path, help='JSON já gerado por estimar_pose_aruco.py')
    parser.add_argument('--extrinsics', type=Path, default=DEFAULT_EXTRINSICS)
    parser.add_argument('--marker-to-center-cm', type=float, default=None,
                        help='Distância horizontal do centro do ArUco ao centro do robô, no sentido oposto à frente (cm)')
    parser.add_argument('--front-normal-sign', type=int, choices=(-1, 1), default=None,
                        help='1: normal local +Z aponta para a frente; -1: aponta para trás')
    parser.add_argument('--heading-offset-deg', type=float, default=0.0,
                        help='Correção angular da normal projetada para a frente do robô')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()

    if args.image:
        image = args.image if args.image.is_absolute() else ROOT / args.image
        if not image.is_file():
            parser.error(f'Imagem não encontrada: {image}')
        subprocess.run([sys.executable, str(POSE_SCRIPT), '--image', str(image)], check=True)
        pose_file = image.with_name(image.stem + '_pose.json')
    else:
        pose_file = args.pose_json if args.pose_json.is_absolute() else ROOT / args.pose_json

    extrinsics_file = args.extrinsics if args.extrinsics.is_absolute() else ROOT / args.extrinsics
    pose = load_json(pose_file)
    extr = load_json(extrinsics_file)

    if int(pose['marker_id']) != 0:
        raise ValueError('É obrigatório ArUco ID 0 para o Thymio.')
    if not math.isclose(float(pose['marker_size_m']), 0.04, abs_tol=1e-5):
        raise ValueError('Pose calculada com tamanho diferente de 4 cm.')

    R_ca = np.asarray(extr['rotation_camera_to_arena'], dtype=float)
    t_ca = np.asarray(extr['translation_camera_to_arena_m'], dtype=float).reshape(3)
    R_cm = np.asarray(pose['rotation_matrix'], dtype=float)
    t_cm = np.asarray(pose['translation_camera_m'], dtype=float).reshape(3)
    if R_ca.shape != (3, 3) or R_cm.shape != (3, 3):
        raise ValueError('Matrizes de rotação devem ser 3x3.')

    marker_arena_cm = (R_ca @ t_cm + t_ca) * 100
    normal_arena = R_ca @ R_cm[:, 2]
    heading = None
    robot_center = None
    warnings = ['Localização experimental; não usar isoladamente para evitar quedas ou colisões.']

    if args.front_normal_sign is not None:
        front_xy = args.front_normal_sign * normal_arena[:2]
        if np.linalg.norm(front_xy) < 0.1:
            warnings.append('Normal quase vertical no referencial da arena: orientação XY indefinida.')
        else:
            theta = math.atan2(front_xy[1], front_xy[0]) + math.radians(args.heading_offset_deg)
            theta = (theta + math.pi) % (2 * math.pi) - math.pi
            heading = math.degrees(theta)
            if args.marker_to_center_cm is not None:
                robot_center = marker_arena_cm[:2] - args.marker_to_center_cm * np.array([
                    math.cos(theta), math.sin(theta)
                ])
    else:
        warnings.append('Orientação do Thymio não disponível: falta definir --front-normal-sign.')

    if robot_center is None:
        warnings.append('Centro do Thymio não determinado: não assumir que coincide com o ArUco.')
    if not (0 <= marker_arena_cm[0] <= 50 and 0 <= marker_arena_cm[1] <= 60):
        warnings.append('Centro estimado do marcador fora dos limites XY da arena.')

    result = {
        'robot_id': 'thymio', 'aruco_id': 0, 'detected': True,
        'status': 'experimental_not_navigation_validated',
        'marker_arena_xyz_cm': [round(float(v), 3) for v in marker_arena_cm],
        'marker_normal_arena': [round(float(v), 6) for v in normal_arena],
        'robot_center_xy_cm': None if robot_center is None else [round(float(v), 3) for v in robot_center],
        'robot_heading_deg': None if heading is None else round(heading, 3),
        'rms_reprojection_px': pose.get('rms_reprojection_px'),
        'pose_source': str(pose_file), 'extrinsics_source': str(extrinsics_file),
        'warnings': warnings,
    }
    output = args.output or pose_file.with_name(pose_file.stem.replace('_pose', '') + '_thymio_localizacao.json')
    if not output.is_absolute():
        output = ROOT / output
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(result, indent=2, ensure_ascii=False), encoding='utf-8')
    print(json.dumps(result, indent=2, ensure_ascii=False))
    print(f'\nRelatório: {output}')


if __name__ == '__main__':
    main()

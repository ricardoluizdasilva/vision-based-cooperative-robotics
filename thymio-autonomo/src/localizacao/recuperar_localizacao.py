"""
Recuperacao experimental de localizacao ArUco.

Permite comparar duas imagens quando uma delas
nao contem os quatro marcadores fixos.

Nao autoriza a navegacao fisica.
"""

import argparse
import json
import sys
from pathlib import Path

import cv2
import numpy as np


# =========================================================
# CONFIGURACAO
# =========================================================

ROOT = Path(__file__).resolve().parents[2]

sys.path.insert(0, str(ROOT / "src"))

from percecao.calibrar_arena_aruco import (
    carregar_configuracao,
    carregar_imagem,
    detetar_marcadores,
    calcular_homografia,
    centro_projetivo
)

CONFIG_PATH = ROOT / "config/arena/arena_95cm.json"

FIXED_IDS = [10, 11, 12, 13]

CAMERA_XY = np.array([25.0, -60.0])

HEADING_OFFSET_DEG = 0.0

RANSAC_THRESHOLD_PX = 3.0
MAX_RMSE_PX = 3.0

MIN_COMMON_MARKERS = 3
MIN_INLIERS_PER_MARKER = 3


# =========================================================
# GEOMETRIA
# =========================================================

def normalizar_angulo(angulo):

    return (angulo + 180) % 360 - 180


def projetar(pontos, H):

    resultado = cv2.perspectiveTransform(
        np.asarray(
            pontos,
            dtype=np.float64
        ).reshape(-1, 1, 2),
        H
    ).reshape(-1, 2)

    if not np.isfinite(resultado).all():
        raise RuntimeError("Projecao invalida.")

    return resultado


# =========================================================
# ALINHAMENTO ENTRE IMAGENS
# =========================================================

def alinhar_imagens(origem, referencia):

    comuns = [
        i for i in FIXED_IDS
        if i in origem and i in referencia
    ]

    if len(comuns) < MIN_COMMON_MARKERS:
        raise RuntimeError(
            "Marcadores comuns insuficientes."
        )

    pontos_origem = np.concatenate([
        origem[i]["vertices"]
        for i in comuns
    ]).astype(np.float64)

    pontos_referencia = np.concatenate([
        referencia[i]["vertices"]
        for i in comuns
    ]).astype(np.float64)

    T, mask = cv2.findHomography(
        pontos_origem,
        pontos_referencia,
        cv2.RANSAC,
        RANSAC_THRESHOLD_PX
    )

    if T is None or mask is None:
        raise RuntimeError(
            "Falha no alinhamento."
        )

    if (
        not np.isfinite(T).all()
        or np.linalg.matrix_rank(T) != 3
    ):
        raise RuntimeError(
            "Transformacao invalida."
        )

    projetados = projetar(
        pontos_origem,
        T
    )

    erros = np.linalg.norm(
        projetados - pontos_referencia,
        axis=1
    )

    rmse = float(
        np.sqrt(np.mean(erros ** 2))
    )

    inliers = mask.ravel().astype(bool)

    inliers_por_id = {
        str(marker_id): int(
            inliers[4*i:4*i+4].sum()
        )
        for i, marker_id in enumerate(comuns)
    }

    if (
        rmse > MAX_RMSE_PX
        or any(
            n < MIN_INLIERS_PER_MARKER
            for n in inliers_por_id.values()
        )
    ):
        raise RuntimeError(
            "Qualidade de alinhamento insuficiente."
        )

    diagnostico = {
        "common_fixed_ids": comuns,
        "alignment_rmse_px": rmse,
        "alignment_max_error_px": float(
            erros.max()
        ),
        "alignment_inliers": int(
            inliers.sum()
        ),
        "alignment_inliers_per_id": (
            inliers_por_id
        )
    }

    return T, diagnostico


# =========================================================
# LOCALIZACAO DO ROBOT
# =========================================================

def localizar(marcadores, H, config):

    robot = config["robots"]["thymio"]

    marker_id = robot["aruco_id"]

    if marker_id not in marcadores:
        raise RuntimeError(
            "Marcador do Thymio ausente."
        )

    vertices = marcadores[
        marker_id
    ]["vertices"]

    aparentes = projetar(vertices, H)

    altura_camera = config[
        "camera"
    ]["height_cm"]

    altura_marcador = robot[
        "marker_height_cm"
    ]

    if not 0 <= altura_marcador < altura_camera:
        raise RuntimeError(
            "Alturas fisicas invalidas."
        )

    fator = (
        1 - altura_marcador / altura_camera
    )

    corrigidos = (
        CAMERA_XY
        + fator * (aparentes - CAMERA_XY)
    )

    centro = centro_projetivo(corrigidos)

    vetor = corrigidos[1] - corrigidos[0]

    if np.linalg.norm(vetor) < 1e-8:
        raise RuntimeError(
            "Orientacao invalida."
        )

    theta = (
        np.arctan2(vetor[1], vetor[0])
        + np.radians(HEADING_OFFSET_DEG)
    )

    frente = np.array([
        np.cos(theta),
        np.sin(theta)
    ])

    esquerda = np.array([
        -np.sin(theta),
        np.cos(theta)
    ])

    posicao = (
        centro
        - robot[
            "marker_longitudinal_offset_cm"
        ] * frente
        - robot[
            "marker_lateral_offset_cm"
        ] * esquerda
    )

    heading = normalizar_angulo(
        np.degrees(theta)
    )

    return posicao, float(heading)


# =========================================================
# EXECUCAO PRINCIPAL
# =========================================================

def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--image-a",
        type=Path,
        required=True
    )

    parser.add_argument(
        "--image-b",
        type=Path,
        required=True
    )

    parser.add_argument(
        "--expected-dx",
        type=float,
        required=True
    )

    parser.add_argument(
        "--expected-dy",
        type=float,
        required=True
    )

    parser.add_argument(
        "--expected-rotation",
        type=float,
        default=0.0
    )

    parser.add_argument(
        "--output",
        type=Path,
        required=True
    )

    args = parser.parse_args()

    config = carregar_configuracao(
        CONFIG_PATH
    )

    imagem_a = carregar_imagem(
        args.image_a,
        config
    )

    imagem_b = carregar_imagem(
        args.image_b,
        config
    )

    a, _, _, _ = detetar_marcadores(
        imagem_a
    )

    b, _, _, _ = detetar_marcadores(
        imagem_b
    )

    completo_a = all(
        i in a for i in FIXED_IDS
    )

    completo_b = all(
        i in b for i in FIXED_IDS
    )

    diagnostico = None

    # Caso 1: ambas as imagens completas.
    if completo_a and completo_b:

        H_a, _, _, _, _ = (
            calcular_homografia(a, config)
        )

        H_b, _, _, _, _ = (
            calcular_homografia(b, config)
        )

        metodo = "independent_homographies"

    # Caso 2: recuperar imagem B.
    elif completo_a:

        H_a, _, _, _, _ = (
            calcular_homografia(a, config)
        )

        T, diagnostico = alinhar_imagens(
            b, a
        )

        H_b = H_a @ T

        metodo = "recover_b_from_a"

    # Caso 3: recuperar imagem A.
    elif completo_b:

        H_b, _, _, _, _ = (
            calcular_homografia(b, config)
        )

        T, diagnostico = alinhar_imagens(
            a, b
        )

        H_a = H_b @ T

        metodo = "recover_a_from_b"

    else:

        raise RuntimeError(
            "Nenhuma imagem possui as quatro "
            "referencias fixas."
        )

    pa, ha = localizar(a, H_a, config)
    pb, hb = localizar(b, H_b, config)

    delta = pb - pa

    esperado = np.array([
        args.expected_dx,
        args.expected_dy
    ])

    distancia = float(
        np.linalg.norm(delta)
    )

    distancia_esperada = float(
        np.linalg.norm(esperado)
    )

    erro_distancia = abs(
        distancia - distancia_esperada
    )

    variacao_angular = normalizar_angulo(
        hb - ha
    )

    erro_rotacao = abs(
        normalizar_angulo(
            variacao_angular
            - args.expected_rotation
        )
    )

    resultado = {
        "status": "experimental_comparison",
        "method": metodo,
        "image_a": str(args.image_a),
        "image_b": str(args.image_b),
        "detected_ids_a": sorted(a),
        "detected_ids_b": sorted(b),
        "alignment": diagnostico,
        "posicao_a_cm": pa.tolist(),
        "posicao_b_cm": pb.tolist(),
        "delta_x_cm": float(delta[0]),
        "delta_y_cm": float(delta[1]),
        "expected_delta_cm": esperado.tolist(),
        "distancia_esperada_cm": (
            distancia_esperada
        ),
        "distancia_estimada_cm": distancia,
        "erro_distancia_cm": erro_distancia,
        "erro_relativo_percent": (
            100 * erro_distancia
            / distancia_esperada
            if distancia_esperada > 0
            else None
        ),
        "erro_vetorial_cm": float(
            np.linalg.norm(delta - esperado)
        ),
        "orientacao_a_deg": ha,
        "orientacao_b_deg": hb,
        "variacao_angular_deg": (
            variacao_angular
        ),
        "rotacao_esperada_deg": (
            args.expected_rotation
        ),
        "erro_rotacao_deg": erro_rotacao,
        "camera_xy_validated": False,
        "lens_distortion_corrected": False,
        "independent_validation": False,
        "autorizacao_fisica": False
    }

    args.output.parent.mkdir(
        parents=True,
        exist_ok=True
    )

    with open(
        args.output,
        "w",
        encoding="utf-8"
    ) as f:

        json.dump(
            resultado,
            f,
            indent=4,
            ensure_ascii=False
        )

    print(json.dumps(
        resultado,
        indent=4,
        ensure_ascii=False
    ))

    print("\nEvidencia:", args.output)


if __name__ == "__main__":
    main()
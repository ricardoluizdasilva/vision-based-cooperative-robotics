"""
Localização do Thymio com marcador ArUco horizontal.

Utiliza homografia automática, compensação da altura
e correção do centro cinemático.

Implementação experimental.
Não autoriza o acionamento dos motores.
"""

import argparse
import json
import sys
from pathlib import Path

import cv2
import numpy as np


# =========================================================
# CONFIGURAÇÃO
# =========================================================

ROOT = Path(__file__).resolve().parents[2]

sys.path.insert(0, str(ROOT / "src"))

from percecao.calibrar_arena_aruco import (
    carregar_configuracao,
    carregar_imagem,
    detetar_marcadores,
    calcular_homografia,
    retificar_arena,
    centro_projetivo,
)


CONFIG_PATH = ROOT / "config/arena/arena_95cm.json"

IMAGE_PATH = (
    ROOT / "evidencias/montagem_camera"
    / "arena_95cm_full_resolution.jpg"
)

OUTPUT_DIR = (
    ROOT / "evidencias/localizacao_horizontal"
)

ARUCO_ID = 0

PIXELS_PER_CM = 10

# Valores provisórios, ainda não medidos.
CAMERA_X_CM = 25.0
CAMERA_Y_CM = -60.0

# Ajuste angular provisório.
MARKER_HEADING_OFFSET_DEG = 90.0


# =========================================================
# TRANSFORMAÇÕES GEOMÉTRICAS
# =========================================================

def projetar_pontos(pontos, H):

    pontos = np.asarray(
        pontos,
        dtype=np.float64
    ).reshape(-1, 1, 2)

    resultado = cv2.perspectiveTransform(
        pontos,
        H
    ).reshape(-1, 2)

    if not np.isfinite(resultado).all():
        raise RuntimeError(
            "Projeção contém valores inválidos."
        )

    return resultado


def compensar_altura(
    pontos,
    camera_xy,
    altura_camera,
    altura_marcador
):

    if not 0 <= altura_marcador < altura_camera:
        raise ValueError(
            "Altura do marcador inválida."
        )

    camera_xy = np.asarray(
        camera_xy,
        dtype=np.float64
    )

    fator = (
        1.0 - altura_marcador / altura_camera
    )

    return (
        camera_xy
        + fator * (pontos - camera_xy)
    )


def normalizar_angulo(angulo):

    return (angulo + 180.0) % 360.0 - 180.0


# =========================================================
# ORIENTAÇÃO
# =========================================================

def calcular_orientacao(
    vertices,
    offset_deg
):

    # Direção da aresta entre os vértices
    # canónicos 0 e 1 do marcador.
    vetor = vertices[1] - vertices[0]

    norma = np.linalg.norm(vetor)

    if norma < 1e-8:
        raise RuntimeError(
            "Não foi possível calcular a orientação."
        )

    angulo_marcador = np.degrees(
        np.arctan2(vetor[1], vetor[0])
    )

    angulo_robot = normalizar_angulo(
        angulo_marcador + offset_deg
    )

    return (
        float(angulo_marcador),
        float(angulo_robot)
    )


# =========================================================
# CENTRO CINEMÁTICO
# =========================================================

def calcular_centro_robot(
    centro_marcador,
    heading_deg,
    offset_longitudinal,
    offset_lateral
):

    theta = np.radians(heading_deg)

    frente = np.array([
        np.cos(theta),
        np.sin(theta)
    ])

    esquerda = np.array([
        -np.sin(theta),
        np.cos(theta)
    ])

    centro_robot = (
        centro_marcador
        - offset_longitudinal * frente
        - offset_lateral * esquerda
    )

    return centro_robot


# =========================================================
# VISUALIZAÇÃO
# =========================================================

def arena_para_pixel(ponto, comprimento):

    x, y = ponto

    return (
        int(round(x * PIXELS_PER_CM)),
        int(round(
            (comprimento - y) * PIXELS_PER_CM
        ))
    )


def desenhar_localizacao(
    imagem,
    centro_marcador,
    centro_robot,
    heading_deg,
    comprimento
):

    resultado = imagem.copy()

    p_marcador = arena_para_pixel(
        centro_marcador,
        comprimento
    )

    p_robot = arena_para_pixel(
        centro_robot,
        comprimento
    )

    theta = np.radians(heading_deg)

    ponta = centro_robot + 10.0 * np.array([
        np.cos(theta),
        np.sin(theta)
    ])

    p_ponta = arena_para_pixel(
        ponta,
        comprimento
    )

    # Centro corrigido do marcador: azul.
    cv2.circle(
        resultado,
        p_marcador,
        5,
        (255, 0, 0),
        -1
    )

    # Centro cinemático: vermelho.
    cv2.circle(
        resultado,
        p_robot,
        6,
        (0, 0, 255),
        -1
    )

    # Orientação do robô: verde.
    cv2.arrowedLine(
        resultado,
        p_robot,
        p_ponta,
        (0, 150, 0),
        3,
        tipLength=0.25
    )

    texto = (
        f"X={centro_robot[0]:.2f} cm "
        f"Y={centro_robot[1]:.2f} cm"
    )

    cv2.putText(
        resultado,
        texto,
        (10, 25),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.55,
        (0, 0, 0),
        2
    )

    cv2.putText(
        resultado,
        f"Heading={heading_deg:.2f} deg",
        (10, 50),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.55,
        (0, 0, 0),
        2
    )

    return resultado


# =========================================================
# EXECUÇÃO PRINCIPAL
# =========================================================

def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--image",
        type=Path,
        default=IMAGE_PATH
    )

    parser.add_argument(
        "--config",
        type=Path,
        default=CONFIG_PATH
    )

    parser.add_argument(
        "--output-dir",
        type=Path,
        default=OUTPUT_DIR
    )

    parser.add_argument(
        "--camera-x",
        type=float,
        default=CAMERA_X_CM
    )

    parser.add_argument(
        "--camera-y",
        type=float,
        default=CAMERA_Y_CM
    )

    parser.add_argument(
        "--heading-offset",
        type=float,
        default=MARKER_HEADING_OFFSET_DEG
    )

    args = parser.parse_args()

    args.output_dir.mkdir(
        parents=True,
        exist_ok=True
    )

    config = carregar_configuracao(
        args.config
    )

    imagem = carregar_imagem(
        args.image,
        config
    )

    marcadores, corners, ids, rejected = (
        detetar_marcadores(
            imagem,
            required_ids={0, 10, 11, 12, 13}
        )
    )

    if ARUCO_ID not in marcadores:
        raise RuntimeError(
            "Marcador do Thymio não detetado."
        )

    H, _, _, _, erros = calcular_homografia(
        marcadores,
        config
    )

    robot_config = config["robots"]["thymio"]

    altura_camera = config["camera"]["height_cm"]

    altura_marcador = robot_config[
        "marker_height_cm"
    ]

    camera_xy = np.array([
        args.camera_x,
        args.camera_y
    ])

    vertices_imagem = marcadores[
        ARUCO_ID
    ]["vertices"]

    # Projeção aparente no chão.
    vertices_aparentes = projetar_pontos(
        vertices_imagem,
        H
    )

    # Compensação da altura física.
    vertices_corrigidos = compensar_altura(
        vertices_aparentes,
        camera_xy,
        altura_camera,
        altura_marcador
    )

    centro_aparente = centro_projetivo(
        vertices_aparentes
    )

    centro_marcador = centro_projetivo(
        vertices_corrigidos
    )

    heading_marcador, heading_robot = (
        calcular_orientacao(
            vertices_corrigidos,
            args.heading_offset
        )
    )

    centro_robot = calcular_centro_robot(
        centro_marcador,
        heading_robot,
        robot_config[
            "marker_longitudinal_offset_cm"
        ],
        robot_config[
            "marker_lateral_offset_cm"
        ]
    )

    lados_cm = np.linalg.norm(
        np.roll(
            vertices_corrigidos,
            -1,
            axis=0
        ) - vertices_corrigidos,
        axis=1
    )

    lado_esperado = robot_config[
        "marker_size_cm"
    ]

    erro_dimensao = np.sqrt(
        np.mean(
            (lados_cm - lado_esperado) ** 2
        )
    )

    largura = config["arena"]["width_cm"]
    comprimento = config["arena"]["length_cm"]

    dentro_arena = bool(
        0 <= centro_robot[0] <= largura
        and
        0 <= centro_robot[1] <= comprimento
    )

    arena_retificada = retificar_arena(
        imagem,
        H,
        config
    )

    visualizacao = desenhar_localizacao(
        arena_retificada,
        centro_marcador,
        centro_robot,
        heading_robot,
        comprimento
    )

    output_image = (
        args.output_dir
        / "thymio_localizacao.jpg"
    )

    if not cv2.imwrite(
        str(output_image),
        visualizacao
    ):
        raise RuntimeError(
            "Erro ao guardar a visualização."
        )

    resultado = {
        "status": (
            "experimental_not_navigation_validated"
        ),
        "robot_id": "thymio",
        "aruco_id": ARUCO_ID,
        "detected": True,
        "detected_ids": sorted(marcadores),
        "camera_xyz_cm": [
            args.camera_x,
            args.camera_y,
            altura_camera
        ],
        "camera_xy_validated": False,
        "marker_height_cm": altura_marcador,
        "marker_apparent_xy_cm": (
            centro_aparente.tolist()
        ),
        "marker_corrected_xy_cm": (
            centro_marcador.tolist()
        ),
        "marker_corrected_vertices_cm": (
            vertices_corrigidos.tolist()
        ),
        "marker_sides_cm": lados_cm.tolist(),
        "marker_expected_side_cm": lado_esperado,
        "marker_dimension_rmse_cm": (
            float(erro_dimensao)
        ),
        "marker_heading_deg": heading_marcador,
        "heading_offset_deg": args.heading_offset,
        "robot_center_xy_cm": (
            centro_robot.tolist()
        ),
        "robot_heading_deg": heading_robot,
        "robot_center_inside_arena": dentro_arena,
        "homography_fit_rmse_cm": float(
            np.sqrt(np.mean(erros ** 2))
        ),
        "lens_distortion_corrected": False,
        "height_compensation_applied": True,
        "independent_validation": False,
        "heading_offset_validated": False,
        "autorizacao_fisica": False,
        "image": str(args.image)
    }

    output_json = (
        args.output_dir
        / "thymio_localizacao.json"
    )

    with open(
        output_json,
        "w",
        encoding="utf-8"
    ) as file:

        json.dump(
            resultado,
            file,
            indent=4,
            ensure_ascii=False
        )

    print(
        json.dumps(
            resultado,
            indent=4,
            ensure_ascii=False
        )
    )

    print("\nEvidências:")
    print(output_json)
    print(output_image)


if __name__ == "__main__":
    main()
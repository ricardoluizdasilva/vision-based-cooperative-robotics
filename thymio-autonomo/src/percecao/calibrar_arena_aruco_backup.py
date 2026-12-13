"""
Calibração automática da arena através de marcadores ArUco.

A homografia transforma coordenadas da imagem em
coordenadas métricas no plano da arena (Z = 0).

Não deve ser aplicada diretamente a marcadores elevados.
"""

import argparse
import json
from pathlib import Path

import cv2
import numpy as np


# =========================================================
# CONFIGURAÇÃO
# =========================================================

ROOT = Path(__file__).resolve().parents[2]

CONFIG_PATH = ROOT / "config/arena/arena_95cm.json"

IMAGE_PATH = (
    ROOT
    / "evidencias/montagem_camera"
    / "arena_95cm_full_resolution.jpg"
)

OUTPUT_DIR = (
    ROOT / "evidencias/calibracao_aruco_95cm"
)

REQUIRED_IDS = [10, 11, 12, 13]

PIXELS_PER_CM = 10

EPSILON = 1e-10


# =========================================================
# CARREGAMENTO
# =========================================================

def carregar_configuracao(path):

    with open(path, encoding="utf-8") as file:
        return json.load(file)


def carregar_imagem(path, config):

    imagem = cv2.imread(str(path))

    if imagem is None:
        raise RuntimeError(
            f"Imagem não encontrada: {path}"
        )

    altura, largura = imagem.shape[:2]

    esperado = (
        config["camera"]["image_width_px"],
        config["camera"]["image_height_px"]
    )

    if (largura, altura) != esperado:
        raise RuntimeError(
            f"Resolução incorreta: "
            f"{largura}x{altura}. "
            f"Esperado: {esperado}"
        )

    return imagem


# =========================================================
# GEOMETRIA
# =========================================================

def centro_projetivo(vertices):
    """
    Calcula a interseção das diagonais
    através de coordenadas homogéneas.
    """

    pontos = np.column_stack(
        (
            vertices.astype(np.float64),
            np.ones(4)
        )
    )

    diagonal_1 = np.cross(
        pontos[0], pontos[2]
    )

    diagonal_2 = np.cross(
        pontos[1], pontos[3]
    )

    centro = np.cross(
        diagonal_1, diagonal_2
    )

    if abs(centro[2]) < EPSILON:
        raise RuntimeError(
            "Interseção das diagonais inválida."
        )

    return centro[:2] / centro[2]


# =========================================================
# DETEÇÃO ARUCO
# =========================================================

def detetar_marcadores(imagem):

    gray = cv2.cvtColor(
        imagem,
        cv2.COLOR_BGR2GRAY
    )

    dictionary = (
        cv2.aruco.getPredefinedDictionary(
            cv2.aruco.DICT_4X4_50
        )
    )

    parameters = cv2.aruco.DetectorParameters()

    parameters.cornerRefinementMethod = (
        cv2.aruco.CORNER_REFINE_SUBPIX
    )

    detector = cv2.aruco.ArucoDetector(
        dictionary,
        parameters
    )

    corners, ids, rejected = (
        detector.detectMarkers(gray)
    )

    if ids is None:
        raise RuntimeError(
            "Nenhum marcador detetado."
        )

    marcadores = {}

    for marker_id, pontos in zip(
        ids.flatten(), corners
    ):

        marker_id = int(marker_id)

        if marker_id in marcadores:
            raise RuntimeError(
                f"ID duplicado: {marker_id}"
            )

        vertices = pontos.reshape(4, 2)

        marcadores[marker_id] = {
            "vertices": vertices,
            "centro": centro_projetivo(vertices)
        }

    return marcadores, corners, ids, rejected


# =========================================================
# HOMOGRAFIA
# =========================================================

def calcular_homografia(marcadores, config):

    pontos_imagem = []
    pontos_arena = []

    referencias = config["aruco"]["fixed_markers"]

    for marker_id in REQUIRED_IDS:

        if marker_id not in marcadores:
            raise RuntimeError(
                f"Marcador obrigatório ausente: "
                f"ID {marker_id}"
            )

        pontos_imagem.append(
            marcadores[marker_id]["centro"]
        )

        pontos_arena.append(
            referencias[str(marker_id)][:2]
        )

    pontos_imagem = np.asarray(
        pontos_imagem,
        dtype=np.float64
    )

    pontos_arena = np.asarray(
        pontos_arena,
        dtype=np.float64
    )

    H, _ = cv2.findHomography(
        pontos_imagem,
        pontos_arena,
        method=0
    )

    if H is None:
        raise RuntimeError(
            "Não foi possível calcular a homografia."
        )

    if not np.isfinite(H).all():
        raise RuntimeError(
            "Homografia contém valores inválidos."
        )

    if np.linalg.matrix_rank(H) != 3:
        raise RuntimeError(
            "Homografia singular."
        )

    projetados = cv2.perspectiveTransform(
        pontos_imagem.reshape(-1, 1, 2),
        H
    ).reshape(-1, 2)

    erros = np.linalg.norm(
        projetados - pontos_arena,
        axis=1
    )

    return (
        H,
        pontos_imagem,
        pontos_arena,
        projetados,
        erros
    )


# =========================================================
# RETIFICAÇÃO
# =========================================================

def retificar_arena(imagem, H, config):

    largura = config["arena"]["width_cm"]
    comprimento = config["arena"]["length_cm"]

    escala = PIXELS_PER_CM

    transformacao_visual = np.array([
        [escala, 0, 0],
        [0, -escala, comprimento * escala],
        [0, 0, 1]
    ], dtype=np.float64)

    H_visual = transformacao_visual @ H

    largura_px = round(largura * escala) + 1
    altura_px = round(comprimento * escala) + 1

    return cv2.warpPerspective(
        imagem,
        H_visual,
        (largura_px, altura_px)
    )


def guardar_imagem(path, imagem):

    if not cv2.imwrite(str(path), imagem):
        raise RuntimeError(
            f"Erro ao guardar: {path}"
        )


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

    args = parser.parse_args()

    args.output_dir.mkdir(
        parents=True,
        exist_ok=True
    )

    config = carregar_configuracao(args.config)

    imagem = carregar_imagem(
        args.image,
        config
    )

    marcadores, corners, ids, rejected = (
        detetar_marcadores(imagem)
    )

    (
        H,
        pontos_imagem,
        pontos_arena,
        projetados,
        erros
    ) = calcular_homografia(
        marcadores,
        config
    )

    anotada = imagem.copy()

    cv2.aruco.drawDetectedMarkers(
        anotada,
        corners,
        ids
    )

    referencias = []

    for i, marker_id in enumerate(REQUIRED_IDS):

        centro = pontos_imagem[i]

        x, y = np.round(centro).astype(int)

        cv2.circle(
            anotada,
            (x, y),
            6,
            (0, 0, 255),
            -1
        )

        referencias.append({
            "id": marker_id,
            "image_xy_px": centro.tolist(),
            "arena_xy_cm": pontos_arena[i].tolist(),
            "projected_xy_cm": projetados[i].tolist(),
            "fit_error_cm": float(erros[i])
        })

    arena_retificada = retificar_arena(
        imagem,
        H,
        config
    )

    np.save(
        args.output_dir / "homografia_cm.npy",
        H
    )

    guardar_imagem(
        args.output_dir / "arena_anotada.jpg",
        anotada
    )

    guardar_imagem(
        args.output_dir / "arena_retificada.jpg",
        arena_retificada
    )

    resultado = {
        "status": "experimental_ground_plane",
        "image": str(args.image),
        "config": str(args.config),
        "detected_ids": sorted(marcadores.keys()),
        "rejected_candidates": len(rejected),
        "references": referencias,
        "homography_image_to_arena_cm": H.tolist(),
        "fit_rmse_cm": float(
            np.sqrt(np.mean(erros ** 2))
        ),
        "lens_distortion_corrected": False,
        "independent_validation": False,
        "robot_height_compensated": False,
        "autorizacao_fisica": False
    }

    output_json = (
        args.output_dir
        / "calibracao_resultados.json"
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

    print("\nEvidências guardadas em:")
    print(args.output_dir)


if __name__ == "__main__":
    main()
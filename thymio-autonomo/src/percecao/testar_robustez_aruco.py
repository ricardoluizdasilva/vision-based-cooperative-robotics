
"""
Teste de robustez da detecao ArUco.

Nao altera a calibracao.
Nao aciona os motores.
"""

import cv2
import numpy as np
from pathlib import Path


# =========================================================
# CONFIGURACAO
# =========================================================

ROOT = Path(__file__).resolve().parents[2]

SESSION = (
    ROOT / "evidencias/navegacao_autonoma"
    / "20261130T115154_271497Z"
    / "iteracao_001"
)

REQUIRED_IDS = {0, 10, 11, 12, 13}

SCALE = 1.5

CLAHE_CLIP_LIMIT = 2.0
CLAHE_TILE_SIZE = (8, 8)

DICTIONARY = cv2.aruco.DICT_4X4_50


# =========================================================
# DETETOR ARUCO
# =========================================================

dictionary = cv2.aruco.getPredefinedDictionary(
    DICTIONARY
)

parameters = cv2.aruco.DetectorParameters()

parameters.cornerRefinementMethod = (
    cv2.aruco.CORNER_REFINE_SUBPIX
)

detector = cv2.aruco.ArucoDetector(
    dictionary,
    parameters
)


# =========================================================
# PRE-PROCESSAMENTO
# =========================================================

def preparar_imagens(imagem):

    gray = cv2.cvtColor(
        imagem,
        cv2.COLOR_BGR2GRAY
    )

    clahe = cv2.createCLAHE(
        clipLimit=CLAHE_CLIP_LIMIT,
        tileGridSize=CLAHE_TILE_SIZE
    )

    contraste = clahe.apply(gray)

    blur = cv2.GaussianBlur(
        gray, (0, 0), 1.0
    )

    nitidez = cv2.addWeighted(
        gray, 1.5,
        blur, -0.5,
        0
    )

    ampliada = cv2.resize(
        gray,
        None,
        fx=SCALE,
        fy=SCALE,
        interpolation=cv2.INTER_CUBIC
    )

    ampliada_clahe = cv2.resize(
        contraste,
        None,
        fx=SCALE,
        fy=SCALE,
        interpolation=cv2.INTER_CUBIC
    )

    return {
        "original": gray,
        "clahe": contraste,
        "nitidez": nitidez,
        "ampliada": ampliada,
        "ampliada_clahe": ampliada_clahe
    }


# =========================================================
# TESTE
# =========================================================

def testar(path):

    imagem = cv2.imread(str(path))

    if imagem is None:
        raise RuntimeError(
            f"Imagem indisponivel: {path}"
        )

    print("\nImagem:", path.parent.name)

    print("-" * 70)

    for nome, variante in preparar_imagens(
        imagem
    ).items():

        corners, ids, rejected = (
            detector.detectMarkers(variante)
        )

        lista_ids = (
            list(map(int, ids.flatten()))
            if ids is not None
            else []
        )

        encontrados = set(lista_ids)

        ausentes = REQUIRED_IDS - encontrados

        duplicados = (
            len(lista_ids) != len(encontrados)
        )

        completo = (
            not ausentes and not duplicados
        )

        print(
            f"{nome:<20} | "
            f"IDs: {str(sorted(encontrados)):<20} | "
            f"Ausentes: {str(sorted(ausentes)):<12} | "
            f"{'OK' if completo else 'FALHA'}"
        )


# =========================================================
# EXECUCAO PRINCIPAL
# =========================================================

def main():

    for tentativa in range(1, 4):

        path = (
            SESSION
            / f"tentativa_{tentativa:02d}"
            / "arena.jpg"
        )

        testar(path)


if __name__ == "__main__":
    main()

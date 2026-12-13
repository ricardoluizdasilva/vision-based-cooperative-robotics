
"""
Navegacao autonoma do Thymio com ArUco e YOLO.

Versao 1:
- Captura automatica da arena.
- Localizacao do Thymio.
- Detecao e localizacao do objeto.
- Decisao de movimento.
- Verificacao geometrica.
- Simulacao sem acionamento dos motores.
"""

import json
import math
import subprocess
import sys
from datetime import datetime, timezone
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
    detetar_marcadores,
    calcular_homografia
)

from navegacao.navegar_ate_objeto import decidir

from navegacao.seguranca_navegacao import (
    verificar_segmento
)

CONFIG_PATH = ROOT / "config/arena/arena_95cm.json"

EVIDENCIAS = ROOT / "evidencias/navegacao_autonoma"

LOCALIZADOR = (
    ROOT / "src/localizacao/localizar_thymio_horizontal.py"
)

DETECTOR = (
    ROOT / "src/percecao/detetar_objetos_yolo.py"
)

MODEL_PATH = ROOT / "modelos/yolo/yolov8n.pt"

YOLO_ENV = "thymio-yolo"

CAMERA_WIDTH = 4056
CAMERA_HEIGHT = 3040

CAMERA_X_CM = 25.0
CAMERA_Y_CM = -60.0

HEADING_OFFSET_DEG = -90.0

YOLO_IMAGE_SIZE = 1280

TARGET_CLASS = "cup"
MIN_CONFIDENCE = 0.25

# Parametros experimentais.
TARGET_RADIUS_CM = 5.0
MAX_MARKER_RMSE_CM = 0.8

LINEAR_SPEED_CM_S = 3.2

CAPTURE_TIMEOUT_MS = 1000
PROCESS_TIMEOUT_S = 120


# =========================================================
# FUNCOES AUXILIARES
# =========================================================

def executar(comando):

    print("\nExecutando:")
    print(" ".join(map(str, comando)))

    subprocess.run(
        list(map(str, comando)),
        cwd=ROOT,
        check=True,
        timeout=PROCESS_TIMEOUT_S
    )


def carregar_json(path):

    with open(path, encoding="utf-8") as f:
        return json.load(f)


def guardar_json(path, dados):

    with open(path, "w", encoding="utf-8") as f:
        json.dump(
            dados,
            f,
            indent=4,
            ensure_ascii=False
        )


def criar_sessao():

    timestamp = datetime.now(
        timezone.utc
    ).strftime("%Y%m%dT%H%M%S_%fZ")

    pasta = EVIDENCIAS / timestamp

    pasta.mkdir(
        parents=True,
        exist_ok=False
    )

    return pasta


# =========================================================
# CAPTURA DA ARENA
# =========================================================

def capturar_imagem(pasta):

    imagem = pasta / "arena.jpg"

    executar([
        "rpicam-still",
        "--nopreview",
        "--timeout", CAPTURE_TIMEOUT_MS,
        "--width", CAMERA_WIDTH,
        "--height", CAMERA_HEIGHT,
        "--mode", f"{CAMERA_WIDTH}:{CAMERA_HEIGHT}",
        "-o", imagem
    ])

    if not imagem.is_file():
        raise RuntimeError("Captura indisponivel.")

    return imagem


# =========================================================
# LOCALIZACAO DO THYMIO
# =========================================================

def localizar_thymio(imagem, pasta):

    output = pasta / "thymio"

    executar([
        sys.executable,
        LOCALIZADOR,
        "--image", imagem,
        "--config", CONFIG_PATH,
        "--camera-x", CAMERA_X_CM,
        "--camera-y", CAMERA_Y_CM,
        "--heading-offset", HEADING_OFFSET_DEG,
        "--output-dir", output
    ])

    robot = carregar_json(
        output / "thymio_localizacao.json"
    )

    if not robot["detected"]:
        raise RuntimeError("Thymio nao detetado.")

    if not robot["robot_center_inside_arena"]:
        raise RuntimeError("Thymio fora da arena.")

    rmse = robot["marker_dimension_rmse_cm"]

    if (
        not math.isfinite(rmse)
        or rmse > MAX_MARKER_RMSE_CM
    ):
        raise RuntimeError(
            f"Geometria do marcador invalida: {rmse}"
        )

    return robot


# =========================================================
# DETECAO YOLO
# =========================================================

def detetar_objeto(imagem, pasta):

    output = pasta / "yolo"

    executar([
        "conda", "run",
        "--no-capture-output",
        "-n", YOLO_ENV,
        "python",
        DETECTOR,
        "--image", imagem,
        "--model", MODEL_PATH,
        "--imgsz", YOLO_IMAGE_SIZE,
        "--output-dir", output
    ])

    return carregar_json(
        output / "objetos_detetados.json"
    )


# =========================================================
# LOCALIZACAO DO OBJETO NA ARENA
# =========================================================

def localizar_objeto(imagem_path, yolo, pasta):

    config = carregar_configuracao(
        CONFIG_PATH
    )

    imagem = cv2.imread(str(imagem_path))

    if imagem is None:
        raise RuntimeError("Imagem invalida.")

    if (
        Path(yolo["image"]).resolve()
        != imagem_path.resolve()
    ):
        raise RuntimeError("Imagem YOLO incompatível.")

    if yolo["image_resolution_px"] != [
        imagem.shape[1], imagem.shape[0]
    ]:
        raise RuntimeError("Resolucao incompatível.")

    marcadores, _, _, _ = detetar_marcadores(
        imagem
    )

    H, _, _, _, _ = calcular_homografia(
        marcadores,
        config
    )

    largura = config["arena"]["width_cm"]
    comprimento = config["arena"]["length_cm"]

    alvos = []

    for objeto in yolo["objects"]:

        if objeto["class_name"] != TARGET_CLASS:
            continue

        confianca = objeto["confidence"]

        if (
            not math.isfinite(confianca)
            or confianca < MIN_CONFIDENCE
        ):
            continue

        ponto = np.asarray(
            objeto["ground_reference_px"],
            dtype=np.float64
        ).reshape(1, 1, 2)

        ponto_cm = cv2.perspectiveTransform(
            ponto, H
        ).reshape(2)

        x, y = map(float, ponto_cm)

        if not np.isfinite(ponto_cm).all():
            continue

        if not (
            0 <= x <= largura
            and 0 <= y <= comprimento
        ):
            continue

        alvos.append({
            "class_name": TARGET_CLASS,
            "confidence": confianca,
            "position_xy_cm": [x, y],
            "inside_arena": True
        })

    if len(alvos) != 1:
        raise RuntimeError(
            f"Esperado um alvo unico; encontrados: {len(alvos)}"
        )

    resultado = {
        "status": "experimental_target_localization",
        "image": str(imagem_path),
        "target": alvos[0],
        "target_count": len(alvos),
        "ground_reference_validated": False,
        "autorizacao_fisica": False
    }

    guardar_json(
        pasta / "localizacao_objeto.json",
        resultado
    )

    return resultado


# =========================================================
# VERIFICACAO GEOMETRICA
# =========================================================

def verificar_movimento(decisao):

    inicio = np.asarray(
        decisao["robot_position_cm"],
        dtype=float
    )

    fim = inicio.copy()

    comando = decisao["decision"]

    if comando == "MOVE_FORWARD":

        theta = math.radians(
            decisao["robot_heading_deg"]
        )

        duracao = decisao["impulse"]["duracao_s"]

        distancia = LINEAR_SPEED_CM_S * duracao

        fim += distancia * np.array([
            math.cos(theta),
            math.sin(theta)
        ])

    tx, ty = decisao["target_position_cm"]

    obstaculos = [
        (tx, ty, TARGET_RADIUS_CM)
    ]

    seguranca = verificar_segmento(
        inicio.tolist(),
        fim.tolist(),
        obstaculos
    )

    return {
        "centro_inicial_cm": inicio.tolist(),
        "centro_previsto_cm": fim.tolist(),
        "seguranca": seguranca
    }


# =========================================================
# EXECUCAO PRINCIPAL
# =========================================================

def main():

    pasta = criar_sessao()

    print("\nSessao:", pasta)

    try:

        # 1. Capturar uma imagem nova.
        imagem = capturar_imagem(pasta)

        # 2. Localizar o Thymio.
        robot = localizar_thymio(
            imagem, pasta
        )

        # 3. Detetar o objeto.
        yolo = detetar_objeto(
            imagem, pasta
        )

        # 4. Localizar o objeto.
        objeto = localizar_objeto(
            imagem, yolo, pasta
        )

        # 5. Calcular a decisao.
        decisao = decidir(robot, objeto)

        # 6. Verificar a geometria.
        verificacao = verificar_movimento(
            decisao
        )

        resultado = {
            "status": "simulation_only",
            "image": str(imagem),
            "decisao": decisao,
            "verificacao": verificacao,
            "motores_acionados": False,
            "autorizacao_fisica": False
        }

        if decisao["decision"] == "STOP":

            resultado["comando_final"] = "STOP"

        elif verificacao["seguranca"][
            "geometria_aceite"
        ]:

            resultado["comando_final"] = (
                decisao["decision"]
            )

        else:

            resultado["comando_final"] = (
                "STOP_SECURITY"
            )

        guardar_json(
            pasta / "resultado.json",
            resultado
        )

        print("\nRESULTADO INTEGRADO")

        print(json.dumps(
            resultado,
            indent=4,
            ensure_ascii=False
        ))

    except Exception as erro:

        resultado = {
            "status": "error",
            "error": str(erro),
            "comando_final": "STOP",
            "motores_acionados": False,
            "autorizacao_fisica": False
        }

        guardar_json(
            pasta / "resultado.json",
            resultado
        )

        print(json.dumps(
            resultado,
            indent=4
        ))

        sys.exit(1)

    finally:

        print("\nEvidencias:", pasta)


if __name__ == "__main__":
    main()

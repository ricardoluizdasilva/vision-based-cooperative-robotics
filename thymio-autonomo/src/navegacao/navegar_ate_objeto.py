
"""
Navegacao visual do Thymio ate um objeto
detetado pelo YOLO.

Versao 1 - simulacao, sem acionamento dos motores.
"""

import argparse
import json
import math
from pathlib import Path


# =========================================================
# CONFIGURACAO
# =========================================================

ROOT = Path(__file__).resolve().parents[2]

BASE = ROOT / "evidencias/yolo"

ROBOT_JSON = (
    BASE / "localizacao_thymio_v3"
    / "thymio_localizacao.json"
)

TARGET_JSON = BASE / "localizacao_objeto.json"

OUTPUT_JSON = BASE / "decisao_navegacao.json"

ARENA_WIDTH_CM = 50.0
ARENA_LENGTH_CM = 60.0

STOP_DISTANCE_CM = 22.0  # fallback para evidencias antigas
CENTRO_FRENTE_CM = 7.8
DISTANCIA_LIVRE_PRETENDIDA_CM = 8.0

ANGLE_TOLERANCE_DEG = 10.0

MOTOR_SPEED_LINEAR = 200
MOTOR_SPEED_ANGULAR = 100

IMPULSE_DURATION_S = 0.5

LINEAR_SPEED_CM_S = 12.0
ANGULAR_SPEED_DEG_S = 34.5

MIN_CONFIDENCE = 0.25


# =========================================================
# FUNCOES AUXILIARES
# =========================================================

def carregar_json(path):

    with open(path, encoding="utf-8") as f:
        return json.load(f)


def normalizar_angulo(angulo):

    return (angulo + 180) % 360 - 180


def dentro_arena(x, y):

    return (
        0 <= x <= ARENA_WIDTH_CM
        and
        0 <= y <= ARENA_LENGTH_CM
    )


# =========================================================
# DECISAO DE NAVEGACAO
# =========================================================

def decidir(robot, objeto):

    if not robot["detected"]:
        raise RuntimeError("Thymio nao detetado.")

    alvo = objeto["target"]

    if alvo["confidence"] < MIN_CONFIDENCE:
        raise RuntimeError("Confianca insuficiente.")

    rx, ry = robot["robot_center_xy_cm"]

    theta = robot["robot_heading_deg"]

    tx, ty = alvo["position_xy_cm"]

    if not all(map(math.isfinite, [
        rx, ry, theta, tx, ty
    ])):
        raise RuntimeError("Coordenadas invalidas.")

    if not dentro_arena(rx, ry):
        raise RuntimeError("Thymio fora da arena.")

    if not dentro_arena(tx, ty):
        raise RuntimeError("Objeto fora da arena.")

    dx = tx - rx
    dy = ty - ry

    distancia = math.hypot(dx, dy)

    angulo_alvo = math.degrees(
        math.atan2(dy, dx)
    )

    erro_angular = normalizar_angulo(
        angulo_alvo - theta
    )

    raio = float(alvo.get("radius_cm", 5.0))
    if not math.isfinite(raio) or not 0 < raio <= 7:
        raise ValueError("Raio invalido")
    livre = float(alvo.get("clearance_cm", DISTANCIA_LIVRE_PRETENDIDA_CM))
    if not math.isfinite(livre) or livre < 8:
        raise ValueError("Distancia livre invalida")
    paragem = CENTRO_FRENTE_CM + raio + livre if "radius_cm" in alvo else STOP_DISTANCE_CM
    impulso = None

    # Caso 1: distancia de paragem atingida.
    if distancia <= paragem:

        decisao = "STOP"

    # Caso 2: rodar para a esquerda.
    elif erro_angular > ANGLE_TOLERANCE_DEG:

        decisao = "TURN_LEFT"

        impulso = {
            "motor_esquerdo": -MOTOR_SPEED_ANGULAR,
            "motor_direito": MOTOR_SPEED_ANGULAR,
            "duracao_s": IMPULSE_DURATION_S
        }

    # Caso 3: rodar para a direita.
    elif erro_angular < -ANGLE_TOLERANCE_DEG:

        decisao = "TURN_RIGHT"

        impulso = {
            "motor_esquerdo": MOTOR_SPEED_ANGULAR,
            "motor_direito": -MOTOR_SPEED_ANGULAR,
            "duracao_s": IMPULSE_DURATION_S
        }

    # Caso 4: avancar.
    else:

        decisao = "MOVE_FORWARD"

        impulso = {
            "motor_esquerdo": MOTOR_SPEED_LINEAR,
            "motor_direito": MOTOR_SPEED_LINEAR,
            "duracao_s": IMPULSE_DURATION_S
        }

    resultado = {
        "status": "simulation_only",
        "robot_position_cm": [rx, ry],
        "robot_heading_deg": theta,
        "target_class": alvo["class_name"],
        "target_id": alvo.get("object_id", alvo["class_name"]),
        "target_confidence": alvo["confidence"],
        "target_position_cm": [tx, ty],
        "delta_x_cm": dx,
        "delta_y_cm": dy,
        "distance_to_target_cm": distancia,
        "target_heading_deg": angulo_alvo,
        "heading_error_deg": erro_angular,
        "stop_distance_cm": paragem,
        "target_radius_cm": raio,
        "nominal_clearance_cm": distancia - CENTRO_FRENTE_CM - raio,
        "desired_clearance_cm": livre,
        "clearance_validated": False,
        "angle_tolerance_deg": ANGLE_TOLERANCE_DEG,
        "decision": decisao,
        "impulse": impulso,
        "motores_acionados": False,
        "autorizacao_fisica": False
    }

    return resultado


# =========================================================
# EXECUCAO PRINCIPAL
# =========================================================

def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--robot-json",
        type=Path,
        default=ROBOT_JSON
    )

    parser.add_argument(
        "--target-json",
        type=Path,
        default=TARGET_JSON
    )

    parser.add_argument(
        "--output",
        type=Path,
        default=OUTPUT_JSON
    )

    args = parser.parse_args()

    robot = carregar_json(args.robot_json)

    objeto = carregar_json(args.target_json)

    if (
        Path(robot["image"]).resolve()
        != Path(objeto["image"]).resolve()
    ):
        raise RuntimeError(
            "As imagens de origem nao correspondem."
        )

    resultado = decidir(robot, objeto)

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

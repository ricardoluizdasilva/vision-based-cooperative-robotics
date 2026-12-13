
from pathlib import Path
import argparse
import json
import math


def normalizar_angulo(angulo):
    return (angulo + 180) % 360 - 180


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--localizacao-json", required=True)
    parser.add_argument("--percurso-json", required=True)
    args = parser.parse_args()

    with Path(args.localizacao_json).open(encoding="utf-8") as f:
        localizacao = json.load(f)

    with Path(args.percurso_json).open(encoding="utf-8") as f:
        percurso = json.load(f)

    posicao = localizacao["robot_center_xy_cm"]
    orientacao = localizacao["robot_heading_deg"]

    if posicao is None or orientacao is None:
        raise ValueError("Localizacao incompleta do Thymio.")

    # Compatibilidade com diferentes nomes de campo.
    waypoints = percurso.get("waypoints_cm")
    if waypoints is None:
        waypoints = percurso.get("waypoints")

    if not waypoints:
        raise ValueError(
            "Percurso sem waypoints. Verifique o JSON do A*."
        )

    x, y = map(float, posicao)
    theta = float(orientacao)

    print("\n=== SEGUIR PERCURSO — SIMULACAO ===")
    print(f"Posicao inicial: ({x:.2f}, {y:.2f}) cm")
    print(f"Orientacao inicial: {theta:.2f} graus")

    for i, waypoint in enumerate(waypoints, 1):
        destino_x, destino_y = map(float, waypoint)

        dx = destino_x - x
        dy = destino_y - y

        distancia = math.hypot(dx, dy)

        if distancia < 0.5:
            print(f"\nWaypoint {i}: ja atingido")
            continue

        angulo_destino = math.degrees(
            math.atan2(dy, dx)
        )

        rotacao = normalizar_angulo(
            angulo_destino - theta
        )

        print(f"\nWaypoint {i}: ({destino_x:.2f}, {destino_y:.2f})")
        print(f"  Rodar: {rotacao:+.2f} graus")
        print(f"  Avancar: {distancia:.2f} cm")

        # Simulacao ideal: assume que o movimento
        # termina exatamente no waypoint.
        x, y = destino_x, destino_y
        theta = angulo_destino

    print("\n=== FIM DA SIMULACAO ===")
    print(f"Posicao final: ({x:.2f}, {y:.2f}) cm")
    print(f"Orientacao final: {theta:.2f} graus")
    print("Nenhum comando foi enviado aos motores.")


if __name__ == "__main__":
    main()

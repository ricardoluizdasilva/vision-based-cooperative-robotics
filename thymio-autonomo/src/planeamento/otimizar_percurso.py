
from pathlib import Path
import argparse
import json
import math


def normalizar_angulo(angulo):
    return (angulo + 180) % 360 - 180


def simplificar_percurso(pontos, tolerancia=1e-6):
    """Remove pontos intermédios colineares."""
    if len(pontos) <= 2:
        return pontos[:]

    resultado = [pontos[0]]

    for i in range(1, len(pontos) - 1):
        a = resultado[-1]
        b = pontos[i]
        c = pontos[i + 1]

        ab = (b[0] - a[0], b[1] - a[1])
        bc = (c[0] - b[0], c[1] - b[1])

        produto = ab[0] * bc[1] - ab[1] * bc[0]
        escalar = ab[0] * bc[0] + ab[1] * bc[1]

        if abs(produto) <= tolerancia and escalar > 0:
            continue

        resultado.append(b)

    resultado.append(pontos[-1])
    return resultado


def calcular_comandos(posicao, orientacao, waypoints):
    x, y = posicao
    theta = orientacao
    comandos = []

    for destino in waypoints:
        dx = destino[0] - x
        dy = destino[1] - y
        distancia = math.hypot(dx, dy)

        if distancia < 0.5:
            continue

        angulo = math.degrees(math.atan2(dy, dx))
        rotacao = normalizar_angulo(angulo - theta)

        comandos.append({
            "destino_cm": list(destino),
            "rotacao_deg": round(rotacao, 2),
            "distancia_cm": round(distancia, 2)
        })

        x, y = destino
        theta = angulo

    return comandos


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--localizacao-json", required=True)
    parser.add_argument("--percurso-json", required=True)
    args = parser.parse_args()

    with open(args.localizacao_json, encoding="utf-8") as f:
        localizacao = json.load(f)

    with open(args.percurso_json, encoding="utf-8") as f:
        percurso = json.load(f)

    posicao = localizacao["robot_center_xy_cm"]
    orientacao = localizacao["robot_heading_deg"]

    if posicao is None or orientacao is None:
        raise ValueError("Localização do Thymio incompleta.")

    pontos = percurso.get("waypoints_cm")
    if pontos is None:
        pontos = percurso.get("waypoints")

    if not pontos:
        raise ValueError("Percurso A* sem waypoints.")

    pontos = [tuple(map(float, p)) for p in pontos]

    # Não obrigar o robô a visitar o centro da célula inicial.
    pontos = pontos[1:]

    simplificado = simplificar_percurso(pontos)

    comandos = calcular_comandos(
        tuple(map(float, posicao)),
        float(orientacao),
        simplificado
    )

    print("\n=== PERCURSO OTIMIZADO — SIMULAÇÃO ===")
    print("Waypoints originais:", len(pontos) + 1)
    print("Waypoints otimizados:", len(simplificado))

    for i, comando in enumerate(comandos, 1):
        print(
            f"{i}. Destino {comando['destino_cm']} | "
            f"Rodar {comando['rotacao_deg']:+.2f}° | "
            f"Avançar {comando['distancia_cm']:.2f} cm"
        )

    output = (
        Path(args.percurso_json).parent
        / "percurso_otimizado.json"
    )

    with output.open("w", encoding="utf-8") as f:
        json.dump({
            "status": "simulation_only",
            "waypoints_cm": [list(p) for p in simplificado],
            "commands": comandos
        }, f, indent=4, ensure_ascii=False)

    print("\nRelatório:", output)
    print("Nenhum comando enviado aos motores.")


if __name__ == "__main__":
    main()

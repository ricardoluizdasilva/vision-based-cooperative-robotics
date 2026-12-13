#!/usr/bin/env python3
"""Modelo experimental do Thymio. Simulação pura, sem acesso aos motores."""
import argparse
import json
import math
from dataclasses import dataclass, asdict

# CONFIGURAÇÃO EXPERIMENTAL
VELOCIDADE_REFERENCIA_MOTOR = 100
VELOCIDADE_LINEAR_CM_S = 3.2
VELOCIDADE_ANGULAR_ESQUERDA_DEG_S = 45.0
VELOCIDADE_ANGULAR_DIREITA_DEG_S = -45.0
TEMPO_IMPULSO_S = 0.50
VELOCIDADE_PARAGEM = 0
NUMERO_ENSAIOS_LINEARES = 3
NUMERO_ENSAIOS_ANGULARES_POR_SENTIDO = 1
TOLERANCIA_NUMERICA = 1e-9

@dataclass(frozen=True)
class Impulso:
    motor_esquerdo: int
    motor_direito: int
    duracao_s: float
    validado_duracao: bool


def planear(tipo, valor):
    if not math.isfinite(valor):
        raise ValueError('Valor deve ser finito.')
    if tipo == 'linear':
        if valor < 0:
            raise ValueError('Recuo ainda não caracterizado.')
        taxa = VELOCIDADE_LINEAR_CM_S
        motores = (VELOCIDADE_REFERENCIA_MOTOR,) * 2
    elif tipo == 'angular':
        taxa = abs(VELOCIDADE_ANGULAR_ESQUERDA_DEG_S if valor >= 0 else VELOCIDADE_ANGULAR_DIREITA_DEG_S)
        v = VELOCIDADE_REFERENCIA_MOTOR
        motores = (-v, v) if valor >= 0 else (v, -v)
    else:
        raise ValueError('Tipo desconhecido.')
    tempo = abs(valor) / taxa
    if tempo > 60:
        raise ValueError('Pedido excede o horizonte de simulação de 60 s.')
    n = math.floor(tempo / TEMPO_IMPULSO_S + TOLERANCIA_NUMERICA)
    residual = max(0.0, tempo - n * TEMPO_IMPULSO_S)
    impulsos = [Impulso(*motores, TEMPO_IMPULSO_S, True) for _ in range(n)]
    if residual > TOLERANCIA_NUMERICA:
        impulsos.append(Impulso(*motores, residual, False))
    return {'status': 'simulation_only', 'tipo': tipo, 'valor': valor,
            'tempo_teorico_s': tempo, 'impulsos_completos': n,
            'tempo_residual_s': residual, 'impulsos': [asdict(i) for i in impulsos],
            'paragem_entre_impulsos': [VELOCIDADE_PARAGEM, VELOCIDADE_PARAGEM],
            'avisos': ['Duração residual não validada fisicamente.', 'Repetição de impulsos e modelo linear ainda não validados.', 'Sem verificação de colisões; não executar nos motores.']}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    grupo = parser.add_mutually_exclusive_group(required=True)
    grupo.add_argument('--distancia-cm', type=float)
    grupo.add_argument('--angulo-deg', type=float)
    args = parser.parse_args()
    try:
        resultado = planear('linear', args.distancia_cm) if args.distancia_cm is not None else planear('angular', args.angulo_deg)
    except ValueError as exc:
        parser.error(str(exc))
    print(json.dumps(resultado, indent=2, ensure_ascii=False))

if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""T05: um impulso de rotação no chão, com medição angular manual."""
import argparse
import json
import math
from datetime import datetime, timezone
from pathlib import Path
from controlar_thymio import ControladorThymio, PORTA_SERIAL, TIMEOUT_LIGACAO_S

# CONFIGURAÇÃO EXPERIMENTAL
VELOCIDADE_ROTACAO = 100
TEMPO_ROTACAO_S = 0.50
PASTA_EVIDENCIAS = Path(__file__).resolve().parents[2] / 'evidencias' / 'navegacao'
MOVIMENTOS = {
    'esquerda': (-VELOCIDADE_ROTACAO, VELOCIDADE_ROTACAO),
    'direita': (VELOCIDADE_ROTACAO, -VELOCIDADE_ROTACAO),
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--porta', default=PORTA_SERIAL)
    parser.add_argument('--timeout', type=float, default=TIMEOUT_LIGACAO_S)
    parser.add_argument('--sentido', choices=MOVIMENTOS, required=True)
    parser.add_argument('--confirmar-teste-no-chao', action='store_true')
    args = parser.parse_args()
    if not args.confirmar_teste_no_chao:
        parser.error('Teste exclusivamente no chão, em zona desimpedida.')
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('Timeout deve ser positivo e finito.')
    esquerda, direita = MOVIMENTOS[args.sentido]
    print('=== T05 — ROTAÇÃO ANGULAR ===')
    print(f'Sentido solicitado: {args.sentido}; L={esquerda}, R={direita}; {TEMPO_ROTACAO_S:.2f} s')
    print('Marque a direção longitudinal inicial do robô.')
    if input('Robô no chão, zona livre e desligamento acessível? Escreva SIM: ').strip() != 'SIM':
        return
    with ControladorThymio(args.porta, args.timeout) as robot:
        robot.impulso(esquerda, direita, TEMPO_ROTACAO_S)
    if input('Ambas as rodas pararam completamente? Escreva SIM: ').strip() != 'SIM':
        print('Desligue fisicamente o robô. Ensaio não validado.')
        return
    while True:
        try:
            angulo = float(input('Ângulo observado em graus (+ esquerda, - direita): ').replace(',', '.'))
            if math.isfinite(angulo) and -180 <= angulo <= 180:
                break
        except ValueError:
            pass
        print('Introduza um ângulo finito entre -180 e +180 graus.')
    observacoes = input('Observações (translação, superfície, sentido): ')
    agora = datetime.now(timezone.utc)
    coerente = angulo > 0 if args.sentido == 'esquerda' else angulo < 0
    relatorio = {'timestamp_utc': agora.isoformat(), 'status': 'manual_measurement',
                 'requested_direction': args.sentido, 'motor_left_target': esquerda,
                 'motor_right_target': direita, 'command_duration_s': TEMPO_ROTACAO_S,
                 'rotation_deg': angulo, 'rotation_per_command_second_deg_s': angulo / TEMPO_ROTACAO_S,
                 'direction_matches_command': coerente, 'stop_visually_confirmed': True,
                 'observations': observacoes}
    PASTA_EVIDENCIAS.mkdir(parents=True, exist_ok=True)
    caminho = PASTA_EVIDENCIAS / agora.strftime('rotacao_%Y%m%dT%H%M%S_%fZ.json')
    with caminho.open('x', encoding='utf-8') as f:
        json.dump(relatorio, f, indent=2, ensure_ascii=False)
    print(f'Rotação: {angulo:+.2f} graus')
    print(f'Razão ângulo/tempo solicitado: {angulo / TEMPO_ROTACAO_S:+.2f} graus/s')
    if not coerente:
        print('AVISO: sentido não confirmado; investigar antes de repetir.')
    print('Relatório:', caminho)


if __name__ == '__main__':
    main()

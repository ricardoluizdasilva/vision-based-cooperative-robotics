#!/usr/bin/env python3
"""Um impulso linear no chão, com medição manual após paragem."""
import argparse
import json
import math
from datetime import datetime, timezone
from pathlib import Path
from controlar_thymio import ControladorThymio, PORTA_SERIAL, TIMEOUT_LIGACAO_S

# CONFIGURAÇÃO EXPERIMENTAL
VELOCIDADE_AVANCO = 100
TEMPO_AVANCO_S = 0.50
PASTA_EVIDENCIAS = Path(__file__).resolve().parents[2] / 'evidencias' / 'navegacao'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--porta', default=PORTA_SERIAL)
    parser.add_argument('--timeout', type=float, default=TIMEOUT_LIGACAO_S)
    parser.add_argument('--confirmar-teste-no-chao', action='store_true')
    args = parser.parse_args()
    if not args.confirmar_teste_no_chao:
        parser.error('Teste exclusivamente no chão, em zona desimpedida.')
    print('Marque a posição inicial de um ponto fixo do robô.')
    if input('Robô no chão, zona livre e desligamento acessível? Escreva SIM: ').strip() != 'SIM':
        return
    with ControladorThymio(args.porta, args.timeout) as robot:
        robot.impulso(VELOCIDADE_AVANCO, VELOCIDADE_AVANCO, TEMPO_AVANCO_S)
    if input('Ambas as rodas pararam completamente? Escreva SIM: ').strip() != 'SIM':
        print('Desligue fisicamente o robô. Ensaio não validado.')
        return
    while True:
        try:
            distancia = float(input('Deslocamento entre marcas (cm): ').replace(',', '.'))
            if math.isfinite(distancia) and distancia >= 0:
                break
        except ValueError:
            pass
        print('Introduza uma distância não negativa e finita.')
    observacoes = input('Observações (desvio lateral, sentido, superfície): ')
    agora = datetime.now(timezone.utc)
    relatorio = {'timestamp_utc': agora.isoformat(), 'status': 'manual_measurement',
                 'motor_left_target': VELOCIDADE_AVANCO, 'motor_right_target': VELOCIDADE_AVANCO,
                 'command_duration_s': TEMPO_AVANCO_S, 'displacement_cm': distancia,
                 'displacement_per_command_second_cm_s': distancia / TEMPO_AVANCO_S,
                 'stop_visually_confirmed': True, 'observations': observacoes}
    PASTA_EVIDENCIAS.mkdir(parents=True, exist_ok=True)
    caminho = PASTA_EVIDENCIAS / agora.strftime('deslocamento_%Y%m%dT%H%M%S_%fZ.json')
    with caminho.open('x', encoding='utf-8') as f:
        json.dump(relatorio, f, indent=2, ensure_ascii=False)
    print(f'Deslocamento: {distancia:.2f} cm')
    print(f'Razão deslocamento/tempo solicitado: {distancia / TEMPO_AVANCO_S:.2f} cm/s')
    print('Relatório:', caminho)


if __name__ == '__main__':
    main()

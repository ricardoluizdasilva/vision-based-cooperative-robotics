"""Teste de avanço parametrizado, exclusivamente com rodas suspensas."""
import argparse
from controlar_thymio import ControladorThymio, PORTA_SERIAL, TIMEOUT_LIGACAO_S

VELOCIDADE_AVANCO = 100
TEMPO_AVANCO_S = 0.50


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--porta', default=PORTA_SERIAL)
    parser.add_argument('--timeout', type=float, default=TIMEOUT_LIGACAO_S)
    parser.add_argument('--confirmar-rodas-suspensas', action='store_true')
    args = parser.parse_args()
    if not args.confirmar_rodas_suspensas:
        parser.error('É obrigatório confirmar rodas suspensas')
    with ControladorThymio(args.porta, args.timeout) as robot:
        robot.impulso(VELOCIDADE_AVANCO, VELOCIDADE_AVANCO, TEMPO_AVANCO_S)
    print('Confirme visualmente a rotação e paragem das rodas.')


if __name__ == '__main__':
    main()

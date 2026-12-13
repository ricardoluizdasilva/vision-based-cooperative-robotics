
"""
Execucao supervisionada de um unico impulso.

Nao executa ciclos autonomos.
Requer confirmacao explicita do operador.
"""

import argparse
import time

from controlar_thymio import ControladorThymio


# =========================================================
# CONFIGURACAO
# =========================================================

PORTA_SERIAL = "/dev/ttyACM0"

TIMEOUT_LIGACAO_S = 10

VELOCIDADE_MOTOR = 100

DURACAO_IMPULSO_S = 0.5

TEMPO_PREPARACAO_S = 3

COMANDOS = {
    "TURN_RIGHT": (
        VELOCIDADE_MOTOR,
        -VELOCIDADE_MOTOR
    ),
    "TURN_LEFT": (
        -VELOCIDADE_MOTOR,
        VELOCIDADE_MOTOR
    ),
    "MOVE_FORWARD": (
        VELOCIDADE_MOTOR,
        VELOCIDADE_MOTOR
    )
}


# =========================================================
# EXECUCAO
# =========================================================

def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--comando",
        choices=COMANDOS.keys(),
        required=True
    )

    parser.add_argument(
        "--confirmar-rodas-suspensas",
        action="store_true"
    )

    parser.add_argument(
        "--confirmar-teste-no-chao",
        action="store_true"
    )

    args = parser.parse_args()

    if (
        args.confirmar_rodas_suspensas
        == args.confirmar_teste_no_chao
    ):
        parser.error(
            "Confirme exatamente uma modalidade de teste."
        )

    esquerda, direita = COMANDOS[
        args.comando
    ]

    print("Comando:", args.comando)
    print("Motor esquerdo:", esquerda)
    print("Motor direito:", direita)
    print("Duracao:", DURACAO_IMPULSO_S)

    resposta = input(
        "Escreva EXECUTAR para confirmar: "
    )

    if resposta != "EXECUTAR":
        print("Teste cancelado.")
        return

    controlador = ControladorThymio(
        porta=PORTA_SERIAL,
        timeout=TIMEOUT_LIGACAO_S
    )

    try:

        controlador.ligar()
        controlador.parar()

        for segundo in range(
            TEMPO_PREPARACAO_S, 0, -1
        ):
            print("Inicio em:", segundo)
            time.sleep(1)

        controlador.impulso(
            esquerda,
            direita,
            DURACAO_IMPULSO_S
        )

        print("Impulso concluido.")

    finally:

        controlador.fechar()

    print("Teste terminado.")


if __name__ == "__main__":
    main()

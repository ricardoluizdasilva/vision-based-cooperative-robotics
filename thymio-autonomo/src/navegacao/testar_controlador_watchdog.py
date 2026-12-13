
"""
Teste de integracao do controlador com watchdog.

Executar exclusivamente com rodas suspensas.
"""

import json
from pathlib import Path

from controlar_thymio_watchdog import (
    ControladorThymioWatchdog
)


ROOT = Path(__file__).resolve().parents[2]

OUTPUT = (
    ROOT / "evidencias/watchdog"
    / "teste_controlador_watchdog.json"
)

COMANDOS = [
    ("MOVE_FORWARD", 200, 200),
    ("TURN_LEFT", -100, 100),
    ("TURN_RIGHT", 100, -100)
]

DURACAO_S = 0.5


def main():

    if input(
        "Confirme rodas suspensas. "
        "Escreva TESTAR: "
    ) != "TESTAR":
        return

    resultados = []

    aprovado = False
    erro = None

    try:

        with ControladorThymioWatchdog() as c:

            for nome, esquerda, direita in COMANDOS:

                print("\nComando:", nome)

                if input(
                    "Escreva EXECUTAR: "
                ) != "EXECUTAR":

                    raise RuntimeError(
                        "Teste cancelado."
                    )

                resultado = c.impulso(
                    esquerda,
                    direita,
                    DURACAO_S
                )

                print(
                    json.dumps(
                        resultado,
                        indent=4
                    )
                )

                if input(
                    "Movimento e paragem corretos? "
                    "Escreva SIM: "
                ) != "SIM":

                    raise RuntimeError(
                        "Confirmacao fisica falhou."
                    )

                resultado["command_name"] = nome

                resultado[
                    "physical_confirmation"
                ] = True

                resultados.append(resultado)

        aprovado = True

    except (Exception, KeyboardInterrupt) as exc:

        erro = repr(exc)

        print("ERRO:", erro)

        print(
            "Confirme a paragem fisica."
        )

    finally:

        OUTPUT.parent.mkdir(
            parents=True,
            exist_ok=True
        )

        resumo = {
            "status": (
                "passed" if aprovado
                else "failed"
            ),
            "results": resultados,
            "error": erro,
            "independent_safety_validated": False
        }

        OUTPUT.write_text(
            json.dumps(
                resumo,
                indent=4
            ),
            encoding="utf-8"
        )

        print("\nRESULTADO FINAL")

        print(
            "APROVADO" if aprovado
            else "NAO APROVADO"
        )

        print("Evidencias:", OUTPUT)


if __name__ == "__main__":
    main()

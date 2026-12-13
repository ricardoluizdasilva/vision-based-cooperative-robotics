"""
Orquestrador de navegacao visual do Thymio.

Versao 1:
- Percecao automatica.
- Decisao de navegacao.
- Verificacao geometrica.
- Execucao em simulacao.
- Registo das iteracoes.

Nao aciona os motores.
"""

import argparse
import json
import time

from navegacao_autonoma_yolo import (
    criar_sessao,
    capturar_imagem,
    localizar_thymio,
    detetar_objeto,
    localizar_objeto,
    verificar_movimento,
    decidir,
    guardar_json
)


# =========================================================
# CONFIGURACAO
# =========================================================

MAX_ITERACOES = 20

MAX_FALHAS_PERCECAO = 2

MAX_TEMPO_PERCECAO_S = 30.0

INTERVALO_ITERACOES_S = 1.0

COMANDOS_VALIDOS = {
    "TURN_RIGHT",
    "TURN_LEFT",
    "MOVE_FORWARD",
    "MOVE_FORWARD_SLOW"
}


# =========================================================
# PERCECAO E DECISAO
# =========================================================

def observar(pasta, target="chavena_01", radius=5.):

    inicio = time.monotonic()

    imagem = capturar_imagem(pasta)

    robot = localizar_thymio(
        imagem, pasta
    )

    yolo = detetar_objeto(
        imagem, pasta, target
    )

    objeto = localizar_objeto(
        imagem, yolo, pasta, target, radius
    )

    decisao = decidir(
        robot, objeto
    )

    verificacao = verificar_movimento(
        decisao, objeto["obstaculos"]
    )

    tempo = time.monotonic() - inicio

    if tempo > MAX_TEMPO_PERCECAO_S:
        raise RuntimeError(
            "Tempo de percecao excedido."
        )

    comando = decisao["decision"]

    if comando == "STOP":

        comando_final = "STOP"

    elif (
        comando in COMANDOS_VALIDOS
        and verificacao["seguranca"][
            "geometria_aceite"
        ]
    ):

        comando_final = comando

    else:

        comando_final = "STOP_SECURITY"

    return {
        "status": "simulation_only",
        "image": str(imagem),
        "decisao": decisao,
        "verificacao": verificacao,
        "tempo_percecao_s": tempo,
        "comando_final": comando_final,
        "motores_acionados": False,
        "autorizacao_fisica": False
    }


# =========================================================
# CICLO PRINCIPAL
# =========================================================

def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--iteracoes",
        type=int,
        default=3
    )

    args = parser.parse_args()

    if not 1 <= args.iteracoes <= MAX_ITERACOES:
        parser.error("Numero de iteracoes invalido.")

    sessao = criar_sessao()

    historico = []

    falhas = 0

    motivo = "MAX_ITERATIONS"

    print("\nSessao:", sessao)

    try:

        for i in range(1, args.iteracoes + 1):

            pasta = sessao / f"iteracao_{i:03d}"

            pasta.mkdir()

            print("\n" + "=" * 60)
            print(f"ITERACAO {i}")
            print("=" * 60)

            try:

                resultado = observar(pasta)

                falhas = 0

            except Exception as erro:

                falhas += 1

                resultado = {
                    "status": "error",
                    "error": str(erro),
                    "comando_final": "STOP",
                    "motores_acionados": False,
                    "autorizacao_fisica": False
                }

            resultado["iteracao"] = i

            guardar_json(
                pasta / "resultado.json",
                resultado
            )

            historico.append(resultado)

            guardar_json(
                sessao / "historico.json",
                historico
            )

            print(json.dumps(
                resultado,
                indent=4,
                ensure_ascii=False
            ))

            if resultado["status"] == "error":

                if falhas >= MAX_FALHAS_PERCECAO:
                    motivo = "PERCEPTION_FAILURE"
                    break

                time.sleep(
                    INTERVALO_ITERACOES_S
                )

                continue

            comando = resultado["comando_final"]

            if comando == "STOP_SECURITY":

                motivo = "SECURITY_STOP"
                break

            if comando == "STOP":

                motivo = "TARGET_DISTANCE_REACHED"
                break

            print(
                "\nComando simulado:",
                comando
            )

            print("Motores desativados.")

            time.sleep(
                INTERVALO_ITERACOES_S
            )

    except KeyboardInterrupt:

        motivo = "USER_INTERRUPTION"

    except Exception:

        motivo = "UNEXPECTED_ERROR"
        raise

    finally:

        resumo = {
            "status": "simulation_only",
            "iteracoes": len(historico),
            "motivo_terminacao": motivo,
            "motores_acionados": False,
            "autorizacao_fisica": False
        }

        guardar_json(
            sessao / "resumo.json",
            resumo
        )

        print("\nRESUMO FINAL")

        print(json.dumps(
            resumo,
            indent=4
        ))

        print("\nEvidencias:", sessao)


if __name__ == "__main__":
    main()

"""
Navegacao visual em malha fechada.

Versao experimental supervisionada com watchdog Aseba:
- Percecao automatica.
- Decisao automatica.
- Validacao geometrica.
- Validacao Wireless.
- Confirmacao individual ou autorizacao inicial em modo autonomo.
- Realimentacao visual.
"""

import argparse
import json
import math
import time

from ciclo_navegacao_visual import observar

from navegacao_autonoma_yolo import (
    carregar_catalogo,
    criar_sessao,
    guardar_json
)

from controlar_thymio_watchdog import (
    ControladorThymioWatchdog
)

from validar_comunicacao import (
    validar_comunicacao
)


# =========================================================
# CONFIGURACAO
# =========================================================

MAX_TENTATIVAS_PERCECAO = 3

INTERVALO_RECAPTURA_S = 0.5

MAX_ITERACOES = 20

MAX_TEMPO_TOTAL_S = 600

MAX_IDADE_IMAGEM_S = 25.0

MAX_DESLOCAMENTO_ALVO_CM = 3.0

MIN_PROGRESSO_ANGULAR_DEG = 3.0

MIN_PROGRESSO_LINEAR_CM = 0.3

MAX_FALHAS_PROGRESSO = 2

MAX_DURACAO_IMPULSO_S = 0.5

COMANDOS = {
    "TURN_RIGHT": (100, -100),
    "TURN_LEFT": (-100, 100),
    "MOVE_FORWARD": (200, 200),
    "MOVE_FORWARD_SLOW": (100, 100)
}


# =========================================================
# FUNCOES AUXILIARES
# =========================================================

def distancia(a, b):

    return math.hypot(
        a[0] - b[0],
        a[1] - b[1]
    )


def avaliar_progresso(anterior, atual):

    comando = anterior["comando_final"]

    a = anterior["decisao"]
    b = atual["decisao"]

    if comando in ("TURN_RIGHT", "TURN_LEFT"):

        progresso = (
            abs(a["heading_error_deg"])
            - abs(b["heading_error_deg"])
        )

        return (
            progresso >= MIN_PROGRESSO_ANGULAR_DEG,
            progresso
        )

    if comando in ("MOVE_FORWARD", "MOVE_FORWARD_SLOW"):

        progresso = (
            a["distance_to_target_cm"]
            - b["distance_to_target_cm"]
        )

        return (
            progresso >= MIN_PROGRESSO_LINEAR_CM,
            progresso
        )

    return True, 0.0


# =========================================================
# CICLO PRINCIPAL
# =========================================================

def observar_com_recuperacao(pasta, controlador, target, radius):

    for tentativa in range(
        1, MAX_TENTATIVAS_PERCECAO + 1
    ):

        validar_comunicacao(controlador)
        controlador.verificar_imobilidade()

        destino = pasta / f"tentativa_{tentativa:02d}"
        destino.mkdir()

        try:

            inicio_tentativa = time.monotonic()
            resultado = observar(destino, target, radius)
            resultado["inicio_observacao_monotonic_s"] = inicio_tentativa

            resultado["tentativa_percecao"] = tentativa

            return resultado

        except Exception as erro:

            guardar_json(
                destino / "erro.json",
                {
                    "tentativa": tentativa,
                    "erro": str(erro),
                    "motores_acionados": False
                }
            )

            print(
                f"Falha de percecao "
                f"{tentativa}/{MAX_TENTATIVAS_PERCECAO}: "
                f"{erro}"
            )

            controlador.verificar_imobilidade()
            validar_comunicacao(controlador)

            if tentativa == MAX_TENTATIVAS_PERCECAO:
                raise

            time.sleep(INTERVALO_RECAPTURA_S)


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--iteracoes",
        type=int,
        default=3
    )

    grupo = parser.add_mutually_exclusive_group(
        required=True
    )

    grupo.add_argument(
        "--confirmar-teste-no-chao",
        action="store_true"
    )

    grupo.add_argument(
        "--confirmar-rodas-suspensas",
        action="store_true"
    )

    parser.add_argument(
        "--autonomo", action="store_true",
        help="Modo autonomo experimental com supervisao presencial."
    )

    parser.add_argument("--target", choices=list(carregar_catalogo()), default="chavena_01")
    parser.add_argument("--radius-cm", type=float, default=None)
    args = parser.parse_args()
    if args.radius_cm is None: args.radius_cm = carregar_catalogo()[args.target]
    if not math.isfinite(args.radius_cm) or args.radius_cm <= 0 or args.radius_cm > 7: parser.error("Raio invalido ou demasiado grande para esta configuracao")


    if args.confirmar_rodas_suspensas:

        if args.iteracoes != 1:
            parser.error(
                "O teste suspenso permite "
                "apenas uma iteracao."
            )

        print("MODO: TESTE COM RODAS SUSPENSAS")

    else:

        print("MODO: TESTE SUPERVISIONADO NO CHAO")


    if not 1 <= args.iteracoes <= MAX_ITERACOES:
        parser.error("Numero de iteracoes invalido.")

    if args.autonomo:
        print("MODO AUTONOMO EXPERIMENTAL — supervisao presencial obrigatoria")
        if input("Confirme arena livre, acesso ao botao central e supervisao. Escreva AUTORIZAR: ") != "AUTORIZAR":
            print("Sessao cancelada.")
            return

    sessao = criar_sessao()

    historico = []

    anterior = None

    alvo_inicial = None

    falhas_progresso = 0

    motivo = "MAX_ITERATIONS"

    inicio_total = time.monotonic()

    print("Sessao:", sessao)

    try:

        with ControladorThymioWatchdog() as controlador:

            controlador.verificar_imobilidade()

            for i in range(1, args.iteracoes + 1):

                if (
                    time.monotonic() - inicio_total
                    > MAX_TEMPO_TOTAL_S
                ):
                    motivo = "TIME_LIMIT"
                    break

                pasta = sessao / f"iteracao_{i:03d}"

                pasta.mkdir()

                print("\n" + "=" * 60)
                print(f"ITERACAO {i}")
                print("=" * 60)

                # Os motores permanecem parados
                # durante toda a percecao.

                controlador.verificar_imobilidade()

                resultado = observar_com_recuperacao(pasta, controlador, args.target, args.radius_cm)
                inicio_observacao = resultado["inicio_observacao_monotonic_s"]

                resultado["autonomo"] = args.autonomo
                resultado["iteracao"] = i
                resultado["impulso_solicitado"] = False
                resultado["impulso_concluido"] = False

                historico.append(resultado)

                guardar_json(
                    pasta / "resultado.json",
                    resultado
                )

                guardar_json(
                    sessao / "historico.json",
                    historico
                )

                decisao = resultado["decisao"]

                comando = resultado["comando_final"]

                if decisao.get("target_id") != args.target:
                    motivo = "TARGET_ID_MISMATCH"
                    break

                alvo = decisao["target_position_cm"]

                if alvo_inicial is None:
                    alvo_inicial = alvo

                elif distancia(
                    alvo_inicial, alvo
                ) > MAX_DESLOCAMENTO_ALVO_CM:

                    motivo = "TARGET_POSITION_CHANGED"
                    break

                if anterior is not None:

                    ok, progresso = avaliar_progresso(
                        anterior,
                        resultado
                    )

                    print("Progresso:", progresso)

                    if ok:
                        falhas_progresso = 0
                    else:
                        falhas_progresso += 1

                    if (
                        falhas_progresso
                        >= MAX_FALHAS_PROGRESSO
                    ):
                        motivo = "NO_PROGRESS"
                        break

                print(
                    "Distancia:",
                    decisao["distance_to_target_cm"]
                )

                print(
                    "Erro angular:",
                    decisao["heading_error_deg"]
                )

                print("Comando:", comando)

                if time.monotonic() - inicio_total >= MAX_TEMPO_TOTAL_S:
                    motivo = "TIME_LIMIT"
                    break
                if time.monotonic() - inicio_observacao >= MAX_IDADE_IMAGEM_S:
                    motivo = "STALE_PERCEPTION"
                    break

                if comando == "STOP":

                    motivo = "TARGET_DISTANCE_REACHED"
                    break

                if comando not in COMANDOS:

                    motivo = "SECURITY_STOP"
                    break

                if not resultado["verificacao"][
                    "seguranca"
                ]["geometria_aceite"]:

                    motivo = "SECURITY_STOP"
                    break

                impulso = decisao["impulse"]

                esquerda, direita = COMANDOS[comando]

                duracao = impulso["duracao_s"]

                if (
                    impulso["motor_esquerdo"] != esquerda
                    or impulso["motor_direito"] != direita
                    or not math.isfinite(duracao)
                    or duracao != MAX_DURACAO_IMPULSO_S
                ):
                    motivo = "INVALID_IMPULSE"
                    break

                print(
                    f"Impulso previsto: "
                    f"L={esquerda}, R={direita}, "
                    f"T={duracao}s"
                )

                if not args.autonomo:
                    resposta = input(
                        "Confirme espaco livre e escreva "
                        "EXECUTAR para autorizar este impulso: "
                    )

                    if resposta != "EXECUTAR":

                        motivo = "USER_STOP"
                        break

                else:
                    print("Impulso automatico experimental.", flush=True)

                idade_imagem = (
                    time.monotonic() - inicio_observacao
                )

                if idade_imagem > MAX_IDADE_IMAGEM_S:

                    motivo = "STALE_PERCEPTION"
                    break

                resultado["comunicacao"] = (
                    validar_comunicacao(controlador)
                )

                if time.monotonic() - inicio_total >= MAX_TEMPO_TOTAL_S:
                    motivo = "TIME_LIMIT"
                    break

                if time.monotonic() - inicio_observacao > MAX_IDADE_IMAGEM_S:
                    motivo = "STALE_PERCEPTION"
                    break

                resultado["impulso_solicitado"] = True

                # Registar antes de enviar o comando.
                # Uma excecao nao significa que nenhum
                # movimento tenha ocorrido.

                guardar_json(
                    pasta / "resultado.json",
                    resultado
                )

                guardar_json(
                    sessao / "historico.json",
                    historico
                )

                # Revalidar apos a escrita das evidencias.
                if time.monotonic() - inicio_total >= MAX_TEMPO_TOTAL_S:
                    motivo = "TIME_LIMIT"
                elif time.monotonic() - inicio_observacao > MAX_IDADE_IMAGEM_S:
                    motivo = "STALE_PERCEPTION"
                else:
                    motivo = "MAX_ITERATIONS"

                if motivo in ("TIME_LIMIT", "STALE_PERCEPTION"):
                    resultado["impulso_solicitado"] = False
                    guardar_json(pasta / "resultado.json", resultado)
                    guardar_json(sessao / "historico.json", historico)
                    break

                deadline = min(
                    inicio_total + MAX_TEMPO_TOTAL_S,
                    inicio_observacao + MAX_IDADE_IMAGEM_S
                )

                resultado["watchdog"] = controlador.impulso(
                    esquerda,
                    direita,
                    duracao,
                    deadline=deadline
                )

                controlador.verificar_imobilidade()

                validar_comunicacao(controlador)

                resultado["impulso_concluido"] = True

                resultado["motores_acionados"] = True

                guardar_json(
                    pasta / "resultado.json",
                    resultado
                )

                guardar_json(
                    sessao / "historico.json",
                    historico
                )

                anterior = resultado

                print("Impulso terminado.")

    except KeyboardInterrupt:

        motivo = "USER_INTERRUPTION"

    except Exception as erro:

        motivo = "EXECUTION_ERROR"

        print("ERRO:", repr(erro))

        print(
            "Confirme a paragem fisica do Thymio."
        )

    finally:

        resumo = {
            "status": ("watchdog_autonomous_experimental_test" if args.autonomo
                       else "watchdog_supervised_experimental_test"),
            "autonomo": args.autonomo,
            "target": args.target,
            "radius_cm": args.radius_cm,
            "rodas_suspensas": args.confirmar_rodas_suspensas,
            "iteracoes": len(historico),
            "impulsos_solicitados": sum(
                r["impulso_solicitado"]
                for r in historico
            ),
            "impulsos_concluidos": sum(
                r["impulso_concluido"]
                for r in historico
            ),
            "motivo_terminacao": motivo,
            "independent_safety_validated": False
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

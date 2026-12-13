
"""
Validacao experimental do botao central do Thymio.

Versao V200:
- Avanco com velocidade 200.
- Impulso local de 500 ms.
- Interrupcao pelo botao central.
- Validacao do evento ABORT.
- Validacao do bloqueio de novos movimentos.

Executar exclusivamente com rodas suspensas.
"""

import json
import queue
import sys
import time

from datetime import datetime, timezone
from pathlib import Path


# =====================================================
# CONFIGURACAO
# =====================================================

ROOT = Path(__file__).resolve().parents[3]

sys.path.insert(
    0, str(ROOT / "src/navegacao")
)

from controlar_thymio_watchdog import (
    ControladorThymioWatchdog,
    EVENT_ACK,
    EVENT_DONE,
    EVENT_ABORT
)

from validar_comunicacao import (
    validar_comunicacao
)

OUTPUT_DIR = ROOT / "evidencias/watchdog"

COMMAND_FORWARD = 1

SEQUENCE_TEST = 1
SEQUENCE_LOCK_TEST = 2

TIMEOUT_EVENTO_S = 3.0
TEMPO_ESTABILIZACAO_S = 1.5
TEMPO_TESTE_BLOQUEIO_S = 2.0


# =====================================================
# OBSERVACAO DO ESTADO
# =====================================================

def observar_estado(controlador):

    validar_comunicacao(controlador)

    with controlador.conn.input_lock:

        node = controlador.conn.remote_nodes[
            controlador.node_id
        ]

        return {
            "left_target": node.get_var(
                "motor.left.target"
            ),
            "right_target": node.get_var(
                "motor.right.target"
            ),
            "left_speed": node.get_var(
                "motor.left.speed"
            ),
            "right_speed": node.get_var(
                "motor.right.speed"
            ),
            "timer_period": list(
                node.get_var_array("timer.period")
            ),
            "button_center": node.get_var(
                "button.center"
            )
        }


def verificar_paragem(controlador):

    estado = observar_estado(controlador)

    print("Estado observado:", estado)

    if (
        estado["left_target"] != 0
        or estado["right_target"] != 0
        or estado["left_speed"] != 0
        or estado["right_speed"] != 0
        or estado["timer_period"] != [0, 50]
    ):

        raise RuntimeError(
            "Imobilidade nao confirmada."
        )

    return estado


# =====================================================
# RECECAO DE EVENTOS
# =====================================================

def receber_evento(controlador):

    limite = time.monotonic() + TIMEOUT_EVENTO_S

    while time.monotonic() < limite:

        validar_comunicacao(controlador)

        try:

            evento = controlador.eventos.get(
                timeout=0.05
            )

        except queue.Empty:

            continue

        print("Evento:", evento, flush=True)

        return evento

    raise TimeoutError(
        "Evento Aseba nao recebido."
    )


# =====================================================
# TESTE PRINCIPAL
# =====================================================

def main():

    if input(
        "Confirme rodas suspensas e livres. "
        "Escreva TESTAR: "
    ) != "TESTAR":

        print("Teste cancelado.")
        return

    resultado = {
        "status": "inconclusive",
        "motor_speed": 200,
        "impulse_duration_s": 0.5,
        "ack_received": False,
        "abort_received": False,
        "abort_before_done": False,
        "physical_stop_confirmed": False,
        "lock_test_passed": False,
        "independent_safety_validated": False,
        "events": [],
        "error": None
    }

    try:

        with ControladorThymioWatchdog() as c:

            c.verificar_imobilidade()

            print("\nTESTE DO BOTAO CENTRAL")
            print("Mantenha as rodas suspensas.")
            print("Prepare-se para tocar no botao.")
            print("Pressione quando ouvir o sinal.")
            print("Nao mantenha o botao pressionado.")

            if input(
                "Escreva EXECUTAR: "
            ) != "EXECUTAR":

                raise RuntimeError(
                    "Teste cancelado."
                )

            print("\nPreparar...")

            time.sleep(2.0)

            c.verificar_imobilidade()

            # Enviar diretamente o comando ao executor.
            # Nao utilizar c.impulso(), pois esse metodo
            # envia STOP quando recebe ABORT.

            c.sequencia = SEQUENCE_TEST

            inicio = time.monotonic()

            c.conn.set_variables(
                c.node_id,
                c.base,
                [COMMAND_FORWARD, SEQUENCE_TEST]
            )

            ack = receber_evento(c)

            resultado["events"].append(ack)

            if (
                ack["event_id"] != EVENT_ACK
                or ack["args"] != [SEQUENCE_TEST]
            ):

                raise RuntimeError(
                    "ACK nao confirmado."
                )

            resultado["ack_received"] = True

            resultado["ack_latency_s"] = (
                ack["timestamp"] - inicio
            )

            print(
                "\aPRESSIONE AGORA!",
                flush=True
            )

            evento = receber_evento(c)

            resultado["events"].append(evento)

            if (
                evento["event_id"] == EVENT_DONE
                and evento["args"] == [SEQUENCE_TEST]
            ):

                raise RuntimeError(
                    "DONE recebido antes de ABORT. "
                    "Repita o teste."
                )

            if (
                evento["event_id"] != EVENT_ABORT
                or evento["args"] != [SEQUENCE_TEST]
            ):

                raise RuntimeError(
                    "ABORT esperado nao recebido."
                )

            resultado["abort_received"] = True
            resultado["abort_before_done"] = True

            resultado["ack_to_abort_s"] = (
                evento["timestamp"]
                - ack["timestamp"]
            )

            # Ate este ponto, nenhum STOP foi enviado
            # pelo Python desde o inicio do impulso.

            print("\nABORT recebido.")
            print("Solte o botao central.")

            time.sleep(TEMPO_ESTABILIZACAO_S)

            resultado["state_after_abort"] = (
                verificar_paragem(c)
            )

            if input(
                "Confirma que as rodas pararam "
                "apos pressionar o botao? "
                "Escreva SIM: "
            ) != "SIM":

                raise RuntimeError(
                    "Paragem fisica nao confirmada."
                )

            resultado["physical_stop_confirmed"] = True

            # =========================================
            # TESTAR BLOQUEIO
            # =========================================

            print("\nTESTE DE BLOQUEIO")

            if input(
                "Rodas suspensas e botao libertado? "
                "Escreva TESTAR: "
            ) != "TESTAR":

                raise RuntimeError(
                    "Teste de bloqueio cancelado."
                )

            time.sleep(TEMPO_ESTABILIZACAO_S)

            estado = verificar_paragem(c)

            if estado["button_center"] != 0:

                raise RuntimeError(
                    "Botao central ainda pressionado."
                )

            # Podem existir eventos ABORT repetidos
            # enquanto o botao esteve pressionado.

            while True:

                try:

                    pendente = c.eventos.get_nowait()

                except queue.Empty:

                    break

                resultado["events"].append(pendente)

                if (
                    pendente["event_id"] != EVENT_ABORT
                    or pendente["args"] != [SEQUENCE_TEST]
                ):

                    raise RuntimeError(
                        f"Evento inesperado: {pendente}"
                    )

            c.sequencia = SEQUENCE_LOCK_TEST

            # Este comando deve ser ignorado
            # pelo executor local bloqueado.

            c.conn.set_variables(
                c.node_id,
                c.base,
                [COMMAND_FORWARD, SEQUENCE_LOCK_TEST]
            )

            limite = (
                time.monotonic()
                + TEMPO_TESTE_BLOQUEIO_S
            )

            while time.monotonic() < limite:

                verificar_paragem(c)

                try:

                    pendente = c.eventos.get(
                        timeout=0.1
                    )

                except queue.Empty:

                    continue

                resultado["events"].append(pendente)

                raise RuntimeError(
                    f"Evento apos bloqueio: {pendente}"
                )

            if input(
                "Confirma ausencia de movimento? "
                "Escreva SIM: "
            ) != "SIM":

                raise RuntimeError(
                    "Bloqueio fisico nao confirmado."
                )

            resultado["lock_test_passed"] = True

        # O context manager efetua a paragem
        # redundante e encerra a comunicacao.

        resultado["status"] = "passed_experimental"

    except (Exception, KeyboardInterrupt) as erro:

        resultado["error"] = repr(erro)

        print("\nERRO:", erro)
        print("Confirme a paragem fisica do Thymio.")

    finally:

        OUTPUT_DIR.mkdir(
            parents=True,
            exist_ok=True
        )

        timestamp = datetime.now(
            timezone.utc
        ).strftime("%Y%m%dT%H%M%S_%fZ")

        output = OUTPUT_DIR / (
            f"teste_botao_central_v200_{timestamp}.json"
        )

        output.write_text(
            json.dumps(
                resultado,
                indent=4,
                ensure_ascii=False
            ),
            encoding="utf-8"
        )

        print("\nRESULTADO FINAL")

        print(json.dumps(
            resultado,
            indent=4,
            ensure_ascii=False
        ))

        print("\nEvidencias:", output)


if __name__ == "__main__":
    main()

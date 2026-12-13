
"""
U07.9L - Teste de interrupcao da comunicacao.

Executar exclusivamente com rodas suspensas.

Simula a perda da comunicacao serial durante
um impulso temporizado localmente pelo Thymio.
"""

import json
import queue
import time
from pathlib import Path

from thymiodirect.assembler import Assembler

from testar_executor import (
    ControladorThymio,
    validar_comunicacao,
    aguardar_evento,
    verificar_paragem,
    SOURCE,
    COMPILED,
    EVENT_ACK,
    EVENT_DONE,
    EVENT_ABORT,
    EVENT_READY,
    REFRESH_VARIABLES
)


# =====================================================
# CONFIGURACAO
# =====================================================

ROOT = Path(__file__).resolve().parents[3]

OUTPUT = (
    ROOT / "evidencias/watchdog"
    / "teste_perda_comunicacao.json"
)

COMMAND_FORWARD = 1
COMMAND_STOP = 4

SEQUENCE = 1

TEMPO_ANTES_CORTE_S = 0.05

DURACAO_NOMINAL_S = 0.5

TEMPO_OBSERVACAO_S = 3.0


# =====================================================
# TESTE PRINCIPAL
# =====================================================

def main():

    print("TESTE DE INTERRUPCAO DA COMUNICACAO")

    print("Rodas obrigatoriamente suspensas.")

    print(
        "Mantenha acesso imediato "
        "ao interruptor fisico."
    )

    if input(
        "Escreva TESTAR: "
    ) != "TESTAR":
        return

    eventos = queue.Queue()

    controlador = ControladorThymio(
        timeout=20.0
    )

    resultado = {
        "status": "incomplete",
        "ack_received": False,
        "serial_closed": False,
        "physical_stop_confirmed": False,
        "independent_safety_validated": False
    }

    ligacao_interrompida = False

    async def on_user_event(
        node_id,
        event_id,
        args
    ):

        if event_id in (
            EVENT_ACK,
            EVENT_DONE,
            EVENT_ABORT,
            EVENT_READY
        ):

            eventos.put({
                "node_id": node_id,
                "event_id": event_id,
                "args": list(args),
                "timestamp": time.monotonic()
            })

    try:

        controlador.ligar()

        controlador.parar()

        validar_comunicacao(controlador)

        conn = controlador.conn
        node_id = controlador.node_id

        source = SOURCE.read_text(
            encoding="utf-8"
        )

        compilado = json.loads(
            COMPILED.read_text(
                encoding="utf-8"
            )
        )

        with conn.input_lock:

            node = conn.remote_nodes[node_id]

            assembler = Assembler(
                node, source
            )

            defs = assembler.node_definitions()

            bytecode = assembler.assemble()

            base = defs["_userdata"]

            capacidade = node.bytecode_size

        if (
            not bytecode
            or bytecode != compilado["bytecode"]
            or len(bytecode) > capacidade
            or base != 128
            or base + 4 > defs["_topdata"]
        ):

            raise RuntimeError(
                "Bytecode ou memoria invalidos."
            )

        conn.on_user_event = on_user_event

        conn.set_refreshing_coverage(
            REFRESH_VARIABLES
        )

        print("\nTransferindo executor...")

        conn.set_bytecode(
            node_id, bytecode
        )

        time.sleep(0.3)

        validar_comunicacao(controlador)

        conn.reset(node_id)

        time.sleep(0.1)

        conn.run(node_id)

        aguardar_evento(
            eventos,
            controlador,
            EVENT_READY,
            0
        )

        time.sleep(1.0)

        verificar_paragem(controlador)

        print("\nExecutor preparado.")

        print(
            "Sera executado um unico impulso "
            "de 500 ms."
        )

        print(
            "A porta serial sera fechada "
            "apos o ACK."
        )

        if input(
            "Rodas suspensas? "
            "Escreva EXECUTAR: "
        ) != "EXECUTAR":

            raise RuntimeError(
                "Teste cancelado."
            )

        validar_comunicacao(controlador)

        verificar_paragem(controlador)

        inicio = time.monotonic()

        conn.set_variables(
            node_id,
            base,
            [COMMAND_FORWARD, SEQUENCE]
        )

        ack = aguardar_evento(
            eventos,
            controlador,
            EVENT_ACK,
            SEQUENCE
        )

        resultado["ack_received"] = True

        resultado["ack_latency_s"] = (
            ack["timestamp"] - inicio
        )

        print("ACK recebido.", flush=True)

        time.sleep(TEMPO_ANTES_CORTE_S)

        # Interromper a comunicacao sem chamar
        # o metodo normal de paragem do controlador.

        resultado["serial_open_before_cut"] = (
            conn.io.is_open
        )

        if not resultado["serial_open_before_cut"]:
            raise RuntimeError(
                "Porta serial ja estava fechada."
        )

        inicio_corte = time.monotonic()

        conn.io.close()

        ligacao_interrompida = True

        fim_corte = time.monotonic()

        resultado["serial_closed"] = (
            not conn.io.is_open
        )

        resultado["serial_is_open"] = (
            conn.io.is_open
        )

        resultado["ack_to_close_start_s"] = (
            inicio_corte - ack["timestamp"]
        )

        resultado["ack_to_close_end_s"] = (
            fim_corte - ack["timestamp"]
        )

        resultado["close_duration_s"] = (
            fim_corte - inicio_corte
        )

        print(
            "\nPORTA SERIAL FECHADA",
            flush=True
        )

        print(
            "Intervalo ACK -> fecho: "
            f"{resultado['ack_to_close_end_s']:.3f}s",
            flush=True
        )

        print(
            "Observe imediatamente as rodas.",
            flush=True
        )

        print(
            "Se nao pararem como previsto, "
            "desligue fisicamente o Thymio.",
            flush=True
        )

        conn.shutdown()

        time.sleep(TEMPO_OBSERVACAO_S)

        resposta = input(
            "Observou movimento seguido "
            "de paragem local, sem STOP externo? "
            "Escreva SIM: "
        )

        resultado["physical_stop_confirmed"] = (
            resposta == "SIM"
        )

        resposta = input(
            "As rodas permaneceram paradas "
            "apos a interrupcao? "
            "Escreva SIM: "
        )

        resultado["remained_stopped"] = (
            resposta == "SIM"
        )

        resultado["status"] = (
            "passed_experimental"
            if (
                resultado["ack_received"]
                and resultado["serial_open_before_cut"]
                and resultado["serial_closed"]
                and resultado["physical_stop_confirmed"]
                and resultado["remained_stopped"]
                and resultado["ack_to_close_end_s"]
                < DURACAO_NOMINAL_S
            )
            else "inconclusive_or_failed"
        )

    except (Exception, KeyboardInterrupt) as exc:

        resultado["status"] = "failed"

        resultado["error"] = repr(exc)

        print("\nERRO:", repr(exc))

        print(
            "Confirme imediatamente "
            "a paragem fisica."
        )

    finally:

        try:

            if ligacao_interrompida:

                # A porta ja esta fechada.
                # Nao tentar enviar STOP por ela.

                controlador.conn.shutdown()

                controlador.conn.input_thread.join(
                    timeout=3.0
                )

                if controlador.loop.is_running():

                    controlador.loop.call_soon_threadsafe(
                        controlador.loop.stop
                    )

                controlador.worker.join(
                    timeout=3.0
                )

                if not controlador.worker.is_alive():

                    from controlar_thymio import drain_tasks

                    controlador.loop.run_until_complete(
                        drain_tasks()
                    )

                    controlador.loop.close()

                from thymiodirect.connection import InputThread

                if controlador.original_run is not None:

                    InputThread.run = (
                        controlador.original_run
                    )

            else:

                # Se nao houve interrupcao,
                # utilizar a paragem normal.

                controlador.fechar()

        except Exception as exc:

            resultado["cleanup_error"] = repr(exc)

        OUTPUT.parent.mkdir(
            parents=True,
            exist_ok=True
        )

        OUTPUT.write_text(
            json.dumps(
                resultado,
                indent=4
            ),
            encoding="utf-8"
        )

        print("\nRESULTADO FINAL")

        print(
            json.dumps(
                resultado,
                indent=4
            )
        )

        print("Evidencias:", OUTPUT)

        print(
            "Desligue fisicamente o Thymio "
            "antes de preparar o proximo ensaio."
        )


if __name__ == "__main__":
    main()

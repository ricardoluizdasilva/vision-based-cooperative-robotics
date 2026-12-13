
"""
Teste do protocolo Aseba sem movimento.

Valida:
- transferencia de bytecode;
- escrita na memoria do utilizador;
- rececao de eventos ACK e DONE;
- temporizacao local;
- rejeicao de sequencias repetidas.
"""

import sys
import json
import time
import queue
from pathlib import Path

from thymiodirect.assembler import Assembler


# =====================================================
# CONFIGURACAO
# =====================================================

ROOT = Path(__file__).resolve().parents[3]

sys.path.insert(
    0, str(ROOT / "src/navegacao")
)

from controlar_thymio import ControladorThymio
from validar_comunicacao import validar_comunicacao

SOURCE = (
    ROOT / "src/firmware/thymio"
    / "teste_protocolo.asm"
)

OUTPUT = (
    ROOT / "evidencias/watchdog"
    / "teste_protocolo.json"
)

EVENT_ACK = 100
EVENT_DONE = 101

COMMAND_TEST = 1

TIMEOUT_S = 3.0
DUPLICATE_WAIT_S = 1.5

REFRESH_VARIABLES = {
    "motor.left.target",
    "motor.right.target",
    "motor.left.speed",
    "motor.right.speed",
    "timer.period"
}


# =====================================================
# RECECAO DE EVENTOS
# =====================================================

def aguardar_evento(
    eventos,
    controlador,
    evento_esperado,
    sequencia
):

    limite = time.monotonic() + TIMEOUT_S

    while time.monotonic() < limite:

        validar_comunicacao(controlador)

        try:
            evento = eventos.get(timeout=0.1)

        except queue.Empty:
            continue

        if (
            evento["node_id"]
            != controlador.node_id
        ):
            continue

        if (
            evento["event_id"] != evento_esperado
            or evento["args"] != [sequencia]
        ):
            raise RuntimeError(
                f"Evento inesperado: {evento}"
            )

        return evento

    raise TimeoutError(
        f"Evento {evento_esperado} "
        f"nao recebido para sequencia {sequencia}"
    )


# =====================================================
# TESTE PRINCIPAL
# =====================================================

def main():

    if input(
        "Confirme rodas suspensas. "
        "Escreva TESTAR: "
    ) != "TESTAR":

        print("Teste cancelado.")
        return

    eventos = queue.Queue()

    resultados = []

    aprovado = False

    erro = None

    async def on_user_event(
        node_id,
        event_id,
        args
    ):

        if event_id in (EVENT_ACK, EVENT_DONE):

            eventos.put({
                "node_id": node_id,
                "event_id": event_id,
                "args": list(args),
                "timestamp": time.monotonic()
            })

    try:

        with ControladorThymio() as controlador:

            controlador.parar()

            validar_comunicacao(controlador)

            conn = controlador.conn
            node_id = controlador.node_id

            source = SOURCE.read_text(
                encoding="utf-8"
            )

            with conn.input_lock:

                node = conn.remote_nodes[node_id]

                assembler = Assembler(
                    node, source
                )

                defs = assembler.node_definitions()

                bytecode = assembler.assemble()

                base = defs["_userdata"]

                capacidade_dados = (
                    defs["_topdata"]
                )

                capacidade_bytecode = getattr(
                    node, "bytecode_size", None
                )

            print("Base userdata:", base)

            print(
                "Capacidade dados:",
                capacidade_dados
            )

            print(
                "Capacidade bytecode:",
                capacidade_bytecode
            )

            print(
                "Bytecode gerado:",
                len(bytecode),
                "palavras"
            )

            if base + 4 > capacidade_dados:
                raise RuntimeError(
                    "Memoria de dados insuficiente."
                )

            if (
                not isinstance(
                    capacidade_bytecode, int
                )
                or len(bytecode)
                > capacidade_bytecode
            ):
                raise RuntimeError(
                    "Capacidade de bytecode "
                    "invalida ou insuficiente."
                )

            conn.on_user_event = on_user_event

            conn.set_refreshing_coverage(
                REFRESH_VARIABLES
            )

            try:

                controlador.parar()

                print("\nTransferindo bytecode...")

                conn.set_bytecode(
                    node_id, bytecode
                )

                time.sleep(0.3)

                validar_comunicacao(controlador)

                conn.reset(node_id)

                time.sleep(0.1)

                conn.run(node_id)

                time.sleep(1.0)

                validar_comunicacao(controlador)

                # Tres pedidos distintos.

                for sequencia in (1, 2, 3):

                    print(
                        f"\nEnviando sequencia "
                        f"{sequencia}"
                    )

                    inicio = time.monotonic()

                    conn.set_variables(
                        node_id,
                        base,
                        [
                            COMMAND_TEST,
                            sequencia
                        ]
                    )

                    ack = aguardar_evento(
                        eventos,
                        controlador,
                        EVENT_ACK,
                        sequencia
                    )

                    done = aguardar_evento(
                        eventos,
                        controlador,
                        EVENT_DONE,
                        sequencia
                    )

                    duracao = (
                        done["timestamp"]
                        - ack["timestamp"]
                    )

                    resultado = {
                        "sequence": sequencia,
                        "ack_received": True,
                        "done_received": True,
                        "ack_latency_s": (
                            ack["timestamp"] - inicio
                        ),
                        "ack_to_done_s": duracao
                    }

                    resultados.append(resultado)

                    print(
                        f"ACK: {sequencia}"
                    )

                    print(
                        f"DONE: {sequencia}"
                    )

                    print(
                        f"ACK -> DONE: "
                        f"{duracao:.3f} s"
                    )

                    # Limites experimentais
                    # para detetar anomalias grosseiras.
                    if not 0.3 <= duracao <= 0.9:
                        raise RuntimeError(
                            "Intervalo temporal "
                            "inesperado."
                        )

                    time.sleep(0.5)

                # Testar rejeicao de duplicados.

                print(
                    "\nReenviando sequencia 3..."
                )

                conn.set_variables(
                    node_id,
                    base,
                    [COMMAND_TEST, 3]
                )

                limite = (
                    time.monotonic()
                    + DUPLICATE_WAIT_S
                )

                while time.monotonic() < limite:

                    validar_comunicacao(
                        controlador
                    )

                    try:
                        evento = eventos.get(
                            timeout=0.1
                        )

                    except queue.Empty:
                        continue

                    raise RuntimeError(
                        f"Sequencia repetida "
                        f"produziu evento: {evento}"
                    )

                print(
                    "Sequencia repetida ignorada."
                )

                aprovado = True

            finally:

                controlador.parar()

                # Desativar os dois temporizadores
                # deste programa de teste sem movimento.

                conn.set_var_array(
                    node_id,
                    "timer.period",
                    [0, 0]
                )

                controlador.parar()

    except Exception as exc:

        erro = repr(exc)

        aprovado = False

        print("\nERRO:", erro)

        print(
            "Confirme a paragem fisica."
        )

    finally:

        OUTPUT.parent.mkdir(
            parents=True,
            exist_ok=True
        )

        OUTPUT.write_text(
            json.dumps({
                "status": (
                    "passed" if aprovado
                    else "failed"
                ),
                "movement_requested": False,
                "results": resultados,
                "duplicate_test_passed": aprovado,
                "error": erro
            }, indent=4),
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


"""
Teste experimental do executor local Aseba.

Executar exclusivamente com rodas suspensas.

Valida:
- Inicializacao do executor;
- Movimento para a frente;
- Rotacao para a esquerda;
- Rotacao para a direita;
- Paragem pelo temporizador local;
- Bloqueio de novos movimentos por STOP.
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
    / "executor_impulsos.asm"
)

COMPILED = (
    ROOT / "evidencias/watchdog"
    / "executor_impulsos_bytecode.json"
)

OUTPUT = (
    ROOT / "evidencias/watchdog"
    / "teste_executor.json"
)

EVENT_ACK = 100
EVENT_DONE = 101
EVENT_ABORT = 102
EVENT_READY = 103

COMMAND_STOP = 4

TIMEOUT_S = 3.0
INTERVALO_ESTABILIZACAO_S = 1.0

COMANDOS = [
    (1, "MOVE_FORWARD", 200, 200),
    (2, "TURN_LEFT", -100, 100),
    (3, "TURN_RIGHT", 100, -100)
]

REFRESH_VARIABLES = {
    "motor.left.target",
    "motor.right.target",
    "motor.left.speed",
    "motor.right.speed",
    "timer.period"
}


# =====================================================
# EVENTOS
# =====================================================

def aguardar_evento(
    eventos,
    controlador,
    event_id,
    argumento
):

    limite = time.monotonic() + TIMEOUT_S

    while time.monotonic() < limite:

        validar_comunicacao(controlador)

        try:
            evento = eventos.get(timeout=0.1)

        except queue.Empty:
            continue

        if evento["node_id"] != controlador.node_id:
            continue

        if (
            evento["event_id"] != event_id
            or evento["args"] != [argumento]
        ):

            raise RuntimeError(
                f"Evento inesperado: {evento}"
            )

        return evento

    raise TimeoutError(
        f"Evento {event_id} nao recebido."
    )


# =====================================================
# VERIFICAR PARAGEM
# =====================================================

def verificar_paragem(controlador):

    validar_comunicacao(controlador)

    conn = controlador.conn
    node_id = controlador.node_id

    with conn.input_lock:

        node = conn.remote_nodes[node_id]

        estado = {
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
            )
        }

    print("Estado observado:", estado)

    if (
        estado["left_target"] != 0
        or estado["right_target"] != 0
        or estado["left_speed"] != 0
        or estado["right_speed"] != 0
        or estado["timer_period"][0] != 0
    ):

        raise RuntimeError(
            "Paragem local nao confirmada."
        )

    return estado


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

        with ControladorThymio(
            timeout=20.0
        ) as controlador:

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
                or len(bytecode) > capacidade
                or bytecode != compilado["bytecode"]
                or base != 128
                or base + 4 > defs["_topdata"]
            ):

                raise RuntimeError(
                    "Bytecode ou memoria "
                    "diferente do esperado."
                )

            conn.on_user_event = on_user_event

            conn.set_refreshing_coverage(
                REFRESH_VARIABLES
            )

            try:

                print("\nTransferindo executor...")

                controlador.parar()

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

                print("READY recebido.")

                time.sleep(
                    INTERVALO_ESTABILIZACAO_S
                )

                verificar_paragem(controlador)

                # =====================================
                # TESTAR OS TRES MOVIMENTOS
                # =====================================

                for sequencia, comando in enumerate(
                    COMANDOS, start=1
                ):

                    codigo, nome, left, right = comando

                    print("\n" + "=" * 60)

                    print("COMANDO:", nome)
                    print("SEQUENCIA:", sequencia)
                    print(
                        "Motores esperados:",
                        left, right
                    )

                    if input(
                        "Rodas suspensas e livres? "
                        "Escreva EXECUTAR: "
                    ) != "EXECUTAR":

                        raise RuntimeError(
                            "Teste interrompido."
                        )

                    validar_comunicacao(controlador)

                    verificar_paragem(controlador)

                    inicio = time.monotonic()

                    conn.set_variables(
                        node_id,
                        base,
                        [codigo, sequencia]
                    )

                    ack = aguardar_evento(
                        eventos,
                        controlador,
                        EVENT_ACK,
                        sequencia
                    )

                    print("ACK recebido.")

                    done = aguardar_evento(
                        eventos,
                        controlador,
                        EVENT_DONE,
                        sequencia
                    )

                    print("DONE recebido.")

                    duracao = (
                        done["timestamp"]
                        - ack["timestamp"]
                    )

                    print(
                        f"ACK -> DONE: "
                        f"{duracao:.3f} s"
                    )

                    # Nao enviar STOP aqui.
                    # Verificar a paragem local.

                    time.sleep(
                        INTERVALO_ESTABILIZACAO_S
                    )

                    estado = verificar_paragem(
                        controlador
                    )

                    if not 0.3 <= duracao <= 0.9:

                        raise RuntimeError(
                            "Intervalo temporal "
                            "inesperado."
                        )

                    observacao = input(
                        "Movimento correto e "
                        "paragem fisica confirmada? "
                        "Escreva SIM: "
                    )

                    resultados.append({
                        "sequence": sequencia,
                        "command": nome,
                        "ack_received": True,
                        "done_received": True,
                        "ack_latency_s": (
                            ack["timestamp"] - inicio
                        ),
                        "ack_to_done_s": duracao,
                        "final_state": estado,
                        "physical_confirmation": (
                            observacao == "SIM"
                        )
                    })

                    if observacao != "SIM":

                        raise RuntimeError(
                            "Validacao fisica falhou."
                        )

                # =====================================
                # TESTAR STOP E BLOQUEIO
                # =====================================

                print("\nTESTE STOP / LOCKED")

                conn.set_variables(
                    node_id,
                    base,
                    [COMMAND_STOP, 4]
                )

                aguardar_evento(
                    eventos,
                    controlador,
                    EVENT_ABORT,
                    3
                )

                time.sleep(1.0)

                verificar_paragem(controlador)

                print("ABORT recebido.")

                if input(
                    "Confirmar teste de bloqueio "
                    "com rodas suspensas? "
                    "Escreva TESTAR: "
                ) != "TESTAR":

                    raise RuntimeError(
                        "Teste de bloqueio cancelado."
                    )

                # Este pedido deve ser ignorado
                # porque o executor esta LOCKED.

                conn.set_variables(
                    node_id,
                    base,
                    [1, 5]
                )

                limite = time.monotonic() + 1.5

                while time.monotonic() < limite:

                    verificar_paragem(controlador)

                    try:
                        evento = eventos.get(
                            timeout=0.1
                        )

                    except queue.Empty:
                        continue

                    raise RuntimeError(
                        f"Evento inesperado "
                        f"apos bloqueio: {evento}"
                    )

                if input(
                    "Confirmou ausencia de movimento? "
                    "Escreva SIM: "
                ) != "SIM":

                    raise RuntimeError(
                        "Bloqueio nao confirmado."
                    )

                print(
                    "Novo movimento rejeitado."
                )

                aprovado = True

            finally:

                # Paragem redundante.
                # Nao desativar o temporizador local
                # enquanto possa existir movimento.

                try:

                    conn.set_variables(
                        node_id,
                        base,
                        [COMMAND_STOP, 6]
                    )

                finally:

                    controlador.parar()

    except (Exception, KeyboardInterrupt) as exc:

        erro = repr(exc)

        aprovado = False

        print("\nERRO:", erro)

        print(
            "Confirme imediatamente "
            "a paragem fisica."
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
                "results": resultados,
                "stop_lock_test_passed": aprovado,
                "wireless_loss_test_passed": False,
                "independent_safety_validated": False,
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

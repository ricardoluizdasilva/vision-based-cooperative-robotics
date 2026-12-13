"""
Controlador experimental Thymio com executor Aseba.

Os movimentos sao temporizados localmente no robot.

Nao repetir automaticamente pedidos de movimento.
Qualquer falha implica paragem e bloqueio da sessao.
"""

import json
import math
import queue
import time
from pathlib import Path

from thymiodirect.assembler import Assembler

from controlar_thymio import ControladorThymio
from validar_comunicacao import validar_comunicacao


# =====================================================
# CONFIGURACAO
# =====================================================

ROOT = Path(__file__).resolve().parents[2]

SOURCE = (
    ROOT / "src/firmware/thymio"
    / "executor_impulsos.asm"
)

COMPILED = (
    ROOT / "evidencias/watchdog"
    / "executor_impulsos_bytecode.json"
)

EVENT_ACK = 100
EVENT_DONE = 101
EVENT_ABORT = 102
EVENT_READY = 103

COMMAND_STOP = 4

DURACAO_IMPULSO_S = 0.5

TIMEOUT_EVENTO_S = 3.0
TIMEOUT_LIGACAO_S = 20.0

TEMPO_ESTABILIZACAO_S = 1.0

MAX_SEQUENCE = 32766

COMANDOS = {
    (200, 200): 1,
    (-100, 100): 2,
    (100, -100): 3,
    (100, 100): 5
}

REFRESH_VARIABLES = {
    "motor.left.target",
    "motor.right.target",
    "motor.left.speed",
    "motor.right.speed",
    "timer.period",
    "button.center"
}


# =====================================================
# CONTROLADOR
# =====================================================

class ControladorThymioWatchdog(ControladorThymio):

    def __init__(self):

        super().__init__(
            timeout=TIMEOUT_LIGACAO_S
        )

        self.eventos = queue.Queue()

        self.base = None
        self.sequencia = 0

        self.executor_carregado = False
        self.bloqueado = False

        self.ultimo_impulso = None

    # -------------------------------------------------
    # EVENTOS ASEBA
    # -------------------------------------------------

    async def receber_evento(
        self, node_id, event_id, args
    ):

        if node_id != self.node_id:
            return

        if event_id in (
            EVENT_ACK,
            EVENT_DONE,
            EVENT_ABORT,
            EVENT_READY
        ):

            self.eventos.put({
                "node_id": node_id,
                "event_id": event_id,
                "args": list(args),
                "timestamp": time.monotonic()
            })

    def aguardar_evento(
        self, event_id, argumento
    ):

        limite = (
            time.monotonic()
            + TIMEOUT_EVENTO_S
        )

        while time.monotonic() < limite:

            validar_comunicacao(self)

            try:
                evento = self.eventos.get(
                    timeout=0.1
                )

            except queue.Empty:
                continue

            if (
                evento["event_id"] != event_id
                or evento["args"] != [argumento]
            ):

                self.bloqueado = True

                raise RuntimeError(
                    f"Evento inesperado: {evento}"
                )

            return evento

        self.bloqueado = True

        raise TimeoutError(
            f"Evento {event_id} nao recebido."
        )

    def verificar_eventos_pendentes(self):

        try:
            evento = self.eventos.get_nowait()

        except queue.Empty:
            return

        self.bloqueado = True

        raise RuntimeError(
            f"Evento pendente inesperado: {evento}"
        )

    # -------------------------------------------------
    # LIGACAO E CARREGAMENTO
    # -------------------------------------------------

    def ligar(self):

        super().ligar()

        # Paragem redundante antes do carregamento.
        super().parar()

        validar_comunicacao(self)

        source = SOURCE.read_text(
            encoding="utf-8"
        )

        compilado = json.loads(
            COMPILED.read_text(
                encoding="utf-8"
            )
        )

        with self.conn.input_lock:

            node = self.conn.remote_nodes[
                self.node_id
            ]

            assembler = Assembler(
                node, source
            )

            defs = assembler.node_definitions()

            bytecode = assembler.assemble()

            self.base = defs["_userdata"]

            capacidade = node.bytecode_size

        if (
            not bytecode
            or bytecode != compilado["bytecode"]
            or len(bytecode) > capacidade
            or self.base != 128
            or self.base + 4 > defs["_topdata"]
        ):

            raise RuntimeError(
                "Executor diferente do compilado."
            )

        self.conn.on_user_event = (
            self.receber_evento
        )

        self.conn.set_refreshing_coverage(
            REFRESH_VARIABLES
        )

        print("Carregando executor Aseba...")

        self.conn.set_bytecode(
            self.node_id,
            bytecode
        )

        time.sleep(0.3)

        validar_comunicacao(self)

        self.conn.reset(self.node_id)

        time.sleep(0.1)

        # A partir deste ponto, qualquer falha
        # exige tentativa de bloqueio local.

        self.executor_carregado = True

        self.conn.run(self.node_id)

        self.aguardar_evento(
            EVENT_READY, 0
        )

        time.sleep(
            TEMPO_ESTABILIZACAO_S
        )

        self.verificar_imobilidade()

        print("Executor Aseba preparado.")

    # -------------------------------------------------
    # VERIFICAR IMOBILIDADE
    # -------------------------------------------------

    def verificar_imobilidade(self):

        if self.bloqueado:

            raise RuntimeError(
                "Executor bloqueado."
            )

        validar_comunicacao(self)

        self.verificar_eventos_pendentes()

        with self.conn.input_lock:

            node = self.conn.remote_nodes[
                self.node_id
            ]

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
                    node.get_var_array(
                        "timer.period"
                    )
                ),
                "button_center": node.get_var(
                    "button.center"
                )
            }

        if (
            estado["left_target"] != 0
            or estado["right_target"] != 0
            or estado["left_speed"] != 0
            or estado["right_speed"] != 0
            or estado["timer_period"] != [0, 50]
            or estado["button_center"] != 0
        ):

            self.bloqueado = True

            raise RuntimeError(
                f"Estado inesperado: {estado}"
            )

        return estado

    # -------------------------------------------------
    # EXECUCAO LOCAL DE IMPULSOS
    # -------------------------------------------------

    def impulso(
        self, esquerda, direita, duracao, deadline=None
    ):

        try:

            if (
                not self.executor_carregado
                or self.bloqueado
            ):

                raise RuntimeError(
                    "Executor indisponivel."
                )

            if (
                type(esquerda) is not int
                or type(direita) is not int
                or (esquerda, direita)
                not in COMANDOS
            ):

                raise ValueError(
                    "Comando de motores invalido."
                )

            if (
                not math.isfinite(duracao)
                or duracao != DURACAO_IMPULSO_S
            ):

                raise ValueError(
                    "Apenas impulsos de 500 ms."
                )

            self.verificar_imobilidade()

            if self.sequencia >= MAX_SEQUENCE:

                raise RuntimeError(
                    "Limite de sequencias atingido."
                )

            self.sequencia += 1

            codigo = COMANDOS[
                (esquerda, direita)
            ]

            inicio = time.monotonic()

            print(
                f"Impulso local: "
                f"seq={self.sequencia}, "
                f"L={esquerda}, R={direita}",
                flush=True
            )

            if deadline is not None:
                if not math.isfinite(deadline) or time.monotonic() >= deadline:
                    raise RuntimeError("Prazo de validade do movimento expirado.")

            self.conn.set_variables(
                self.node_id,
                self.base,
                [codigo, self.sequencia]
            )

            ack = self.aguardar_evento(
                EVENT_ACK,
                self.sequencia
            )

            done = self.aguardar_evento(
                EVENT_DONE,
                self.sequencia
            )

            intervalo = (
                done["timestamp"]
                - ack["timestamp"]
            )

            if not 0.3 <= intervalo <= 0.9:

                raise RuntimeError(
                    "Intervalo ACK-DONE anormal."
                )

            time.sleep(
                TEMPO_ESTABILIZACAO_S
            )

            estado = (
                self.verificar_imobilidade()
            )

            self.ultimo_impulso = {
                "sequence": self.sequencia,
                "command": codigo,
                "ack_received": True,
                "done_received": True,
                "ack_latency_s": (
                    ack["timestamp"] - inicio
                ),
                "ack_to_done_s": intervalo,
                "final_state": estado
            }

            print(
                f"Impulso concluido: "
                f"{intervalo:.3f}s",
                flush=True
            )

            return self.ultimo_impulso

        except BaseException:

            self.bloqueado = True

            self.parar()

            raise

    # -------------------------------------------------
    # PARAGEM DEFINITIVA
    # -------------------------------------------------

    def parar(self):

        self.bloqueado = True

        if (
            self.conn is None
            or self.node_id is None
        ):
            return

        erros = []

        if (
            self.executor_carregado
            and self.base is not None
        ):

            try:

                self.conn.set_variables(
                    self.node_id,
                    self.base,
                    [
                        COMMAND_STOP,
                        self.sequencia + 1
                    ]
                )

            except Exception as erro:
                erros.append(erro)

        # Escrita direta exclusivamente de zeros,
        # como mecanismo redundante de paragem.

        try:
            super().parar()

        except Exception as erro:
            erros.append(erro)

        if erros:

            raise RuntimeError(
                "Falha na paragem remota. "
                "Desligue fisicamente o Thymio."
            ) from erros[0]

        print(
            "Paragem solicitada; "
            "sessao bloqueada."
        )

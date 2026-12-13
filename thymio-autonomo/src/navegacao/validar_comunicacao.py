
"""
Validacao da comunicacao Wireless do Thymio.
"""

import math
import time

MAX_IDADE_MENSAGEM_S = 1.0


def validar_comunicacao(controlador):

    conn = controlador.conn
    node_id = controlador.node_id

    if conn is None or node_id is None:
        raise RuntimeError("Ligacao indisponivel.")

    if not controlador.loop.is_running():
        raise RuntimeError("Event loop inativo.")

    if not conn.input_thread.is_alive():
        raise RuntimeError("Thread de leitura inativa.")

    if conn.comm_error is not None:
        raise RuntimeError(
            f"Erro de comunicacao: {conn.comm_error}"
        )

    with conn.input_lock:

        node = conn.remote_nodes.get(node_id)

        if node is None:
            raise RuntimeError("No remoto indisponivel.")

        if node_id not in conn.remote_node_set:
            raise RuntimeError("No remoto desconectado.")

        if not node.handshake_done:
            raise RuntimeError("Handshake incompleto.")

        idade = time.time() - node.last_msg_time

    if (
        not math.isfinite(idade)
        or idade < 0
        or idade > MAX_IDADE_MENSAGEM_S
    ):
        raise RuntimeError(
            f"Comunicacao desatualizada: {idade:.3f}s"
        )

    return {
        "node_id": node_id,
        "communication_ok": True,
        "last_message_age_s": idade
    }


import argparse
import asyncio
import threading
import time

from thymiodirect import Connection


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--porta", default="/dev/ttyACM0")
    parser.add_argument("--duracao", type=float, default=10.0)
    args = parser.parse_args()

    loop = asyncio.new_event_loop()
    conn = None

    def executar_loop():
        asyncio.set_event_loop(loop)
        loop.run_forever()

    thread_loop = threading.Thread(
        target=executar_loop,
        daemon=True
    )
    thread_loop.start()

    try:
        print("=== DIAGNÓSTICO THYMIO WIRELESS ===")

        conn = Connection.serial(
            port=args.porta,
            loop=loop,
            debug=True
        )

        print("Porta aberta:", args.porta)
        print("Ciclo de eventos ativo.")

        conn.handshake()
        print("Pedido de descoberta enviado.")

        inicio = time.monotonic()

        while time.monotonic() - inicio < args.duracao:
            with conn.input_lock:
                nos = {
                    node_id: {
                        "handshake_done": node.handshake_done,
                        "nome": node.name,
                        "variaveis": len(node.named_variables),
                        "funcoes": len(node.native_functions),
                        "funcoes_esperadas": node.num_native_fun,
                    }
                    for node_id, node
                    in conn.remote_nodes.items()
                }

                concluidos = list(conn.remote_node_set)

            print(
                "Estado:",
                {
                    "nos": nos,
                    "handshakes_concluidos": concluidos
                }
            )

            if concluidos:
                print("HANDSHAKE CONCLUÍDO")
                break

            time.sleep(1)

        if not conn.remote_node_set:
            print("HANDSHAKE INCOMPLETO")

    finally:
        if conn is not None:
            # Sinalizar primeiro a terminação.
            conn.shutdown()

            # Permitir que a thread termine a leitura
            # antes de fechar a porta série.
            conn.input_thread.join(timeout=3)

            if conn.input_thread.is_alive():
                print(
                    "AVISO: thread de leitura ainda ativa."
                )
            else:
                conn.close()

        # Dar oportunidade às tarefas pendentes
        # para concluírem o encerramento.
        async def cancelar_tarefas():
            tarefas = [
                t for t in asyncio.all_tasks()
                if t is not asyncio.current_task()
            ]
            for tarefa in tarefas:
                tarefa.cancel()
            if tarefas:
                await asyncio.gather(
                    *tarefas,
                    return_exceptions=True
                )

        try:
            futuro = asyncio.run_coroutine_threadsafe(
                cancelar_tarefas(), loop
            )
            futuro.result(timeout=3)
        except Exception as exc:
            print("Aviso ao cancelar tarefas:", exc)

        loop.call_soon_threadsafe(loop.stop)
        thread_loop.join(timeout=3)

        if not thread_loop.is_alive():
            loop.close()

        print("Diagnóstico terminado.")


if __name__ == "__main__":
    main()

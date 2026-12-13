
import argparse
import asyncio
import threading
import time

from thymiodirect import Connection
from thymiodirect.connection import InputThread


def leitura_thread_safe(self):
    """Leitura com agendamento seguro entre threads."""
    while self.running:
        try:
            msg = self.read_message()
            msg.decode()

            if self.loop and self.handle_msg:
                asyncio.run_coroutine_threadsafe(
                    self.handle_msg(msg),
                    self.loop
                )
        except TimeoutError:
            pass
        except Exception as exc:
            if self.running:
                print("Erro na leitura:", repr(exc))
            break


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--porta", default="/dev/ttyACM0")
    parser.add_argument("--duracao", type=float, default=12)
    args = parser.parse_args()

    # Correção temporária em memória.
    InputThread.run = leitura_thread_safe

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
        print("=== THYMIO — DIAGNOSTICO V3 ===")

        conn = Connection.serial(
            port=args.porta,
            loop=loop,
            debug=True
        )

        print("Porta aberta:", args.porta)

        conn.handshake()
        print("LIST_NODES enviado")

        inicio = time.monotonic()

        while time.monotonic() - inicio < args.duracao:
            with conn.input_lock:
                nos = {
                    node_id: {
                        "handshake": node.handshake_done,
                        "variaveis": len(node.named_variables),
                        "funcoes": len(node.native_functions),
                        "esperadas": node.num_native_fun,
                    }
                    for node_id, node in conn.remote_nodes.items()
                }

                concluidos = list(conn.remote_node_set)

            print("Estado:", nos, "Concluidos:", concluidos)

            if concluidos:
                print("HANDSHAKE CONCLUIDO")
                break

            time.sleep(0.5)

        if not conn.remote_node_set:
            print("HANDSHAKE INCOMPLETO")

    finally:
        if conn is not None:
            conn.shutdown()

            conn.input_thread.join(timeout=3)

            # Cancelar tarefas antes de fechar a porta.
            async def cancelar():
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
                    cancelar(), loop
                )
                futuro.result(timeout=3)
            except Exception as exc:
                print("Aviso no encerramento:", exc)

            if not conn.input_thread.is_alive():
                conn.close()
            else:
                print("AVISO: thread de leitura ainda ativa")

        loop.call_soon_threadsafe(loop.stop)
        thread_loop.join(timeout=3)

        if not thread_loop.is_alive():
            loop.close()

        print("Diagnostico terminado")


if __name__ == "__main__":
    main()

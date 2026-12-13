#!/usr/bin/env python3
"""Diagnostico de descoberta Thymio sem comandos aos motores."""
import argparse
import asyncio
import threading
import time
from thymiodirect import Connection


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--porta', default='/dev/ttyACM0')
    parser.add_argument('--duracao', type=float, default=12.0)
    args = parser.parse_args()
    if not 1 <= args.duracao <= 30:
        parser.error('--duracao deve estar entre 1 e 30 segundos')

    loop = asyncio.new_event_loop()
    ready = threading.Event()
    def run_loop():
        asyncio.set_event_loop(loop)
        ready.set()
        loop.run_forever()
    worker = threading.Thread(target=run_loop, daemon=True)
    worker.start()
    ready.wait(timeout=2)
    conn = None
    started = time.monotonic()
    def elapsed():
        return f'{time.monotonic()-started:.2f}s'

    try:
        print('=== DIAGNOSTICO THYMIO — SEM MOTORES ===', flush=True)
        conn = Connection.serial(port=args.porta, loop=loop, debug=True)
        print(f'[{elapsed()}] Porta aberta e loop ativo', flush=True)
        conn.handshake()
        print(f'[{elapsed()}] LIST_NODES enviado', flush=True)
        deadline = time.monotonic() + args.duracao
        while time.monotonic() < deadline:
            with conn.input_lock:
                snapshot = {
                    nid: {
                        'handshake_done': node.handshake_done,
                        'variaveis': len(node.named_variables),
                        'funcoes': len(node.native_functions),
                        'funcoes_esperadas': node.num_native_fun,
                    }
                    for nid, node in conn.remote_nodes.items()
                }
                completed = list(conn.remote_node_set)
            print(f'[{elapsed()}] nos={snapshot}; concluidos={completed}', flush=True)
            if completed:
                print('HANDSHAKE CONCLUIDO', flush=True)
                break
            time.sleep(0.5)
        else:
            print('HANDSHAKE INCOMPLETO', flush=True)
    except Exception as exc:
        print(f'ERRO: {type(exc).__name__}: {exc}', flush=True)
    finally:
        if conn is not None:
            # Prevent the input thread from scheduling further callbacks.
            conn.shutdown()
            conn.input_thread.join(timeout=2.5)
            if conn.input_thread.is_alive():
                print('AVISO: thread de leitura nao terminou; porta nao sera fechada manualmente.', flush=True)
            # Cancel queued callbacks while the serial port remains open.
            async def cancel_pending():
                tasks = [t for t in asyncio.all_tasks() if t is not asyncio.current_task()]
                for task in tasks:
                    task.cancel()
                if tasks:
                    await asyncio.gather(*tasks, return_exceptions=True)
            try:
                asyncio.run_coroutine_threadsafe(cancel_pending(), loop).result(timeout=3)
            except Exception as exc:
                print(f'AVISO: tarefas pendentes: {type(exc).__name__}: {exc}', flush=True)
            if not conn.input_thread.is_alive():
                conn.close()
        loop.call_soon_threadsafe(loop.stop)
        worker.join(timeout=2)
        if not worker.is_alive():
            loop.close()
        print('Diagnostico terminado.', flush=True)

if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Teste de impulso mínimo com rodas suspensas. NÃO executar sobre bancada."""
import argparse
import asyncio
import threading
import time

from thymiodirect import Connection
from thymiodirect.connection import InputThread


def input_run_threadsafe(self):
    while self.running:
        try:
            msg = self.read_message()
            msg.decode()
            if self.loop is not None and self.handle_msg is not None:
                coro = self.handle_msg(msg)
                try:
                    asyncio.run_coroutine_threadsafe(coro, self.loop)
                except RuntimeError:
                    coro.close()
                    if self.running:
                        raise
        except TimeoutError:
            continue
        except Exception as exc:
            if self.running:
                print(f"Erro na leitura: {exc!r}", flush=True)
            break


async def drain_tasks():
    current = asyncio.current_task()
    tasks = [task for task in asyncio.all_tasks() if task is not current]
    for task in tasks:
        task.cancel()
    if tasks:
        await asyncio.gather(*tasks, return_exceptions=True)


def main():
    parser = argparse.ArgumentParser(description="Impulso mínimo de avanço com rodas suspensas")
    parser.add_argument('--porta', default='/dev/ttyACM0')
    parser.add_argument('--timeout', type=float, default=10.0)
    parser.add_argument('--confirmar-rodas-suspensas', action='store_true')
    args = parser.parse_args()
    if not args.confirmar_rodas_suspensas:
        parser.error('É obrigatório --confirmar-rodas-suspensas')
    if args.timeout <= 0:
        parser.error('--timeout deve ser positivo')

    InputThread.run = input_run_threadsafe
    loop = asyncio.new_event_loop()
    started = threading.Event()

    def run_loop():
        asyncio.set_event_loop(loop)
        started.set()
        loop.run_forever()

    worker = threading.Thread(target=run_loop, name='thymio-asyncio', daemon=True)
    worker.start()
    started.wait(timeout=2)
    conn = None
    node_id = None
    try:
        print('=== THYMIO — IMPULSO CURTO, RODAS SUSPENSAS ===', flush=True)
        conn = Connection.serial(port=args.porta, loop=loop)
        print('Porta aberta:', args.porta, flush=True)
        conn.handshake()
        deadline = time.monotonic() + args.timeout
        while time.monotonic() < deadline:
            with conn.input_lock:
                if conn.remote_node_set:
                    node_id = next(iter(conn.remote_node_set))
            if node_id is not None:
                break
            time.sleep(0.1)
        if node_id is None:
            raise TimeoutError('Handshake não concluído dentro do prazo')
        print('Handshake concluído; nó:', node_id, flush=True)
        # Impulso limitado: valor de velocidade 20 (unidade nativa Thymio), 0,2 s.
        # Não há equivalência calibrada com cm/s; não é navegação.
        conn.set_var(node_id, 'motor.left.target', 0)
        conn.set_var(node_id, 'motor.right.target', 0)
        time.sleep(0.2)
        print('A enviar impulso de avanço: L=100, R=100, duração=0,50 s', flush=True)
        try:
            conn.set_var(node_id, 'motor.left.target', 100)
            conn.set_var(node_id, 'motor.right.target', 100)
            time.sleep(0.50)
        finally:
            conn.set_var(node_id, 'motor.left.target', 0)
            conn.set_var(node_id, 'motor.right.target', 0)
            print('Comandos de paragem enviados.', flush=True)
        print('Verifique visualmente o movimento e a paragem das duas rodas.', flush=True)
    except Exception as exc:
        print(f'ERRO: {type(exc).__name__}: {exc}', flush=True)
    finally:
        # Tentar parar antes de desmontar a comunicação, mesmo em caso de erro.
        if conn is not None and node_id is not None:
            try:
                conn.set_var(node_id, 'motor.left.target', 0)
                conn.set_var(node_id, 'motor.right.target', 0)
            except Exception as exc:
                print(f'ALERTA: não foi possível confirmar envio de paragem: {exc!r}', flush=True)
                print('Desligue fisicamente o Thymio.', flush=True)
        # 1. Terminar a thread de leitura, mantendo a porta aberta.
        if conn is not None:
            conn.input_thread.terminate()
            conn.input_thread.join(timeout=3)
            if conn.input_thread.is_alive():
                print('ERRO: thread de leitura ainda ativa; encerramento não confirmado.', flush=True)

        # 2. Parar o loop e aguardar a sua thread. Não cancelar tarefas
        #    através de run_coroutine_threadsafe durante o shutdown: a
        #    própria biblioteca pode chamar loop.stop() nessa altura.
        if loop.is_running():
            loop.call_soon_threadsafe(loop.stop)
        worker.join(timeout=3)

        # 3. Com o loop parado, cancelar tarefas no próprio thread principal.
        if not worker.is_alive():
            try:
                loop.run_until_complete(drain_tasks())
                print('Tarefas assíncronas encerradas.', flush=True)
            except Exception as exc:
                print(f'AVISO ao encerrar tarefas: {exc!r}', flush=True)

        # 4. Fechar a porta apenas depois de terminar a leitura e callbacks.
        if conn is not None:
            conn.terminating = True
            if not conn.input_thread.is_alive():
                conn.close()
            else:
                print('AVISO: porta mantida aberta para evitar corrida.', flush=True)

        if not worker.is_alive():
            loop.close()
        else:
            print('AVISO: ciclo de eventos ainda ativo.', flush=True)
        print('Diagnóstico terminado.', flush=True)


if __name__ == '__main__':
    main()

"""Controlador experimental Thymio Wireless; apenas ensaios suspensos."""
import asyncio
import threading
import time
import math
from thymiodirect import Connection
from thymiodirect.connection import InputThread

PORTA_SERIAL = '/dev/ttyACM0'
TIMEOUT_LIGACAO_S = 10.0
NODE_ID_THYMIO = 58360
VELOCIDADE_PARAGEM = 0
VELOCIDADE_MAXIMA_TESTE = 100
TEMPO_MAXIMO_IMPULSO_S = 0.50
TEMPO_PARAGEM_INICIAL_S = 0.20
TEMPO_PARAGEM_FINAL_S = 1.0
INTERVALO_HANDSHAKE_S = 0.1
TIMEOUT_THREAD_S = 3.0
MOTOR_ESQUERDO = 'motor.left.target'
MOTOR_DIREITO = 'motor.right.target'
REFRESHING_RATE_S = 0.5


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
                print(f'Erro na leitura: {exc!r}', flush=True)
            break


async def drain_tasks():
    current = asyncio.current_task()
    tasks = [t for t in asyncio.all_tasks() if t is not current]
    for task in tasks:
        task.cancel()
    if tasks:
        await asyncio.gather(*tasks, return_exceptions=True)


class ControladorThymio:
    def __init__(self, porta=PORTA_SERIAL, timeout=TIMEOUT_LIGACAO_S):
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('Timeout deve ser positivo e finito')
        self.porta, self.timeout = porta, timeout
        self.conn = self.node_id = self.loop = self.worker = None
        self.original_run = None

    def ligar(self):
        self.original_run = InputThread.run
        InputThread.run = input_run_threadsafe
        self.loop = asyncio.new_event_loop()
        started = threading.Event()
        def run_loop():
            asyncio.set_event_loop(self.loop)
            started.set()
            self.loop.run_forever()
        self.worker = threading.Thread(target=run_loop, daemon=True)
        self.worker.start()
        if not started.wait(TIMEOUT_THREAD_S):
            raise TimeoutError('Loop não iniciado')
        self.conn = Connection.serial(port=self.porta, loop=self.loop, refreshing_rate=REFRESHING_RATE_S, refreshing_coverage={MOTOR_ESQUERDO, MOTOR_DIREITO})
        print('Porta aberta:', self.porta, flush=True)
        self.conn.handshake()
        deadline = time.monotonic() + self.timeout
        while time.monotonic() < deadline:
            with self.conn.input_lock:
                if NODE_ID_THYMIO in self.conn.remote_node_set:
                    self.node_id = NODE_ID_THYMIO
            if self.node_id is not None:
                print('Handshake concluído; nó:', self.node_id, flush=True)
                return
            time.sleep(INTERVALO_HANDSHAKE_S)
        raise TimeoutError('Handshake do nó esperado não concluído')

    def parar(self):
        erros = []
        for motor in (MOTOR_ESQUERDO, MOTOR_DIREITO):
            try:
                self.conn.set_var(self.node_id, motor, VELOCIDADE_PARAGEM)
            except Exception as exc:
                erros.append(exc)
        if erros:
            raise RuntimeError('Falha no envio de paragem; desligue fisicamente o Thymio') from erros[0]
        print('Comandos de paragem enviados.', flush=True)

    def impulso(self, esquerda, direita, duracao):
        if any(type(v) is not int or abs(v) > VELOCIDADE_MAXIMA_TESTE for v in (esquerda, direita)):
            raise ValueError('Velocidade fora dos limites de teste')
        if not math.isfinite(duracao) or not 0 < duracao <= TEMPO_MAXIMO_IMPULSO_S:
            raise ValueError('Duração fora dos limites de teste')
        if self.node_id is None or not self.loop.is_running() or not self.conn.input_thread.is_alive():
            raise RuntimeError('Comunicação não disponível')
        self.parar()
        time.sleep(TEMPO_PARAGEM_INICIAL_S)
        try:
            print(f'Impulso: L={esquerda}, R={direita}, duração={duracao:.2f} s', flush=True)
            self.conn.set_var(self.node_id, MOTOR_ESQUERDO, esquerda)
            self.conn.set_var(self.node_id, MOTOR_DIREITO, direita)
            time.sleep(duracao)
        finally:
            self.parar()
        time.sleep(TEMPO_PARAGEM_FINAL_S)

    def fechar(self):
        erros = []
        if self.conn is not None and self.node_id is not None:
            try:
                self.parar()
            except Exception as exc:
                erros.append(exc)
        if self.conn is not None:
            self.conn.input_thread.terminate()
            self.conn.input_thread.join(TIMEOUT_THREAD_S)
            if self.conn.input_thread.is_alive():
                erros.append(RuntimeError('Thread de leitura ainda ativa'))
        if self.loop is not None and self.loop.is_running():
            self.loop.call_soon_threadsafe(self.loop.stop)
        if self.worker is not None:
            self.worker.join(TIMEOUT_THREAD_S)
        worker_ativo = self.worker is not None and self.worker.is_alive()
        if self.loop is not None and not worker_ativo:
            try:
                self.loop.run_until_complete(drain_tasks())
                print('Tarefas assíncronas encerradas.', flush=True)
            except Exception as exc:
                erros.append(exc)
        if self.conn is not None:
            self.conn.terminating = True
            if not self.conn.input_thread.is_alive() and not worker_ativo:
                self.conn.close()
            else:
                erros.append(RuntimeError('Porta mantida aberta: encerramento incompleto'))
        if self.loop is not None and not worker_ativo:
            self.loop.close()
        if self.original_run is not None:
            InputThread.run = self.original_run
        if erros:
            raise RuntimeError(f'Encerramento incompleto: {erros!r}. Desligue fisicamente o Thymio.')
        print('Diagnóstico terminado.', flush=True)

    def __enter__(self):
        try:
            self.ligar()
            return self
        except BaseException:
            self.fechar()
            raise

    def __exit__(self, *exc):
        self.fechar()

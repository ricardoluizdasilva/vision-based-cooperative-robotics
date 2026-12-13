
"""
Validacao experimental do temporizador local Aseba.

Nao solicita movimento.
Executar exclusivamente com rodas suspensas.

O programa Aseba carregado mantem os motores a zero.
"""

import sys
import json
import time
from pathlib import Path

from thymiodirect.assembler import Assembler


# =====================================================
# CONFIGURACAO
# =====================================================

ROOT = Path(__file__).resolve().parents[3]

sys.path.insert(
    0,
    str(ROOT / "src/navegacao")
)

from controlar_thymio import ControladorThymio
from validar_comunicacao import validar_comunicacao

SOURCE = (
    ROOT / "src/firmware/thymio"
    / "teste_temporizador.asm"
)

OUTPUT = (
    ROOT / "evidencias/watchdog"
    / "teste_temporizador_local.json"
)

DURACAO_TESTE_S = 6.0

INTERVALO_LEITURA_S = 0.25

TEMPO_TRANSFERENCIA_S = 0.3

TIMER_MS = 3000

VARIAVEIS_REFRESH = {
    "timer.period",
    "motor.left.target",
    "motor.right.target",
    "motor.left.speed",
    "motor.right.speed"
}


# =====================================================
# TESTE
# =====================================================

def main():

    resposta = input(
        "Confirme rodas suspensas. "
        "Escreva TESTAR: "
    )

    if resposta != "TESTAR":
        print("Teste cancelado.")
        return

    historico = []

    timer_ativo = False
    timer_expirado = False

    aprovado = False

    erro = None

    inicio = None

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
                    node,
                    source
                )

                bytecode = assembler.assemble()

            # Verificar o programa exato esperado
            # antes de autorizar a transferencia.

            esperado = [
                0x0005,
                0xFFFF,
                0x0005,
                0xFFEF,
                0x000F,
                0x1000,
                0x4056,
                0x1000,
                0x4057,
                0x1000,
                0x407D,
                0x2000,
                3000,
                0x407C,
                0x0000,
                0x1000,
                0x4056,
                0x1000,
                0x4057,
                0x1000,
                0x407C,
                0x0000
            ]

            if bytecode != esperado:

                raise RuntimeError(
                    "Bytecode diferente do esperado. "
                    "Transferencia cancelada."
                )

            conn.set_refreshing_coverage(
                VARIAVEIS_REFRESH
            )

            controlador.parar()

            try:

                print("\nTransferindo bytecode...")

                validar_comunicacao(controlador)

                conn.set_bytecode(
                    node_id,
                    bytecode
                )

                time.sleep(
                    TEMPO_TRANSFERENCIA_S
                )

                validar_comunicacao(controlador)

                conn.reset(node_id)

                time.sleep(0.1)

                validar_comunicacao(controlador)

                print("Iniciando programa Aseba...")

                inicio = time.monotonic()

                conn.run(node_id)

                print("\nMONITORIZACAO")
                print("=" * 75)

                while True:

                    time.sleep(
                        INTERVALO_LEITURA_S
                    )

                    elapsed = (
                        time.monotonic() - inicio
                    )

                    validar_comunicacao(
                        controlador
                    )

                    timer = list(
                        conn.get_var_array(
                            node_id,
                            "timer.period"
                        )
                    )

                    left = conn.get_var(
                        node_id,
                        "motor.left.target"
                    )

                    right = conn.get_var(
                        node_id,
                        "motor.right.target"
                    )

                    speed_left = conn.get_var(
                        node_id,
                        "motor.left.speed"
                    )

                    speed_right = conn.get_var(
                        node_id,
                        "motor.right.speed"
                    )

                    registo = {
                        "elapsed_s": elapsed,
                        "timer_period": timer,
                        "motor_left_target": left,
                        "motor_right_target": right,
                        "motor_left_speed": speed_left,
                        "motor_right_speed": speed_right
                    }

                    historico.append(registo)

                    print(
                        f"{elapsed:5.2f}s | "
                        f"Timer: {timer} | "
                        f"Target L/R: {left}/{right} | "
                        f"Speed L/R: "
                        f"{speed_left}/{speed_right}",
                        flush=True
                    )

                    if left != 0 or right != 0:

                        raise RuntimeError(
                            "Motor com target inesperado."
                        )

                    if timer[0] == TIMER_MS:
                        timer_ativo = True

                    if timer_ativo and timer[0] == 0:
                        timer_expirado = True

                    if elapsed >= DURACAO_TESTE_S:
                        break

                aprovado = (
                    timer_ativo
                    and timer_expirado
                )

            finally:

                controlador.parar()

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
            "Confirme a paragem fisica do robot."
        )

    finally:

        resultado = {
            "status": (
                "passed" if aprovado
                else "failed"
            ),
            "timer_active_observed": timer_ativo,
            "timer_expired_observed": timer_expirado,
            "movement_requested": False,
            "error": erro,
            "historico": historico
        }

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
            "APROVADO" if aprovado
            else "NAO APROVADO"
        )

        print("Evidencias:", OUTPUT)


if __name__ == "__main__":
    main()

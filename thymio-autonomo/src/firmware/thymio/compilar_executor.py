
"""
Compilacao experimental de Assembly Aseba.

Consulta a descricao do Thymio e gera bytecode.

Nao transfere nem executa o bytecode no robot.
"""

import sys
import json
from pathlib import Path

from thymiodirect.assembler import Assembler


# =====================================================
# CONFIGURACAO
# =====================================================

ROOT = Path(__file__).resolve().parents[3]

NAV_DIR = ROOT / "src/navegacao"

sys.path.insert(0, str(NAV_DIR))

from controlar_thymio import ControladorThymio

SOURCE = (
    ROOT / "src/firmware/thymio"
    / "executor_impulsos.asm"
)

OUTPUT = (
    ROOT / "evidencias/watchdog"
    / "executor_impulsos_bytecode.json"
)

EVENTOS_OBRIGATORIOS = {
    "_ev.init",
    "_ev.timer0",
    "_ev.timer1",
    "_ev.button.center"
}

VARIAVEIS_OBRIGATORIAS = {
    "motor.left.target",
    "motor.right.target",
    "timer.period",
    "button.center"
}

# =====================================================
# COMPILACAO
# =====================================================

def main():

    source = SOURCE.read_text(
        encoding="utf-8"
    )

    with ControladorThymio() as controlador:

        controlador.parar()

        conn = controlador.conn

        node_id = controlador.node_id

        with conn.input_lock:

            node = conn.remote_nodes[node_id]

            assembler = Assembler(
                node,
                source
            )

            definicoes = (
                assembler.node_definitions()
            )

            eventos = list(node.local_events)

            max_bytecode = getattr(
                node, "bytecode_size", None
            )



        print("\nEVENTOS LOCAIS")
        print("=" * 60)

        for evento in eventos:
            print(evento)

        print("\nSIMBOLOS ASEBA")
        print("=" * 60)

        for nome, valor in sorted(
            definicoes.items()
        ):

            print(
                f"{nome:<40} "
                f"{valor:>6}"
            )

        obrigatorios = (
            EVENTOS_OBRIGATORIOS
            | VARIAVEIS_OBRIGATORIAS
        )

        ausentes = (
            obrigatorios - definicoes.keys()
        )

        if ausentes:

            raise RuntimeError(
                f"Simbolos ausentes: {ausentes}"
            )

        with conn.input_lock:

            bytecode = assembler.assemble()

        if not bytecode:

            raise RuntimeError(
                "Bytecode vazio."
            )

        if not all(
            isinstance(v, int)
            and 0 <= v <= 65535
            for v in bytecode
        ):

            raise RuntimeError(
                "Palavras de bytecode invalidas."
            )

        if (
            isinstance(max_bytecode, int)
            and len(bytecode) > max_bytecode
        ):

            raise RuntimeError(
                "Bytecode excede a capacidade indicada."
            )

        print("\nBYTECODE GERADO")
        print("=" * 60)

        for endereco, palavra in enumerate(
            bytecode
        ):

            print(
                f"{endereco:04d} | "
                f"0x{palavra:04X} | "
                f"{palavra:5d}"
            )

        resultado = {
            "status": "compiled_not_uploaded",
            "node_id": node_id,
            "source": str(SOURCE),
            "local_events": eventos,
            "symbols": definicoes,
            "bytecode_words": len(bytecode),
            "bytecode_bytes": len(bytecode) * 2,
            "max_bytecode_size_reported": max_bytecode,
            "bytecode": bytecode,
            "uploaded": False,
            "executed": False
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

        controlador.parar()

        print("\nCOMPILACAO CONCLUIDA")

        print(
            "Palavras de 16 bits:",
            len(bytecode)
        )

        print(
            "Dimensao em bytes:",
            len(bytecode) * 2
        )

        print(
            "Capacidade reportada:",
            max_bytecode
        )

        print("Evidencias:", OUTPUT)

        print("Bytecode nao transferido.")


if __name__ == "__main__":
    main()

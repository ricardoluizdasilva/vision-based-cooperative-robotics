
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]

SCRIPT = ROOT / "src/percecao/estimar_pose_aruco.py"

IMAGE_DIR = (
    ROOT / "evidencias/localizacao_3d/sessao_controlada"
)

IMAGES = [
    "aruco_centro.jpg",
    "aruco_esquerda.jpg",
    "aruco_direita.jpg",
    "aruco_superior.jpg",
    "aruco_inferior.jpg",
]


def main():
    print("\n=== SESSÃO CONTROLADA — ARUCO ID 0 ===")

    if not SCRIPT.is_file():
        raise FileNotFoundError(SCRIPT)

    for filename in IMAGES:
        image_path = IMAGE_DIR / filename

        if not image_path.is_file():
            raise FileNotFoundError(image_path)

        print(f"\nA processar: {filename}")

        subprocess.run(
            [
                sys.executable,
                str(SCRIPT),
                "--image",
                str(image_path)
            ],
            check=True
        )

    print("\n=== POSES CALCULADAS ===")
    print("As cinco fotografias foram processadas.")


if __name__ == "__main__":
    main()


from pathlib import Path
import cv2

ROOT = Path(__file__).resolve().parents[2]

IMAGE_DIR = (
    ROOT / "evidencias"
    / "calibracao_intrinseca"
    / "imagens"
)

PATTERN_SIZE = (9, 6)

images = sorted(IMAGE_DIR.glob("xadrez_*.jpg"))

valid = []
invalid = []

for path in images:
    image = cv2.imread(str(path))

    if image is None:
        invalid.append(path.name)
        print(f"[ERRO] {path.name}: imagem ilegível")
        continue

    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

    found, corners = cv2.findChessboardCornersSB(
        gray,
        PATTERN_SIZE,
        flags=(
            cv2.CALIB_CB_EXHAUSTIVE
            | cv2.CALIB_CB_ACCURACY
        )
    )

    if found and corners is not None and len(corners) == 54:
        valid.append(path.name)
        print(f"[OK] {path.name}: 54 cantos")
    else:
        invalid.append(path.name)
        print(f"[FALHA] {path.name}")

print("\n=== RESUMO ===")
print(f"Total: {len(images)}")
print(f"Válidas: {len(valid)}")
print(f"Inválidas: {len(invalid)}")

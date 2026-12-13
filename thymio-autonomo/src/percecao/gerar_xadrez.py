
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]

OUTPUT = (
    ROOT
    / "evidencias"
    / "calibracao_intrinseca"
    / "xadrez_9x6.png"
)

# 9 x 6 cantos internos correspondem a
# 10 x 7 quadrados.
COLS = 10
ROWS = 7

SQUARE_CM = 2.0
DPI = 300

PX_PER_CM = DPI / 2.54
SQUARE_PX = round(SQUARE_CM * PX_PER_CM)

# Margem branca de 1 cm
MARGIN_PX = round(PX_PER_CM)

width = COLS * SQUARE_PX + 2 * MARGIN_PX
height = ROWS * SQUARE_PX + 2 * MARGIN_PX

image = np.full(
    (height, width),
    255,
    dtype=np.uint8
)

for row in range(ROWS):
    for col in range(COLS):
        if (row + col) % 2 == 0:
            x1 = MARGIN_PX + col * SQUARE_PX
            y1 = MARGIN_PX + row * SQUARE_PX

            x2 = x1 + SQUARE_PX
            y2 = y1 + SQUARE_PX

            cv2.rectangle(
                image,
                (x1, y1),
                (x2 - 1, y2 - 1),
                0,
                -1
            )

OUTPUT.parent.mkdir(
    parents=True,
    exist_ok=True
)

if not cv2.imwrite(str(OUTPUT), image):
    raise RuntimeError("Falha ao guardar o padrão.")

print("Padrão criado:", OUTPUT)
print("Cantos internos: 9 x 6")
print("Quadrados: 10 x 7")
print("Lado nominal: 2 cm")
print("Resolução nominal: 300 DPI")

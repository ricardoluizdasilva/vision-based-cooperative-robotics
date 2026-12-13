

from pathlib import Path
import json

import cv2
import numpy as np


# ==========================================================
# CONFIGURAÇÃO
# ==========================================================

ROOT = Path(__file__).resolve().parents[2]

IMAGE_PATH = (
    ROOT / "evidencias/calibracao/arena_original.jpg"
)

OUTPUT_DIR = ROOT / "evidencias/calibracao"

WIDTH_CM = 50.0
HEIGHT_CM = 60.0
PIXELS_PER_CM = 5

WIDTH_PX = round(WIDTH_CM * PIXELS_PER_CM)
HEIGHT_PX = round(HEIGHT_CM * PIXELS_PER_CM)

POINT_NAMES = [
    "P1 - Superior esquerdo",
    "P2 - Superior direito",
    "P3 - Inferior direito",
    "P4 - Inferior esquerdo",
    "P5 - Centro",
]

# Coordenadas reais em centímetros
# Sistema: origem inferior esquerda; Y positivo para cima
WORLD_POINTS_CM = np.array([
    [0.0, HEIGHT_CM],
    [WIDTH_CM, HEIGHT_CM],
    [WIDTH_CM, 0.0],
    [0.0, 0.0],
    [WIDTH_CM / 2, HEIGHT_CM / 2],
], dtype=np.float32)


# ==========================================================
# CARREGAMENTO
# ==========================================================

OUTPUT_DIR.mkdir(parents=True, exist_ok=True)

image = cv2.imread(str(IMAGE_PATH))

if image is None:
    raise FileNotFoundError(
        f"Imagem não encontrada: {IMAGE_PATH}"
    )

selected_points = []
window_name = "Calibracao da Arena - 5 pontos"


# ==========================================================
# SELEÇÃO DOS PONTOS
# ==========================================================

def mouse_callback(event, x, y, flags, userdata):
    if event != cv2.EVENT_LBUTTONDOWN:
        return

    if len(selected_points) >= 5:
        return

    selected_points.append([x, y])

    print(
        f"{POINT_NAMES[len(selected_points) - 1]}: "
        f"({x}, {y})"
    )


def draw_preview():
    preview = image.copy()

    for i, (x, y) in enumerate(selected_points):
        color = (
            (0, 165, 255) if i == 4
            else (0, 255, 0)
        )

        cv2.circle(
            preview, (x, y), 7, color, -1
        )

        cv2.putText(
            preview,
            f"P{i + 1}",
            (x + 12, y - 10),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.8,
            color,
            2
        )

    return preview


cv2.namedWindow(window_name, cv2.WINDOW_NORMAL)
cv2.setMouseCallback(window_name, mouse_callback)

print("\n=== CALIBRACAO DA ARENA ===")
print("Selecione os pontos pela seguinte ordem:")

for name in POINT_NAMES:
    print(name)

print("\nENTER: confirmar os 5 pontos")
print("R: reiniciar")
print("ESC: cancelar\n")

while True:
    cv2.imshow(window_name, draw_preview())

    key = cv2.waitKey(20) & 0xFF

    if key == 27:
        cv2.destroyAllWindows()
        raise SystemExit("Calibracao cancelada.")

    if key == ord("r"):
        selected_points.clear()
        print("Selecao reiniciada.")

    
    if len(selected_points) == 5:
        print("\nCinco pontos selecionados.")
        print("A calcular a homografia...")
        break

cv2.destroyAllWindows()


# ==========================================================
# CÁLCULO DA HOMOGRAFIA
# ==========================================================

source = np.array(
    selected_points[:4], dtype=np.float32
)

# Coordenadas da imagem retificada
destination = np.array([
    [0, 0],
    [WIDTH_PX - 1, 0],
    [WIDTH_PX - 1, HEIGHT_PX - 1],
    [0, HEIGHT_PX - 1],
], dtype=np.float32)

# Validar geometria dos quatro cantos
area = abs(cv2.contourArea(source))

if area < 1000:
    raise ValueError(
        "Os quatro cantos selecionados não formam "
        "uma área válida."
    )

H = cv2.getPerspectiveTransform(
    source, destination
)

if not np.isfinite(H).all():
    raise RuntimeError(
        "A matriz de homografia contém valores inválidos."
    )

rectified = cv2.warpPerspective(
    image,
    H,
    (WIDTH_PX, HEIGHT_PX)
)


# ==========================================================
# VALIDAÇÃO COM O CENTRO
# ==========================================================

center_image = np.array(
    [[selected_points[4]]],
    dtype=np.float32
)

center_rectified = cv2.perspectiveTransform(
    center_image, H
)[0, 0]

cx_px, cy_px = center_rectified

# Converter coordenadas retificadas para centímetros
# Escala baseada nos extremos efetivos da imagem
x_cm = cx_px * WIDTH_CM / (WIDTH_PX - 1)
y_cm = (
    HEIGHT_CM
    - cy_px * HEIGHT_CM / (HEIGHT_PX - 1)
)

expected_x = WIDTH_CM / 2
expected_y = HEIGHT_CM / 2

error_x = x_cm - expected_x
error_y = y_cm - expected_y

error_cm = float(np.hypot(error_x, error_y))


# ==========================================================
# GUARDAR RESULTADOS
# ==========================================================

np.save(
    OUTPUT_DIR / "homografia.npy",
    H
)

cv2.imwrite(
    str(OUTPUT_DIR / "arena_retificada.jpg"),
    rectified
)

# Imagem original com os cinco pontos identificados
annotated = draw_preview()

cv2.imwrite(
    str(OUTPUT_DIR / "arena_pontos_calibracao.jpg"),
    annotated
)

# Marcar o centro observado na imagem retificada
rectified_annotated = rectified.copy()

cv2.circle(
    rectified_annotated,
    (round(cx_px), round(cy_px)),
    7,
    (0, 0, 255),
    -1
)

cv2.imwrite(
    str(OUTPUT_DIR / "arena_centro_validacao.jpg"),
    rectified_annotated
)

results = {
    "arena_width_cm": WIDTH_CM,
    "arena_height_cm": HEIGHT_CM,
    "rectified_width_px": WIDTH_PX,
    "rectified_height_px": HEIGHT_PX,
    "image_points_px": selected_points,
    "world_points_cm": WORLD_POINTS_CM.tolist(),
    "center_expected_cm": [
        expected_x, expected_y
    ],
    "center_measured_cm": [
        float(x_cm), float(y_cm)
    ],
    "center_error_x_cm": float(error_x),
    "center_error_y_cm": float(error_y),
    "center_error_cm": error_cm,
    "homography_image_to_rectified": H.tolist(),
}

with open(
    OUTPUT_DIR / "calibracao_resultados.json",
    "w",
    encoding="utf-8"
) as file:
    json.dump(results, file, indent=4)


# ==========================================================
# RESULTADOS
# ==========================================================

print("\n=== RESULTADOS DA CALIBRACAO ===")

print("\nMatriz de homografia:")
print(H)

print(
    f"\nCentro esperado: "
    f"({expected_x:.2f}, {expected_y:.2f}) cm"
)

print(
    f"Centro calculado: "
    f"({x_cm:.2f}, {y_cm:.2f}) cm"
)

print(f"Erro X: {error_x:.3f} cm")
print(f"Erro Y: {error_y:.3f} cm")
print(f"Erro total: {error_cm:.3f} cm")

print("\nFicheiros guardados em:")
print(OUTPUT_DIR)


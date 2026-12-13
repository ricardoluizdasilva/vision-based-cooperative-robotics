
from pathlib import Path
import json

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]

IMAGE_DIR = ROOT / "evidencias/calibracao_intrinseca/imagens"
OUTPUT = (
    ROOT / "config/camera/"
    "imx500_intrinsics_modelo_simples.json"
)

VERTICAL_ONLY = True

PATTERN_SIZE = (9, 6)
SQUARE_SIZE_M = 0.02

# Coordenadas dos cantos internos no plano do xadrez
object_template = np.zeros(
    (PATTERN_SIZE[0] * PATTERN_SIZE[1], 3),
    dtype=np.float32
)

object_template[:, :2] = (
    np.mgrid[
        0:PATTERN_SIZE[0],
        0:PATTERN_SIZE[1]
    ].T.reshape(-1, 2) * SQUARE_SIZE_M
)

object_points = []
image_points = []
accepted = []
rejected = []
image_size = None


for path in sorted(IMAGE_DIR.glob("xadrez_*.jpg")):

    if VERTICAL_ONLY and "vertical" not in path.name:
        continue

    image = cv2.imread(str(path))

    if image is None:
        rejected.append(path.name)
        continue

    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    size = (gray.shape[1], gray.shape[0])

    if image_size is not None and size != image_size:
        rejected.append(path.name)
        print(f"[REJEITADA] Resolução diferente: {path.name}")
        continue

    found, corners = cv2.findChessboardCornersSB(
        gray,
        PATTERN_SIZE,
        flags=cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY
    )

    if not found or corners is None or len(corners) != 54:
        rejected.append(path.name)
        print(f"[REJEITADA] {path.name}")
        continue

    image_size = size
    object_points.append(object_template.copy())
    image_points.append(corners.astype(np.float32))
    accepted.append(path.name)

    print(f"[ACEITE] {path.name}")

if len(accepted) < 5:
    raise RuntimeError(
        "Menos de 5 imagens válidas. "
        "Recolha mais fotografias antes de calibrar."
    )



# ==========================================================
# CALIBRAÇÃO INTRÍNSECA — MODELO SIMPLES
# ==========================================================

K_initial = np.array([
    [1000.0, 0.0, image_size[0] / 2],
    [0.0, 1000.0, image_size[1] / 2],
    [0.0, 0.0, 1.0]
], dtype=np.float64)

dist_initial = np.zeros((5, 1), dtype=np.float64)

flags = (
    cv2.CALIB_USE_INTRINSIC_GUESS
    | cv2.CALIB_FIX_PRINCIPAL_POINT
    | cv2.CALIB_FIX_ASPECT_RATIO
    | cv2.CALIB_ZERO_TANGENT_DIST
    | cv2.CALIB_FIX_K2
    | cv2.CALIB_FIX_K3
)

rms, K, dist, rvecs, tvecs = cv2.calibrateCamera(
    object_points,
    image_points,
    image_size,
    K_initial.copy(),
    dist_initial.copy(),
    flags=flags
)

# ==========================================================
# VALIDAÇÃO DOS PARÂMETROS
# ==========================================================

if not np.isfinite(K).all():
    raise RuntimeError(
        "A matriz intrínseca contém valores inválidos."
    )

if not np.isfinite(dist).all():
    raise RuntimeError(
        "Os coeficientes de distorção contêm valores inválidos."
    )

if not np.isfinite(rms):
    raise RuntimeError(
        "O erro RMS de calibração é inválido."
    )

coefficients = dist.flatten()

if abs(coefficients[1]) > 1e-10:
    raise RuntimeError(
        "K2 deveria estar fixo em zero."
    )

if abs(coefficients[4]) > 1e-10:
    raise RuntimeError(
        "K3 deveria estar fixo em zero."
    )

print("\n=== MODELO DE CALIBRAÇÃO ===")
print("Modelo: distorção radial K1")
print("K2 fixo:", coefficients[1])
print("K3 fixo:", coefficients[4])
print("Distorção tangencial: desativada")
print("RMS:", round(float(rms), 4), "px")

OUTPUT.parent.mkdir(parents=True, exist_ok=True)


# ==========================================================
# ERROS DE REPROJEÇÃO POR IMAGEM
# ==========================================================

errors = []

for obj, img, rvec, tvec in zip(
    object_points, image_points, rvecs, tvecs
):
    projected, _ = cv2.projectPoints(
        obj, rvec, tvec, K, dist
    )

    difference = (
        projected.reshape(-1, 2)
        - img.reshape(-1, 2)
    )

    error = float(
        np.sqrt(
            np.mean(
                np.sum(difference ** 2, axis=1)
            )
        )
    )

    errors.append(error)


# ==========================================================
# GUARDAR RESULTADOS
# ==========================================================

results = {
    "camera": "IMX500",
    "calibration_model": "radial_k1_only",
    "calibration_flags": int(flags),
    "calibration_status": "experimental",
    "image_width": image_size[0],
    "image_height": image_size[1],
    "pattern_size": list(PATTERN_SIZE),
    "square_size_m": SQUARE_SIZE_M,
    "camera_matrix": K.tolist(),
    "distortion_coefficients": dist.flatten().tolist(),
    "rms_reprojection_error_px": float(rms),
    "accepted_images": accepted,
    "rejected_images": rejected,
    "per_image_error_px": dict(zip(accepted, errors)),
    "mean_per_image_error_px": float(np.mean(errors)),
    "max_per_image_error_px": float(np.max(errors)),
}

with OUTPUT.open("w", encoding="utf-8") as file:
    json.dump(
        results,
        file,
        indent=4,
        ensure_ascii=False
    )


# ==========================================================
# APRESENTAÇÃO DOS RESULTADOS
# ==========================================================

print("\n=== CALIBRAÇÃO INTRÍNSECA IMX500 ===")

print("Modelo: radial_k1_only")
print("Imagens aceites:", len(accepted))
print("Imagens rejeitadas:", len(rejected))

print(
    "RMS de reprojeção:",
    round(float(rms), 4),
    "px"
)

print(
    "Erro médio por imagem:",
    round(float(np.mean(errors)), 4),
    "px"
)

print(
    "Erro máximo por imagem:",
    round(float(np.max(errors)), 4),
    "px"
)

print("\nMatriz intrínseca K:")
print(K)

print("\nCoeficientes de distorção:")
print(dist.flatten())

print("\nErros individuais:")

for name, error in zip(accepted, errors):
    print(f"{name}: {error:.4f} px")

print("\nResultados guardados em:")
print(OUTPUT)

print(
    "\nATENÇÃO: calibração experimental. "
    "Os parâmetros ainda necessitam de "
    "validação independente."
)

